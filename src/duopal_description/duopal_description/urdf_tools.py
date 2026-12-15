import argparse
import os
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory

ARM_JOINTS = [f'arm_{i}_joint' for i in range(1, 8)]
ARM_GROUP = ARM_JOINTS[:4]
WRIST_GROUP = ARM_JOINTS[4:]
# The 6 Nm of the PAL model stalls the wheels on lateral motion.
OMNI_WHEEL_EFFORT = 20.0
ARM_READY = [0.3, 0.2, -1.0, 1.2, 0.0, 0.6, 0.0]
# PAL's "home" motion: the whole arm stays inside the omni base rectangle.
ARM_TUCK = [0.50, -1.34, -0.48, 1.94, -1.49, 1.37, 0.0]

XACRO_ARGS = {
    'arm_type': 'tiago-arm',
    'end_effector': 'pal-gripper',
    'ft_sensor': 'schunk-ft',
    'wrist_model': 'wrist-2017',
    'camera_model': 'orbbec-astra',
    'laser_model': 'sick-571',
    'has_screen': 'False',
    'use_sim_time': 'True',
    'is_public_sim': 'True',
    'gazebo_version': 'gazebo',
    'calibration_tool': 'False',
}


def _set_text(parent, tag, text):
    el = parent.find(tag)
    if el is None:
        el = ET.SubElement(parent, tag)
    el.text = text
    return el


def _prefix(ns, value):
    value = value.strip().lstrip('/')
    return value if value.startswith(ns + '/') else f'{ns}/{value}'


def _patch_control_plugin(root, ns, cm_params):
    for plugin in root.iter('plugin'):
        if 'GazeboSimROS2ControlPlugin' not in (plugin.get('name') or ''):
            continue
        ros = plugin.find('ros')
        if ros is None:
            ros = ET.SubElement(plugin, 'ros')
        _set_text(ros, 'namespace', f'/{ns}')
        _set_text(plugin, 'parameters', cm_params)


def _patch_sensors(root, ns):
    # gz_ros2_control finds F/T sensors by name in the whole world, so each robot needs its own.
    for rc in root.iter('ros2_control'):
        for sensor in rc.findall('sensor'):
            sensor.set('name', f'{ns}_{sensor.get("name")}')
    for gz in root.iter('gazebo'):
        ref = gz.get('reference')
        for sensor in gz.findall('sensor'):
            topic = sensor.find('topic')
            if sensor.get('type') == 'force_torque':
                sensor.set('name', f'{ns}_{sensor.get("name")}')
                _set_text(sensor, 'topic', f'{ns}/wrist_ft')
            elif topic is not None and topic.text:
                topic.text = _prefix(ns, topic.text)
            for tag in ('gz_frame_id', 'ignition_frame_id'):
                fid = sensor.find(tag)
                if fid is not None and fid.text:
                    fid.text = _prefix(ns, fid.text)
            if sensor.get('type') == 'imu' and ref:
                _set_text(sensor, 'gz_frame_id', f'{ns}/{ref}')


def _patch_joints(root, arm_cmd, arm_damping, wrist_damping, arm_friction):
    for joint in root.findall('joint'):
        name = joint.get('name')
        if name not in ARM_JOINTS:
            continue
        dyn = joint.find('dynamics')
        if dyn is None:
            dyn = ET.SubElement(joint, 'dynamics')
        damping = arm_damping if name in ARM_GROUP else wrist_damping
        if damping is not None:
            dyn.set('damping', str(damping))
        if arm_friction is not None:
            dyn.set('friction', str(arm_friction))
    if arm_cmd == 'effort':
        for rc in root.iter('ros2_control'):
            for joint in rc.findall('joint'):
                if joint.get('name') in ARM_JOINTS:
                    for ci in joint.findall('command_interface'):
                        ci.set('name', 'effort')


def _patch_initial_pose(root, positions):
    values = dict(zip(ARM_JOINTS, positions))
    for rc in root.iter('ros2_control'):
        for joint in rc.findall('joint'):
            for si in joint.findall('state_interface'):
                if joint.get('name') in values and si.get('name') == 'position':
                    for old in si.findall("param[@name='initial_value']"):
                        si.remove(old)
                    param = ET.SubElement(si, 'param', {'name': 'initial_value'})
                    param.text = str(values[joint.get('name')])


def _patch_omni_base(root):
    # Fortress reads ignition:expressed_in; without it the roller direction turns with the wheel.
    root.set('xmlns:ignition', 'http://ignitionrobotics.org/schema')
    for fdir in root.iter('fdir1'):
        for key in [k for k in fdir.attrib if k.endswith('expressed_in')]:
            fdir.set('ignition:expressed_in', fdir.attrib.pop(key))
    for rc in root.iter('ros2_control'):
        for joint in rc.findall('joint'):
            if joint.get('name').startswith('wheel_'):
                ET.SubElement(joint, 'state_interface', {'name': 'velocity'})
    for joint in root.findall('joint'):
        if joint.get('name', '').startswith('wheel_'):
            joint.find('limit').set('effort', str(OMNI_WHEEL_EFFORT))
    for plugin in root.iter('plugin'):
        if 'GazeboSimROS2ControlPlugin' in (plugin.get('name') or ''):
            # All robots share one process, so the rule must not name a robot.
            ET.SubElement(plugin.find('ros'), 'remapping').text = '~/tf_odometry:=/tf'


def _add_ground_truth(root):
    gz = ET.SubElement(root, 'gazebo')
    plugin = ET.SubElement(gz, 'plugin', {
        'filename': 'ignition-gazebo-pose-publisher-system',
        'name': 'ignition::gazebo::systems::PosePublisher'})
    for tag, text in (('publish_link_pose', 'false'), ('publish_model_pose', 'true'),
                      ('publish_nested_model_pose', 'true'), ('use_pose_vector_msg', 'true'),
                      ('update_frequency', '100')):
        ET.SubElement(plugin, tag).text = text


def _add_detachable(root, ns, parent_link, child_model, child_link):
    gz = ET.SubElement(root, 'gazebo')
    plugin = ET.SubElement(gz, 'plugin', {
        'filename': 'ignition-gazebo-detachable-joint-system',
        'name': 'ignition::gazebo::systems::DetachableJoint'})
    for tag, text in (('parent_link', parent_link), ('child_model', child_model),
                      ('child_link', child_link),
                      ('attach_topic', f'/{ns}/panel/attach'),
                      ('detach_topic', f'/{ns}/panel/detach'),
                      ('output_topic', f'/{ns}/panel/state'),
                      ('suppress_child_warning', 'true')):
        ET.SubElement(plugin, tag).text = text


def render_tiago(ns, base_type='omni_base', arm_cmd='position', arm_damping=None,
                 wrist_damping=None, arm_friction=None, cm_params=None, detachable=None,
                 arm_initial=ARM_READY):
    if cm_params is None:
        cm_params = os.path.join(
            get_package_share_directory('duopal_description'),
            'config', 'controller_manager.yaml')
    path = os.path.join(get_package_share_directory('tiago_description'),
                        'robots', 'tiago.urdf.xacro')
    mappings = dict(XACRO_ARGS, base_type=base_type)
    urdf = xacro.process_file(path, mappings=mappings).toxml()
    root = ET.fromstring(urdf)
    _patch_control_plugin(root, ns, cm_params)
    if base_type == 'omni_base':
        _patch_omni_base(root)
    _patch_sensors(root, ns)
    _patch_joints(root, arm_cmd, arm_damping, wrist_damping, arm_friction)
    _add_ground_truth(root)
    if arm_initial:
        _patch_initial_pose(root, arm_initial)
    if detachable:
        _add_detachable(root, ns, 'wrist_ft_link', detachable['child_model'],
                        detachable['child_link'])
    return ET.tostring(root, encoding='unicode')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--ns', required=True)
    p.add_argument('--base', default='omni_base')
    p.add_argument('--arm-cmd', default='position')
    args = p.parse_args()
    urdf = render_tiago(args.ns, args.base, args.arm_cmd)
    tmp = os.path.join(tempfile.mkdtemp(prefix='duopal_'), f'render_{args.ns}.urdf')
    with open(tmp, 'w') as f:
        f.write(urdf)
    res = subprocess.run(['ign', 'sdf', '-p', tmp], capture_output=True, text=True)
    if res.returncode != 0:
        sys.stderr.write(res.stdout + res.stderr)
        sys.exit(res.returncode)
    print(urdf)


if __name__ == '__main__':
    main()
