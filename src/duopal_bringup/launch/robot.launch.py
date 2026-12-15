import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node, PushRosNamespace

from duopal_description.urdf_tools import render_tiago

COMMON_CONTROLLERS = ['joint_state_broadcaster', 'torso_controller', 'head_controller',
                      'gripper_controller', 'ft_sensor_controller', 'mobile_base_controller']
EFFORT_ARM = ['arm_joint_impedance_controller', 'arm_cartesian_impedance_controller']
INACTIVE = ['arm_cartesian_impedance_controller']
CONFIG_FILE = {n: 'arm_impedance_controllers' for n in EFFORT_ARM}


def controllers(arm_cmd):
    first, rest = COMMON_CONTROLLERS[0], COMMON_CONTROLLERS[1:]
    arm = EFFORT_ARM if arm_cmd == 'effort' else ['arm_controller']
    return [first] + arm + rest

LASER = {'pmb2': ['scan_raw'], 'omni_base': ['scan_front_raw', 'scan_rear_raw']}
CAMERA = [('head_front_camera/camera_info', 'camera_info', 'CameraInfo'),
          ('head_front_camera/rgb/image_raw', 'image', 'Image'),
          ('head_front_camera/depth/image_raw', 'depth_image', 'Image'),
          ('head_front_camera/depth/points', 'points', 'PointCloudPacked')]
ROS_TYPES = {'CameraInfo': 'sensor_msgs/msg/CameraInfo', 'Image': 'sensor_msgs/msg/Image',
             'PointCloudPacked': 'sensor_msgs/msg/PointCloud2',
             'LaserScan': 'sensor_msgs/msg/LaserScan', 'IMU': 'sensor_msgs/msg/Imu'}


def panel_entries(ns):
    def entry(name, ros_type, gz_type, direction):
        return {'ros_topic_name': f'panel/{name}', 'gz_topic_name': f'/{ns}/panel/{name}',
                'ros_type_name': ros_type, 'gz_type_name': gz_type, 'direction': direction}
    empty = ('std_msgs/msg/Empty', 'ignition.msgs.Empty')
    return [entry('attach', *empty, 'ROS_TO_GZ'), entry('detach', *empty, 'ROS_TO_GZ'),
            entry('state', 'std_msgs/msg/String', 'ignition.msgs.StringMsg', 'GZ_TO_ROS')]


def bridge_entries(ns, base_type, camera, on_demand=False):
    entries = [(t, f'/{ns}/{t}', 'LaserScan') for t in LASER[base_type]]
    if base_type == 'pmb2':
        entries += [(f'sonar_base_0{i}', f'/{ns}/sonar_base_0{i}', 'LaserScan') for i in (1, 2, 3)]
    entries.append(('base_imu', f'/{ns}/base_imu', 'IMU'))
    if camera:
        entries += [(r, f'/{ns}/head_front_camera/{g}' if g != 'image' else
                     f'/{ns}/head_front_camera/image', t) for r, g, t in CAMERA]
    ground_truth = {'ros_topic_name': 'ground_truth', 'gz_topic_name': f'/model/{ns}/pose',
                    'ros_type_name': 'geometry_msgs/msg/PoseArray',
                    'gz_type_name': 'ignition.msgs.Pose_V', 'direction': 'GZ_TO_ROS'}
    topics = [{'ros_topic_name': r, 'gz_topic_name': g, 'ros_type_name': ROS_TYPES[t],
               'gz_type_name': f'ignition.msgs.{t}', 'direction': 'GZ_TO_ROS'}
              for r, g, t in entries]
    if on_demand:
        # Gazebo renders a camera only while an image or cloud is subscribed. camera_info stays
        # subscribed, so the sensor keeps its schedule; otherwise the next subscriber waits while
        # the skipped frames are rendered, one per physics step.
        cameras = {r for r, _, t in CAMERA if t != 'CameraInfo'}
        for topic in topics:
            topic['lazy'] = topic['ros_topic_name'] in cameras
    return [ground_truth] + topics


THROTTLED = ['joint_state_broadcaster', 'ft_sensor_controller', 'mobile_base_controller']


def controller_files(ns, names, base_type, rate):
    cfg = os.path.join(get_package_share_directory('duopal_bringup'), 'config')
    files = {}
    for name in names:
        config = CONFIG_FILE.get(name, name)
        if name == 'mobile_base_controller' and base_type == 'omni_base':
            config = 'mecanum_base_controller'
        with open(os.path.join(cfg, f'{config}.yaml')) as f:
            data = yaml.safe_load(f)
        params = data[f'/**/{name}']['ros__parameters']
        if name == 'mobile_base_controller':
            params['odom_frame_id'] = f'{ns}/odom'
            params['base_frame_id'] = f'{ns}/base_footprint'
            params['tf_frame_prefix_enable'] = False
            params['enable_odom_tf'] = True
        if name == 'ft_sensor_controller':
            params['frame_id'] = f'{ns}/wrist_ft_link'
            params['sensor_name'] = f'{ns}_{params["sensor_name"]}'
        if rate and name in THROTTLED:
            params['update_rate'] = rate
        path = os.path.join(tempfile.mkdtemp(prefix='duopal_'), f'{ns}_{name}.yaml')
        with open(path, 'w') as f:
            yaml.safe_dump(data, f)
        files[name] = path
    return files


def _setup(context, *args, **kwargs):
    lc = lambda n: context.launch_configurations[n]
    ns, base_type = lc('ns'), lc('base_type')
    camera = lc('camera').lower() == 'true'

    arm_cmd = lc('arm_cmd')
    detachable = None
    if lc('detachable').lower() == 'true':
        detachable = {'child_model': lc('child_model'), 'child_link': lc('child_link')}
    if arm_cmd == 'effort':
        urdf = render_tiago(ns, base_type=base_type, arm_cmd='effort', arm_damping=2.0,
                            wrist_damping=0.5, arm_friction=0.0,
                            detachable=detachable)
    else:
        urdf = render_tiago(ns, base_type=base_type, detachable=detachable)
    names = controllers(arm_cmd)
    bridge_file = os.path.join(tempfile.mkdtemp(prefix='duopal_'), f'{ns}_bridge.yaml')
    with open(bridge_file, 'w') as f:
        yaml.safe_dump(bridge_entries(ns, base_type, camera,
                                      lc('camera_on_demand').lower() == 'true')
                       + (panel_entries(ns) if detachable else []), f)
    files = controller_files(ns, names, base_type, int(lc('state_rate')))

    tf_remap = [('tf', '/tf'), ('tf_static', '/tf_static')]
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': urdf, 'frame_prefix': f'{ns}/',
                            'use_sim_time': True}],
               remappings=tf_remap, output='screen')
    create = Node(package='ros_gz_sim', executable='create', output='screen',
                  arguments=['-name', ns, '-topic', f'/{ns}/robot_description',
                             '-x', lc('x'), '-y', lc('y'), '-z', '0', '-Y', lc('yaw')])
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  parameters=[{'config_file': bridge_file}], output='screen')
    spawners = [Node(package='controller_manager', executable='spawner', output='screen',
                     namespace=ns,
                     arguments=[n, '-c', 'controller_manager', '--controller-manager-timeout',
                                '120', '--service-call-timeout', '60', '--param-file', files[n]]
                     + (['--inactive'] if n in INACTIVE else []))
                for n in names]
    handlers = [RegisterEventHandler(OnProcessExit(target_action=prev, on_exit=[nxt]))
                for prev, nxt in zip([create] + spawners, spawners)]
    if detachable:
        handlers.append(Node(package='duopal_coordination', executable='panel_release',
                             output='screen'))
    ft = Node(package='duopal_coordination', executable='ft_processor', output='screen',
              parameters=[{'use_sim_time': True}])
    world_tf = []
    if lc('world_tf').lower() == 'true':
        world_tf = [Node(package='tf2_ros', executable='static_transform_publisher',
                         arguments=['--x', lc('x'), '--y', lc('y'), '--yaw', lc('yaw'),
                                    '--frame-id', 'world', '--child-frame-id', f'{ns}/odom'],
                         remappings=tf_remap)]
    estimator = Node(package='duopal_coordination', executable='payload_estimator',
                     output='screen', parameters=[{'use_sim_time': True}],
                     remappings=tf_remap)
    return [GroupAction([PushRosNamespace(ns), rsp, bridge, ft, estimator, create] + world_tf + handlers)]


def generate_launch_description():
    args = [('ns', 'tiago_1'), ('x', '0.0'), ('y', '0.0'), ('yaw', '0.0'),
            ('base_type', 'omni_base'), ('arm_cmd', 'position'), ('camera', 'true'),
            ('camera_on_demand', 'true'),
            ('detachable', 'false'), ('child_model', 'glass_panel'),
            ('child_link', 'panel_link'), ('world_tf', 'true'),
            # Publish rate of joint states, F/T and odometry; 0 keeps the controller manager rate.
            ('state_rate', '0')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args]
                             + [OpaqueFunction(function=_setup)])
