from setuptools import find_packages, setup

package_name = 'duopal_coordination'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TheRealSalvo',
    maintainer_email='salva0729@gmail.com',
    description='F/T processing, panel handling and cooperative carry',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ft_processor = duopal_coordination.ft_processor:main',
            'single_grasp_test = duopal_coordination.single_grasp_test:main',
            'wait_controllers = duopal_coordination.wait_controllers:main',
            'panel_release = duopal_coordination.panel_release:main',
            'payload_estimator = duopal_coordination.payload_estimator:main',
            'panel_marker = duopal_coordination.panel_marker:main',
            'fragility_monitor = duopal_coordination.fragility_monitor:main',
            'cmd_gate = duopal_coordination.cmd_gate:main',
            'follower_admittance = duopal_coordination.follower_admittance:main',
            'dual_carry_test = duopal_coordination.dual_carry_test:main',
            'formation_pose = duopal_coordination.formation_pose:main',
            'formation_cmd = duopal_coordination.formation_cmd:main',
            'station_carry_test = duopal_coordination.station_carry_test:main',
        ],
    },
)
