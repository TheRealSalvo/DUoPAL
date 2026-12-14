from setuptools import find_packages, setup

package_name = 'duopal_traffic'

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
    tests_require=['pytest'],
    maintainer='TheRealSalvo',
    maintainer_email='salva0729@gmail.com',
    description='Decentralized traffic rules from each robot\'s own sensors',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'robot_tracker = duopal_traffic.robot_tracker:main',
            'traffic_rules = duopal_traffic.traffic_rules:main',
            'traffic_scenario = duopal_traffic.traffic_scenario:main',
        ],
    },
)
