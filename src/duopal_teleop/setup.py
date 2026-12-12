from setuptools import find_packages, setup

package_name = 'duopal_teleop'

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
    description='Manual control of the robots from RViz',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'arm_marker = duopal_teleop.arm_marker:main',
            'drive_route = duopal_teleop.drive_route:main',
        ],
    },
)
