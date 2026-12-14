from setuptools import find_packages, setup

package_name = 'duopal_perception'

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
    description='Panel pose from RGB-D and station pose from ArUco markers',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'panel_detector = duopal_perception.panel_detector:main',
            'station_marker_detector = duopal_perception.station_marker_detector:main',
        ],
    },
)
