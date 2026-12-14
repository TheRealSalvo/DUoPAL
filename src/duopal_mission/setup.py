from setuptools import find_packages, setup

package_name = 'duopal_mission'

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
    description='Mission action servers and supervisor',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'approach_server = duopal_mission.approach_server:main',
            'task_server = duopal_mission.task_server:main',
            'mission_supervisor = duopal_mission.mission_supervisor:main',
        ],
    },
)
