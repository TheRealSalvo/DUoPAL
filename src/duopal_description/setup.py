import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'duopal_description'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TheRealSalvo',
    maintainer_email='salva0729@gmail.com',
    description='TIAGo URDF rendering and per-robot post-processing',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'render_tiago = duopal_description.urdf_tools:main',
        ],
    },
)
