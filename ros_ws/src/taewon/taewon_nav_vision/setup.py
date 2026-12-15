from glob import glob
import os

from setuptools import find_packages, setup

PACKAGE_NAME = 'taewon_nav_vision'

setup(
    name=PACKAGE_NAME,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE_NAME]),
        ('share/' + PACKAGE_NAME, ['package.xml']),
        (os.path.join('share', PACKAGE_NAME, 'config'), glob('config/*.yaml')),
        (os.path.join('share', PACKAGE_NAME, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', PACKAGE_NAME, 'maps'), glob('maps/*')),
        (os.path.join('share', PACKAGE_NAME, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='taewon',
    maintainer_email='xodnjs6548@gmail.com',
    description='Project 3 steps 1-5 navigation, zone geofencing, and 1st vision package.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'zone_camera_bridge = taewon_nav_vision.zone_camera_bridge_node:main',
            'strawberry_detector_node = taewon_nav_vision.strawberry_detector_node:main',
            'nav2_patrol_node = taewon_nav_vision.nav2_patrol_node:main',
            'tf_broadcaster = taewon_nav_vision.tf_broadcaster_node:main',
        ],
    },
)
