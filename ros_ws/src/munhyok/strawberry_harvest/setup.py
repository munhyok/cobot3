from glob import glob
import os

from setuptools import find_packages, setup

PACKAGE_NAME = 'strawberry_harvest'

setup(
    name=PACKAGE_NAME,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE_NAME]),
        ('share/' + PACKAGE_NAME, ['package.xml']),
        (os.path.join('share', PACKAGE_NAME, 'config'), glob('config/*.yaml')),
        (os.path.join('share', PACKAGE_NAME, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='munhyok',
    maintainer_email='munhyok@todo.todo',
    description='M0609 RG2 Cutter harvest control nodes (Step 1: adapter, gripper, motion).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'robot_control_adapter = strawberry_harvest.robot_control_adapter:main',
            'gripper_cutter_ctrl = strawberry_harvest.gripper_cutter_ctrl:main',
            'strawberry_motion_node = strawberry_harvest.strawberry_motion_node:main',
            'mock_grasp_point_server = strawberry_harvest.mock_grasp_point_server:main',
            'mock_harvest_runner = strawberry_harvest.mock_harvest_runner:main',
        ],
    },
)
