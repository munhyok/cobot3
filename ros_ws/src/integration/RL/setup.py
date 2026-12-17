from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'integration_rl'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'models'), glob('models/*.npz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cobot3',
    maintainer_email='cobot3@cobot3.local',
    description='integration_v3 full cycle + RL (Option-Critic) approach in the harvest motion node.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'zone_patrol = integration_rl.zone_patrol_node:main',
            'harvest_coordinator_v2 = integration_rl.harvest_coordinator_v2_node:main',
            'crate_manager = integration_rl.crate_manager_node:main',
            'place_controller = integration_rl.place_controller_node:main',
            'transport_exchange = integration_rl.transport_exchange_node:main',
            'db_logger = integration_rl.db_logger_node:main',
            'rl_motion_node = integration_rl.rl_motion_node:main',
        ],
    },
)
