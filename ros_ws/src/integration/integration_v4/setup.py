from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'integration_v4'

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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cobot3',
    maintainer_email='cobot3@cobot3.local',
    description='Zone-stop harvesting for the 1m_test_v2 map.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'zone_patrol = integration_v4.zone_patrol_node:main',
            'harvest_coordinator_v2 = integration_v4.harvest_coordinator_v2_node:main',
            'crate_manager = integration_v4.crate_manager_node:main',
            'place_controller = integration_v4.place_controller_node:main',
            'place_controller_3x5 = integration_v4.place_controller_3x5_node:main',
            'transport_exchange = integration_v4.transport_exchange_node:main',
            'db_logger = integration_v4.db_logger_node:main',
        ],
    },
)
