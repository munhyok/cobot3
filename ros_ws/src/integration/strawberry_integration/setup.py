from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'strawberry_integration'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='taewon',
    maintainer_email='taewon@cobot3.local',
    description='Stages 1-10 integration coordinator and launch package for cobot3.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'harvest_coordinator = strawberry_integration.harvest_coordinator_node:main',
        ],
    },
)
