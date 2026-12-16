from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'autonomous_sweeper'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'),   glob('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'rviz'),   glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kelompok7',
    maintainer_email='sweeper-team@example.com',
    description='Coverage cleaning robot for Gazebo: planner, controller, Clean action server',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sensor_processor = autonomous_sweeper.sensor_processor:main',
            'motion_controller = autonomous_sweeper.motion_controller:main',
            'coverage_planner = autonomous_sweeper.coverage_planner:main',
            'cleaning_manager = autonomous_sweeper.cleaning_manager:main',
        ],
    },
)
