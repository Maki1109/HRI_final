import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'hri_perception'
nodes = ['mock_human_publisher', 'gz_human_mover', 'lidar_human_detector', 'oakd_human_detector', 'human_tracker',
         'yield_decision', 'yield_test_driver', 'aruco_detector', 'voice_command', 'gesture_command', 'web_dashboard',
         'tracker_eval', 'gt_localizer', 'behavior_manager', 'rgb_person_detector']

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'web'), glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='HRI team',
    maintainer_email='hri-team@example.com',
    description='Perception, Social Yielding và HRI cho TurtleBot 4',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [f'{n} = {package_name}.{n}:main' for n in nodes]},
)
