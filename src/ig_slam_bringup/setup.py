from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'ig_slam_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Winston Chou',
    maintainer_email='wc2975@columbia.edu',
    description='Base simulation, SLAM (slam_toolbox), and navigation (Nav2) bringup for Information Gain SLAM.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'ground_truth_pose_node = ig_slam_bringup.ground_truth_pose_node:main',
            'slam_pose_node = ig_slam_bringup.slam_pose_node:main',
        ],
    },
)
