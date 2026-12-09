#!/usr/bin/env python3
"""Unified bringup for Information Gain SLAM: Gazebo + slam_toolbox + Nav2 + RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('ig_slam_bringup')
    launch_dir = os.path.join(pkg_bringup, 'launch')
    default_rviz = os.path.join(pkg_bringup, 'rviz', 'ig_slam.rviz')
    default_slam_params = os.path.join(pkg_bringup, 'config', 'slam_toolbox_params.yaml')
    default_nav2_params = os.path.join(pkg_bringup, 'config', 'nav2_params.yaml')
    default_experiment_config = os.path.join(pkg_bringup, 'config', 'experiment.yaml')

    experiment_config = LaunchConfiguration('experiment_config')
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    enable_slam = LaunchConfiguration('enable_slam')
    enable_nav2 = LaunchConfiguration('enable_nav2')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw = LaunchConfiguration('yaw')
    slam_params_file = LaunchConfiguration('slam_params_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    rviz_config = LaunchConfiguration('rviz_config')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'sim.launch.py')),
        launch_arguments={
            'experiment_config': experiment_config,
            'world': world,
            'headless': headless,
            'use_sim_time': use_sim_time,
            'x_pose': x_pose,
            'y_pose': y_pose,
            'yaw': yaw,
        }.items(),
    )

    # Slight startup stagger lets Gazebo publish /clock, /scan, and odom->base_footprint TF first
    slam_launch = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'slam.launch.py')),
                condition=IfCondition(enable_slam),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'slam_params_file': slam_params_file,
                }.items(),
            )
        ],
    )

    slam_pose_node = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='ig_slam_bringup',
                executable='slam_pose_node',
                name='slam_pose_node',
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
            )
        ],
    )

    nav2_launch = TimerAction(
        period=6.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation.launch.py')),
                condition=IfCondition(enable_nav2),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'params_file': nav2_params_file,
                }.items(),
            )
        ],
    )

    rviz_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                condition=IfCondition(use_rviz),
                arguments=['-d', rviz_config],
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'experiment_config',
            default_value=default_experiment_config,
            description='Path to shared experiment YAML configuration.',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='',
            description='World preset ("house" or "world") or .world path; defaults to experiment_config.',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo without GUI client when true.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock.',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 visualization.',
        ),
        DeclareLaunchArgument(
            'enable_slam',
            default_value='true',
            description='Launch slam_toolbox online async mapping.',
        ),
        DeclareLaunchArgument(
            'enable_nav2',
            default_value='true',
            description='Launch Nav2 navigation stack.',
        ),
        DeclareLaunchArgument(
            'x_pose',
            default_value='',
            description='Initial robot X position in Gazebo world frame; defaults to experiment_config.',
        ),
        DeclareLaunchArgument(
            'y_pose',
            default_value='',
            description='Initial robot Y position in Gazebo world frame; defaults to experiment_config.',
        ),
        DeclareLaunchArgument(
            'yaw',
            default_value='',
            description='Initial robot yaw orientation (radians); defaults to experiment_config.',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_slam_params,
            description='Path to slam_toolbox YAML parameters.',
        ),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=default_nav2_params,
            description='Path to Nav2 YAML parameters.',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz,
            description='Path to RViz2 configuration file.',
        ),
        sim_launch,
        slam_launch,
        slam_pose_node,
        nav2_launch,
        rviz_node,
    ])
