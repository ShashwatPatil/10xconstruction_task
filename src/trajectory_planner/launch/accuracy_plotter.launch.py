#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Declare launch arguments
        DeclareLaunchArgument(
            'max_trajectory_points',
            default_value='1000',
            description='Maximum number of trajectory points to store'
        ),
        
        DeclareLaunchArgument(
            'plot_update_rate',
            default_value='2.0',
            description='Rate of plot updates in Hz'
        ),
        
        DeclareLaunchArgument(
            'auto_save_plots',
            default_value='true',
            description='Whether to automatically save plots'
        ),
        
        DeclareLaunchArgument(
            'save_directory',
            default_value='.',
            description='Directory to save plots and metrics'
        ),
        
        # Accuracy Plotter Node
        Node(
            package='trajectory_planner',
            executable='accuracy_plotter',
            name='accuracy_plotter_node',
            output='screen',
            parameters=[{
                'max_trajectory_points': LaunchConfiguration('max_trajectory_points'),
                'plot_update_rate': LaunchConfiguration('plot_update_rate'),
                'auto_save_plots': LaunchConfiguration('auto_save_plots'),
                'save_directory': LaunchConfiguration('save_directory'),
                'odom_topic': '/odom',
                'path_topic': '/smoothed_path',
                'waypoints_topic': '/waypoints'
            }]
        )
    ])