#!/usr/bin/env python3
"""
Trajectory control launch file for TurtleBot3.
Launches trajectory planner, robot controller, and optionally RViz visualization.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate launch description."""
    
    declare_use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz visualization'
    )
    
    # Launch arguments
    declare_controller_type_arg = DeclareLaunchArgument(
        'controller_type',
        default_value='pure_pursuit',
        description='Controller type [pure_pursuit, stanley]'
    )
    
    declare_smoothing_method_arg = DeclareLaunchArgument(
        'smoothing_method',
        default_value='bspline',
        description='Path smoothing method [bspline, bezier, cubic_spline]'
    )
    
    declare_waypoints_file_arg = DeclareLaunchArgument(
        'waypoints_file',
        default_value='default_waypoints.yaml',
        description='Waypoints configuration file name'
    )
    
    # Configuration files
    trajectory_config = PathJoinSubstitution([
        FindPackageShare('trajectory_planner'),
        'config',
        'trajectory_params.yaml'
    ])
    
    controller_config = PathJoinSubstitution([
        FindPackageShare('robot_controller'),
        'config',
        'controller_params.yaml'
    ])
    
    # Trajectory planner node
    trajectory_planner = Node(
        package='trajectory_planner',
        executable='trajectory_planner_node',
        name='trajectory_planner_node',
        output='screen',
        parameters=[
            trajectory_config,
            {
                'smoothing_method': LaunchConfiguration('smoothing_method'),
                'frame_id': 'odom'
            }
        ]
    )
    
    # Robot controller node
    robot_controller = Node(
        package='robot_controller',
        executable='robot_controller_node',
        name='robot_controller_node',
        output='screen',
        parameters=[
            controller_config,
            {
                'controller_type': LaunchConfiguration('controller_type')
            }
        ]
    )
    
    # Static transform publisher for map->odom
    static_transform_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
    )
    
    # RViz visualization
    rviz_config = PathJoinSubstitution([
        FindPackageShare('tb3_simulation'),
        'config',
        'tb3_trajectory_control.rviz'
    ])
    
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_rviz'))
    )
    
    return LaunchDescription([
        # Launch arguments
        declare_use_rviz_arg,
        declare_controller_type_arg,
        declare_smoothing_method_arg,
        
        # Nodes
        static_transform_publisher,
        trajectory_planner,
        robot_controller,
        rviz_node
    ])