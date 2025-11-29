#!/usr/bin/env python3
"""
Simplified launch file for testing trajectory accuracy plotter.
Launches only the essential nodes without visualization dependencies.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate launch description for accuracy testing."""
    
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
    
    # Accuracy plotter node
    accuracy_plotter = Node(
        package='trajectory_planner',
        executable='accuracy_plotter',
        name='accuracy_plotter_node',
        output='screen',
        parameters=[{
            'max_trajectory_points': 1000,
            'plot_update_rate': 2.0,
            'auto_save_plots': True,
            'save_directory': '.'
        }]
    )
    
    return LaunchDescription([
        # Launch arguments
        declare_controller_type_arg,
        declare_smoothing_method_arg,
        
        # Nodes
        trajectory_planner,
        robot_controller,
        accuracy_plotter
    ])