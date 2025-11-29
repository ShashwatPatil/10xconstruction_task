#!/usr/bin/env python3

import math
import time
from collections import deque
from typing import List, Optional, Tuple

# Set matplotlib backend before importing pyplot
import matplotlib

matplotlib.use('Agg')  # Use non-interactive backend for stability
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

try:
    from tb3_interfaces.msg import WaypointList
    CUSTOM_INTERFACES_AVAILABLE = True
except ImportError:
    print("Warning: Could not import tb3_interfaces. Make sure to build the workspace first.")
    CUSTOM_INTERFACES_AVAILABLE = False
    # Create dummy class
    class WaypointList:
        pass


class AccuracyPlotterNode(Node):
    """ROS2 node for plotting and analyzing trajectory tracking accuracy."""
    
    def __init__(self):
        super().__init__('accuracy_plotter_node')
        
        # Initialize parameters
        self._init_parameters()
        
        # Data storage
        self.waypoints: List[Tuple[float, float]] = []
        self.generated_path: List[Tuple[float, float]] = []
        self.actual_trajectory: deque = deque(maxlen=self.max_trajectory_points)
        
        # Tracking variables
        self.start_time: Optional[float] = None
        self.is_tracking = False
        self.plot_timer = None
        self.is_shutdown = False  # Add shutdown flag
        
        # QoS profile
        self.qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Initialize subscribers
        self._init_subscribers()
        
        self.get_logger().info("Accuracy Plotter Node initialized")
        self.get_logger().info("Collecting trajectory data... Press Ctrl+C to generate analysis plots.")
        
    def _init_parameters(self):
        """Initialize ROS2 parameters."""
        self.declare_parameter('max_trajectory_points', 1000)
        self.declare_parameter('plot_update_rate', 2.0)  # Hz
        self.declare_parameter('auto_save_plots', True)
        self.declare_parameter('save_directory', '.')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('path_topic', '/smoothed_path')
        self.declare_parameter('waypoints_topic', '/waypoints')
        
        self.max_trajectory_points = self.get_parameter('max_trajectory_points').get_parameter_value().integer_value
        self.plot_update_rate = self.get_parameter('plot_update_rate').get_parameter_value().double_value
        self.auto_save_plots = self.get_parameter('auto_save_plots').get_parameter_value().bool_value
        self.save_directory = self.get_parameter('save_directory').get_parameter_value().string_value
        self.odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        self.path_topic = self.get_parameter('path_topic').get_parameter_value().string_value
        self.waypoints_topic = self.get_parameter('waypoints_topic').get_parameter_value().string_value
        
    def _init_subscribers(self):
        """Initialize ROS2 subscribers."""
        # Odometry subscriber for actual trajectory
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, self.qos_profile
        )
        
        # Path subscriber for generated trajectory
        self.path_sub = self.create_subscription(
            Path, self.path_topic, self.path_callback, self.qos_profile
        )
        
        # Waypoints subscriber - only if custom interfaces are available
        if CUSTOM_INTERFACES_AVAILABLE:
            self.waypoints_sub = self.create_subscription(
                WaypointList, self.waypoints_topic, self.waypoints_callback, self.qos_profile
            )
        else:
            self.waypoints_sub = None
            self.get_logger().warning("Custom interfaces not available. Waypoints subscription disabled.")
        
    def waypoints_callback(self, msg: WaypointList):
        """Handle waypoint list message."""
        if not CUSTOM_INTERFACES_AVAILABLE:
            return
            
        self.waypoints = [(wp.x, wp.y) for wp in msg.waypoints]
        self.get_logger().info(f"Received {len(self.waypoints)} waypoints")
        
        # Start tracking when we get waypoints
        if not self.is_tracking:
            self.start_tracking()
            
    def path_callback(self, msg: Path):
        """Handle generated path message."""
        self.generated_path = [(pose.pose.position.x, pose.pose.position.y) 
                              for pose in msg.poses]
        self.get_logger().info(f"Received generated path with {len(self.generated_path)} points")
        
    def odom_callback(self, msg: Odometry):
        """Handle odometry message to track actual trajectory."""
        if not self.is_tracking:
            return
            
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        
        # Extract yaw from quaternion
        quat = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (quat.w * quat.z + quat.x * quat.y),
            1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z)
        )
        
        linear_vel = msg.twist.twist.linear.x
        angular_vel = msg.twist.twist.angular.z
        
        timestamp = time.time()
        
        self.actual_trajectory.append({
            'x': x, 'y': y, 'yaw': yaw,
            'linear_vel': linear_vel, 'angular_vel': angular_vel,
            'timestamp': timestamp
        })
        
        # Log every 50th point to avoid spam
        if len(self.actual_trajectory) % 50 == 0:
            self.get_logger().info(f"Collected {len(self.actual_trajectory)} trajectory points")
        
    def start_tracking(self):
        """Start trajectory tracking."""
        self.is_tracking = True
        self.start_time = time.time()
        self.get_logger().info("Started trajectory data collection")
        
    def stop_tracking(self):
        """Stop trajectory tracking."""
        if self.is_shutdown:
            return  # Already shutting down
            
        self.is_tracking = False
        
        # Generate final plots BEFORE setting shutdown flag
        try:
            self.get_logger().info("Generating trajectory analysis plots...")
            self.generate_final_plots()
        except Exception as e:
            self.get_logger().error(f"Error generating final plots: {e}")
        
        # Now set shutdown flag
        self.is_shutdown = True
        self.get_logger().info("Trajectory analysis complete")
        
    def _plot_trajectory_comparison(self, ax):
        """Plot waypoints, generated path, and actual trajectory."""
        # Plot waypoints
        if self.waypoints:
            wx, wy = zip(*self.waypoints)
            ax.scatter(wx, wy, c='red', s=100, marker='s', label='Waypoints', zorder=5)
            ax.plot(wx, wy, 'r--', alpha=0.5, linewidth=1, label='Waypoint sequence')
        
        # Plot generated path
        if self.generated_path:
            gx, gy = zip(*self.generated_path)
            ax.plot(gx, gy, 'blue', linewidth=2, label='Generated Path', alpha=0.7)
        
        # Plot actual trajectory
        if len(self.actual_trajectory) > 1:
            ax_traj = [point['x'] for point in self.actual_trajectory]
            ay_traj = [point['y'] for point in self.actual_trajectory]
            ax.plot(ax_traj, ay_traj, 'green', linewidth=2, label='Actual Trajectory')
            
            # Mark start and end points
            ax.scatter(ax_traj[0], ay_traj[0], c='darkgreen', s=150, marker='o', 
                      label='Start', zorder=6)
            ax.scatter(ax_traj[-1], ay_traj[-1], c='darkred', s=150, marker='X', 
                      label='End', zorder=6)
        
        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_title('Trajectory Comparison')
        ax.legend()
        ax.grid(True, alpha=0.3)
        ax.set_aspect('equal', adjustable='box')
        
    def _plot_cross_track_error(self, ax):
        """Plot cross-track error over time."""
        if len(self.actual_trajectory) < 2 or not self.generated_path:
            ax.set_title('Cross-track Error (Insufficient Data)')
            return
            
        errors = []
        timestamps = []
        
        for point in self.actual_trajectory:
            error = self.calculate_cross_track_error(point['x'], point['y'])
            errors.append(error)
            timestamps.append(point['timestamp'] - self.start_time if self.start_time else 0)
        
        ax.plot(timestamps, errors, 'purple', linewidth=2)
        ax.axhline(y=0, color='black', linestyle='--', alpha=0.5)
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Cross-track Error (m)')
        ax.set_title('Cross-track Error Over Time')
        ax.grid(True, alpha=0.3)
        
        # Add statistics
        if errors:
            mean_error = np.mean(np.abs(errors))
            max_error = np.max(np.abs(errors))
            ax.text(0.02, 0.98, f'Mean |Error|: {mean_error:.3f}m\\nMax |Error|: {max_error:.3f}m', 
                   transform=ax.transAxes, verticalalignment='top',
                   bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))
    
    def _plot_velocity_profile(self, ax):
        """Plot velocity profile over time."""
        if len(self.actual_trajectory) < 2:
            ax.set_title('Velocity Profile (Insufficient Data)')
            return
        
        timestamps = []
        linear_vels = []
        angular_vels = []
        
        for point in self.actual_trajectory:
            timestamps.append(point['timestamp'] - self.start_time if self.start_time else 0)
            linear_vels.append(point['linear_vel'])
            angular_vels.append(point['angular_vel'])
        
        ax.plot(timestamps, linear_vels, 'blue', linewidth=2, label='Linear Velocity')
        ax.plot(timestamps, angular_vels, 'orange', linewidth=2, label='Angular Velocity')
        
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Velocity (m/s, rad/s)')
        ax.set_title('Velocity Profile')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
    def _plot_error_statistics(self, ax):
        """Plot error distribution and statistics."""
        if len(self.actual_trajectory) < 10 or not self.generated_path:
            ax.set_title('Error Statistics (Insufficient Data)')
            return
        
        # Calculate errors for histogram
        errors = []
        for point in self.actual_trajectory:
            error = self.calculate_cross_track_error(point['x'], point['y'])
            errors.append(abs(error))
        
        if not errors:
            return
            
        # Plot histogram
        ax.hist(errors, bins=20, alpha=0.7, color='skyblue', edgecolor='black')
        ax.set_xlabel('Absolute Cross-track Error (m)')
        ax.set_ylabel('Frequency')
        ax.set_title('Error Distribution')
        ax.grid(True, alpha=0.3)
        
        # Add statistics text
        mean_error = np.mean(errors)
        std_error = np.std(errors)
        max_error = np.max(errors)
        
        stats_text = f'Mean: {mean_error:.3f}m\\nStd: {std_error:.3f}m\\nMax: {max_error:.3f}m\\nSamples: {len(errors)}'
        ax.text(0.98, 0.98, stats_text, transform=ax.transAxes, 
               verticalalignment='top', horizontalalignment='right',
               bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))
    
    
    def calculate_cross_track_error(self, x: float, y: float) -> float:
        """Calculate cross-track error from generated path."""
        if not self.generated_path:
            return 0.0
            
        min_distance = float('inf')
        
        # Find minimum distance to path
        for px, py in self.generated_path:
            distance = math.sqrt((x - px)**2 + (y - py)**2)
            min_distance = min(min_distance, distance)
        
        return min_distance
    
    def calculate_path_following_metrics(self) -> dict:
        """Calculate comprehensive path following metrics."""
        if len(self.actual_trajectory) < 2 or not self.generated_path:
            return {}
        
        # Cross-track errors
        cross_track_errors = []
        for point in self.actual_trajectory:
            error = self.calculate_cross_track_error(point['x'], point['y'])
            cross_track_errors.append(error)
        
        # Calculate path completion
        if self.waypoints and len(self.actual_trajectory) > 0:
            start_point = self.actual_trajectory[0]
            end_point = self.actual_trajectory[-1]
            target_start = self.waypoints[0]
            target_end = self.waypoints[-1]
            
            total_target_distance = math.sqrt(
                (target_end[0] - target_start[0])**2 + 
                (target_end[1] - target_start[1])**2
            )
            
            actual_progress = math.sqrt(
                (end_point['x'] - start_point['x'])**2 + 
                (end_point['y'] - start_point['y'])**2
            )
            
            completion_ratio = actual_progress / total_target_distance if total_target_distance > 0 else 0
        else:
            completion_ratio = 0
        
        metrics = {
            'mean_cross_track_error': np.mean(cross_track_errors) if cross_track_errors else 0,
            'max_cross_track_error': np.max(cross_track_errors) if cross_track_errors else 0,
            'std_cross_track_error': np.std(cross_track_errors) if cross_track_errors else 0,
            'path_completion_ratio': completion_ratio,
            'total_distance_traveled': self._calculate_total_distance(),
            'average_speed': self._calculate_average_speed(),
            'trajectory_points': len(self.actual_trajectory)
        }
        
        return metrics
    
    def _calculate_total_distance(self) -> float:
        """Calculate total distance traveled."""
        if len(self.actual_trajectory) < 2:
            return 0.0
            
        total_distance = 0.0
        for i in range(1, len(self.actual_trajectory)):
            p1 = self.actual_trajectory[i-1]
            p2 = self.actual_trajectory[i]
            distance = math.sqrt((p2['x'] - p1['x'])**2 + (p2['y'] - p1['y'])**2)
            total_distance += distance
        
        return total_distance
    
    def _calculate_average_speed(self) -> float:
        """Calculate average speed during trajectory."""
        if len(self.actual_trajectory) < 2:
            return 0.0
            
        speeds = [abs(point['linear_vel']) for point in self.actual_trajectory]
        return np.mean(speeds) if speeds else 0.0
    
    def generate_final_plots(self):
        """Generate and save final analysis plots."""
        if not self.auto_save_plots:
            self.get_logger().info("Auto save plots is disabled, skipping plot generation")
            return
            
        # Check if we have enough data
        if len(self.actual_trajectory) < 2:
            self.get_logger().warning("Insufficient trajectory data for plotting (need at least 2 points)")
            return
            
        self.get_logger().info(f"Generating plots with {len(self.actual_trajectory)} trajectory points, "
                              f"{len(self.waypoints)} waypoints, {len(self.generated_path)} path points")
            
        try:
            import os
            
            # Create save directory if it doesn't exist
            os.makedirs(self.save_directory, exist_ok=True)
            
            # Create the plots
            fig, axes = plt.subplots(2, 2, figsize=(15, 12))
            fig.suptitle('TurtleBot3 Trajectory Tracking Accuracy Analysis', fontsize=16)
            
            # Generate all plots
            self._plot_trajectory_comparison(axes[0, 0])
            self._plot_cross_track_error(axes[0, 1])
            self._plot_velocity_profile(axes[1, 0])
            self._plot_error_statistics(axes[1, 1])
            
            plt.tight_layout()
            
            # Save the plot
            timestamp = time.strftime("%Y%m%d_%H%M%S")
            filename = f"trajectory_analysis_{timestamp}.png"
            filepath = os.path.join(self.save_directory, filename)
            
            plt.savefig(filepath, dpi=300, bbox_inches='tight')
            plt.close(fig)  # Close the figure to free memory
            
            self.get_logger().info(f"Saved plots to: {filepath}")
            
            # Calculate and log metrics
            metrics = self.calculate_path_following_metrics()
            if metrics:
                self.get_logger().info("=== TRAJECTORY TRACKING METRICS ===")
                for key, value in metrics.items():
                    self.get_logger().info(f"{key}: {value:.4f}")
                
                # Save metrics to file
                metrics_filename = f"trajectory_metrics_{timestamp}.txt"
                metrics_filepath = os.path.join(self.save_directory, metrics_filename)
                with open(metrics_filepath, 'w') as f:
                    f.write("TRAJECTORY TRACKING METRICS\n")
                    f.write("=" * 30 + "\n")
                    for key, value in metrics.items():
                        f.write(f"{key}: {value:.4f}\n")
                self.get_logger().info(f"Saved metrics to: {metrics_filepath}")
                
        except Exception as e:
            self.get_logger().error(f"Error in generate_final_plots: {e}")


def main(args=None):
    """Main function."""
    rclpy.init(args=args)
    node = None
    
    try:
        node = AccuracyPlotterNode()
        
        # Simple spin with keyboard interrupt handling
        rclpy.spin(node)
        
    except KeyboardInterrupt:
        if node:
            node.get_logger().info("Ctrl+C pressed. Generating final analysis...")
    except Exception as e:
        print(f"Error in accuracy plotter node: {e}")
    finally:
        if node and not node.is_shutdown:
            try:
                node.stop_tracking()
            except Exception:
                pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()