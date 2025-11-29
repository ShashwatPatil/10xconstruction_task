#!/usr/bin/env python3

import os
from typing import List, Optional

import numpy as np
import rclpy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

# Import our custom modules
from trajectory_planner.path_smoother import PathSmoother
from trajectory_planner.trajectory_generator import (
    TrajectoryGenerator,
    VelocityConstraints,
    VelocityProfile,
)

# Import custom interfaces (will be available after building)
try:
    from tb3_interfaces.msg import SmoothedPath, Trajectory, WaypointList
    CUSTOM_INTERFACES_AVAILABLE = True
except ImportError as e:
    print(f"Warning: Could not import custom interfaces: {e}")
    print("Please build the tb3_interfaces package first")
    CUSTOM_INTERFACES_AVAILABLE = False
    # Create dummy classes to avoid errors
    class SmoothedPath: pass
    class Trajectory: pass
    class WaypointList: pass


class TrajectoryPlannerNode(Node):
    """ROS2 node for trajectory planning and path smoothing."""
    
    def __init__(self):
        super().__init__('trajectory_planner_node')
        
        # Initialize parameters
        self._init_parameters()
        
        # Initialize path smoother and trajectory generator
        self.path_smoother = PathSmoother(self.smoothing_method)
        self.trajectory_generator = TrajectoryGenerator(VelocityProfile(self.velocity_profile))
        
        # Set velocity constraints
        constraints = VelocityConstraints(
            max_linear_vel=self.max_linear_vel,
            max_angular_vel=self.max_angular_vel,
            max_linear_accel=self.max_linear_accel,
            max_angular_accel=self.max_angular_accel,
            min_linear_vel=self.min_linear_vel
        )
        self.trajectory_generator.set_velocity_constraints(constraints)
        
        # QoS profiles
        self.qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Initialize ROS2 interfaces
        self._init_publishers()
        self._init_subscribers()
        
        # TF buffer for coordinate transformations
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # State variables
        self.current_waypoints: Optional[List] = None
        self.current_smoothed_path: Optional[tuple] = None
        self.current_trajectory: Optional[List] = None
        
        self.get_logger().info(f"Trajectory Planner Node initialized with {self.smoothing_method} smoothing")
        self.get_logger().info(f"Velocity profile: {self.velocity_profile}")
        
    def _init_parameters(self):
        """Initialize ROS2 parameters with defaults."""
        # Path smoothing parameters
        self.declare_parameter('smoothing_method', 'bspline')
        self.declare_parameter('num_path_points', 100)
        self.declare_parameter('smoothing_factor', 0.0)
        self.declare_parameter('spline_degree', 3)
        
        # Trajectory generation parameters
        self.declare_parameter('velocity_profile', 'trapezoidal')
        self.declare_parameter('trajectory_dt', 0.1)
        self.declare_parameter('total_time', 20.0)
        
        # Velocity constraints
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 1.0)
        self.declare_parameter('max_linear_accel', 0.5)
        self.declare_parameter('max_angular_accel', 1.0)
        self.declare_parameter('min_linear_vel', 0.05)
        
        # Visualization parameters
        self.declare_parameter('publish_markers', True)
        self.declare_parameter('frame_id', 'map')
        
        # Get parameter values
        self.smoothing_method = self.get_parameter('smoothing_method').get_parameter_value().string_value
        self.num_path_points = self.get_parameter('num_path_points').get_parameter_value().integer_value
        self.smoothing_factor = self.get_parameter('smoothing_factor').get_parameter_value().double_value
        self.spline_degree = self.get_parameter('spline_degree').get_parameter_value().integer_value
        
        self.velocity_profile = self.get_parameter('velocity_profile').get_parameter_value().string_value
        self.trajectory_dt = self.get_parameter('trajectory_dt').get_parameter_value().double_value
        self.total_time = self.get_parameter('total_time').get_parameter_value().double_value
        
        self.max_linear_vel = self.get_parameter('max_linear_vel').get_parameter_value().double_value
        self.max_angular_vel = self.get_parameter('max_angular_vel').get_parameter_value().double_value
        self.max_linear_accel = self.get_parameter('max_linear_accel').get_parameter_value().double_value
        self.max_angular_accel = self.get_parameter('max_angular_accel').get_parameter_value().double_value
        self.min_linear_vel = self.get_parameter('min_linear_vel').get_parameter_value().double_value
        
        self.publish_markers = self.get_parameter('publish_markers').get_parameter_value().bool_value
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        
    def _init_publishers(self):
        """Initialize ROS2 publishers."""
        # Path and trajectory publishers
        self.smoothed_path_pub = self.create_publisher(
            Path, 'smoothed_path', self.qos_profile
        )
        
        # Navigation path publisher for robot controller
        self.nav_path_pub = self.create_publisher(
            Path, 'nav_path', self.qos_profile
        )
        
        # Visualization publishers
        if self.publish_markers:
            self.marker_pub = self.create_publisher(
                MarkerArray, 'trajectory_markers', self.qos_profile
            )
            self.waypoint_marker_pub = self.create_publisher(
                MarkerArray, 'waypoint_markers', self.qos_profile
            )
        
        # Separate spline visualization publisher (always created)
        self.spline_vis_pub = self.create_publisher(
            MarkerArray, 'spline_vis', self.qos_profile
        )

        # Only create custom publishers if interfaces are available
        if CUSTOM_INTERFACES_AVAILABLE:
            self.smoothed_path_custom_pub = self.create_publisher(
                SmoothedPath, 'smoothed_path_custom', self.qos_profile
            )
            self.trajectory_pub = self.create_publisher(
                Trajectory, 'trajectory', self.qos_profile
            )
        else:
            self.smoothed_path_custom_pub = None
            self.trajectory_pub = None

    def _init_subscribers(self):
        """Initialize ROS2 subscribers."""
        # Only create custom subscribers if interfaces are available
        if CUSTOM_INTERFACES_AVAILABLE:
            self.waypoint_list_sub = self.create_subscription(
                WaypointList, 'waypoints', self.waypoint_list_callback, self.qos_profile
            )
        else:
            self.waypoint_list_sub = None
            self.get_logger().warning("Custom interfaces not available. Use standard ROS2 messages or build tb3_interfaces package.")
    
    def waypoint_list_callback(self, msg):
        """Handle waypoint list message."""
        waypoints = [(wp.x, wp.y) for wp in msg.waypoints]
        
        # Publish original waypoints spline visualization
        self.publish_original_spline_visualization(waypoints)
        
        self.process_waypoints(waypoints)
    
    def process_waypoints(self, waypoints: List[tuple]):
        """Process waypoints through smoothing and trajectory generation pipeline."""
        if len(waypoints) < 2:
            self.get_logger().warning("Need at least 2 waypoints for processing")
            return
        
        self.current_waypoints = waypoints
        
        # Step 1: Path smoothing
        x_smooth, y_smooth = self.path_smoother.smooth_path(
            waypoints, 
            num_points=self.num_path_points,
            smoothing_factor=self.smoothing_factor,
            degree=self.spline_degree
        )
        
        self.current_smoothed_path = (x_smooth, y_smooth)
        self.get_logger().info(f"Generated smoothed path with {len(x_smooth)} points")
        
        # Step 2: Trajectory generation
        trajectory_points = self.trajectory_generator.generate_trajectory(
            x_smooth, y_smooth, 
            total_time=self.total_time,
            dt=self.trajectory_dt
        )
        
        self.current_trajectory = trajectory_points
        
        # Step 3: Publish results
        self.publish_smoothed_path(x_smooth, y_smooth)
        self.publish_trajectory(trajectory_points)
        
        if self.publish_markers:
            self.publish_visualization_markers()

    
    def publish_smoothed_path(self, x_smooth: np.ndarray, y_smooth: np.ndarray):
        """Publish smoothed path as ROS2 Path message for visualization."""
        # Publish to /smoothed_path topic for RViz visualization  
        path_msg = Path()
        path_msg.header = Header()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self.frame_id
        
        # Add orientation to path points for better visualization
        for i, (x, y) in enumerate(zip(x_smooth, y_smooth)):
            pose_stamped = PoseStamped()
            pose_stamped.header = path_msg.header
            pose_stamped.pose.position.x = float(x)
            pose_stamped.pose.position.y = float(y)
            pose_stamped.pose.position.z = 0.0
            
            # Calculate orientation from path direction
            if i < len(x_smooth) - 1:
                dx = x_smooth[i+1] - x_smooth[i]
                dy = y_smooth[i+1] - y_smooth[i]
                yaw = np.arctan2(dy, dx)
            else:
                # Use previous direction for last point
                if i > 0:
                    dx = x_smooth[i] - x_smooth[i-1]
                    dy = y_smooth[i] - y_smooth[i-1]
                    yaw = np.arctan2(dy, dx)
                else:
                    yaw = 0.0
                    
            # Convert yaw to quaternion
            pose_stamped.pose.orientation.z = np.sin(yaw / 2.0)
            pose_stamped.pose.orientation.w = np.cos(yaw / 2.0)
            
            path_msg.poses.append(pose_stamped)
        
        # Publish smoothed path for visualization
        self.smoothed_path_pub.publish(path_msg)
        
        # Also publish as nav_msgs/Path for controller
        self.nav_path_pub.publish(path_msg)
        
        self.get_logger().info(f"Published smoothed path with {len(path_msg.poses)} poses")
    
    def publish_trajectory(self, trajectory_points: List):
        """Publish trajectory points."""
        # Convert to nav_msgs/Path for visualization
        path_msg = Path()
        path_msg.header = Header()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self.frame_id
        
        for point in trajectory_points:
            pose_stamped = PoseStamped()
            pose_stamped.header = path_msg.header
            pose_stamped.pose.position.x = point.x
            pose_stamped.pose.position.y = point.y
            pose_stamped.pose.position.z = 0.0
            
            # Set orientation from yaw
            pose_stamped.pose.orientation.z = np.sin(point.yaw / 2.0)
            pose_stamped.pose.orientation.w = np.cos(point.yaw / 2.0)
            
            path_msg.poses.append(pose_stamped)
        
        self.nav_path_pub.publish(path_msg)

    # can be completly removed, only for visualization
    def publish_original_spline_visualization(self, waypoints):
        """Publish visualization of the original spline through all waypoints."""
        if len(waypoints) < 2:
            return
            
        self.get_logger().info(f"🎯 Publishing original spline visualization for {len(waypoints)} waypoints")
        
        # Create ONE comprehensive spline through ALL waypoints
        x_spline, y_spline = self.path_smoother.smooth_path(
            waypoints,
            num_points=200,  # High resolution for visualization
            smoothing_factor=self.smoothing_factor,
            degree=self.spline_degree
        )
        
        spline_markers = MarkerArray()
        
        # Original waypoints as GREEN spheres (smaller)
        for i, (x, y) in enumerate(waypoints):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "original_waypoints"
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = float(x)
            marker.pose.position.y = float(y)
            marker.pose.position.z = 0.15
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.05  # Smaller
            marker.scale.y = 0.05  # Smaller
            marker.scale.z = 0.05  # Smaller
            marker.color.a = 1.0
            marker.color.r = 0.0  # Green
            marker.color.g = 1.0  # Green
            marker.color.b = 0.0  # Green
            spline_markers.markers.append(marker)
        
        # Smoothed path intermediate points as CYAN spheres (very small)
        for i in range(0, len(x_spline), max(1, len(x_spline)//50)):  # Sample every few points
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "smoothed_waypoints"
            marker.id = i + 1000  # Offset to avoid ID conflicts
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = float(x_spline[i])
            marker.pose.position.y = float(y_spline[i])
            marker.pose.position.z = 0.08
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.02  # Very small
            marker.scale.y = 0.02  # Very small
            marker.scale.z = 0.02  # Very small
            marker.color.a = 0.8
            marker.color.r = 0.0  # Cyan
            marker.color.g = 1.0  # Cyan
            marker.color.b = 1.0  # Cyan
            spline_markers.markers.append(marker)
        
        # Spline curve as blue line strip
        if len(x_spline) > 1:
            line_marker = Marker()
            line_marker.header.frame_id = "map"
            line_marker.header.stamp = self.get_clock().now().to_msg()
            line_marker.ns = "spline_curve"
            line_marker.id = 1000
            line_marker.type = Marker.LINE_STRIP
            line_marker.action = Marker.ADD
            line_marker.pose.orientation.w = 1.0
            line_marker.scale.x = 0.01  # Line width
            line_marker.color.a = 1.0
            line_marker.color.r = 0.0
            line_marker.color.g = 0.0
            line_marker.color.b = 1.0
            
            from geometry_msgs.msg import Point
            for x, y in zip(x_spline, y_spline):
                point = Point()
                point.x = float(x)
                point.y = float(y)
                point.z = 0.05
                line_marker.points.append(point)
            
            spline_markers.markers.append(line_marker)
        
        self.spline_vis_pub.publish(spline_markers)
        self.get_logger().info("✅ Published original spline visualization")
    
    def publish_visualization_markers(self):
        """Publish visualization markers for RViz."""
        if not self.current_waypoints or not self.current_smoothed_path:
            return
        
        # Waypoint markers
        waypoint_markers = MarkerArray()
        for i, (x, y) in enumerate(self.current_waypoints):
            marker = Marker()
            marker.header.frame_id = self.frame_id
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "waypoints"
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.1
            marker.scale.x = 0.2
            marker.scale.y = 0.2
            marker.scale.z = 0.2
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 1.0
            waypoint_markers.markers.append(marker)
        
        self.waypoint_marker_pub.publish(waypoint_markers)
        
        # Trajectory velocity markers
        if self.current_trajectory:
            trajectory_markers = MarkerArray()
            
            for i, point in enumerate(self.current_trajectory[::5]):  # Every 5th point
                marker = Marker()
                marker.header.frame_id = self.frame_id
                marker.header.stamp = self.get_clock().now().to_msg()
                marker.ns = "trajectory_velocities"
                marker.id = i
                marker.type = Marker.ARROW
                marker.action = Marker.ADD
                
                # Position
                marker.pose.position.x = point.x
                marker.pose.position.y = point.y
                marker.pose.position.z = 0.05
                
                # Orientation
                marker.pose.orientation.z = np.sin(point.yaw / 2.0)
                marker.pose.orientation.w = np.cos(point.yaw / 2.0)
                
                # Scale based on velocity
                vel_scale = point.linear_vel / self.max_linear_vel
                marker.scale.x = max(0.1, vel_scale * 0.5)
                marker.scale.y = 0.05
                marker.scale.z = 0.05
                
                # Color based on velocity
                marker.color.r = vel_scale
                marker.color.g = 1.0 - vel_scale
                marker.color.b = 0.0
                marker.color.a = 0.7
                
                trajectory_markers.markers.append(marker)
            
            self.marker_pub.publish(trajectory_markers)
    
    def load_waypoints_from_file(self, file_path: str) -> bool:
        """Load waypoints from YAML file."""
        try:
            with open(file_path, 'r') as file:
                data = yaml.safe_load(file)
                waypoints = [(wp['x'], wp['y']) for wp in data['waypoints']]
                self.process_waypoints(waypoints)
                return True
        except Exception as e:
            self.get_logger().error(f"Failed to load waypoints from {file_path}: {e}")
            return False


def main(args=None):
    """Main function."""
    rclpy.init(args=args)
    
    node = TrajectoryPlannerNode()
    
    # Example: Load waypoints from file if exists
    config_path = os.path.join(
        os.path.dirname(__file__), '..', 'config', 'example_waypoints.yaml'
    )
    if os.path.exists(config_path):
        node.load_waypoints_from_file(config_path)
    
    rclpy.spin(node)

if __name__ == '__main__':
    main()