#!/usr/bin/env python3

import math
from enum import Enum
from typing import List

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

# Import our controllers
from robot_controller.pure_pursuit import (
    ControlCommand,
    PurePursuitController,
    PurePursuitParams,
    RobotState,
)
from robot_controller.stanley_controller import StanleyController, StanleyParams
from tb3_interfaces.msg import Trajectory


class ControllerType(Enum):
    """Available controller types."""
    PURE_PURSUIT = "pure_pursuit"
    STANLEY = "stanley"

class RobotControllerNode(Node):
    """ROS2 node for robot trajectory tracking control."""
    
    def __init__(self):
        super().__init__('robot_controller_node')
        
        # Initialize parameters
        self._init_parameters()
        
        # Initialize controller
        self.controller = self._create_controller()
        
        # Robot state
        self.current_state = RobotState(0.0, 0.0, 0.0, 0.0, 0.0)
        self.trajectory_points: List = []
        self.current_trajectory_idx = 0
        
        # Control state
        self.is_following_trajectory = False
        self.trajectory_complete = False
        
        # QoS profiles
        self.qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Initialize ROS2 interfaces
        self._init_publishers()
        self._init_subscribers()
        
        # TF for coordinate transformations
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Control timer
        self.control_timer = self.create_timer(self.control_frequency, self.control_loop)
        
        self.get_logger().info(f"Robot Controller Node initialized with {self.controller_type.value} controller")
        self.get_logger().info(f"Control frequency: {1.0/self.control_frequency:.1f} Hz")
        
    def _init_parameters(self):
        """Initialize ROS2 parameters."""
        # Controller selection
        self.declare_parameter('controller_type', 'pure_pursuit')
        self.declare_parameter('control_frequency', 10.0)  # Hz
        
        # Pure Pursuit parameters
        self.declare_parameter('pp_lookahead_distance', 0.5)
        self.declare_parameter('pp_min_lookahead', 0.2)
        self.declare_parameter('pp_max_lookahead', 2.0)
        self.declare_parameter('pp_lookahead_ratio', 0.1)
        
        # Stanley parameters
        self.declare_parameter('stanley_k_e', 0.5)
        self.declare_parameter('stanley_k_v', 10.0)
        self.declare_parameter('stanley_k_soft', 1.0)
        
        # Robot parameters
        self.declare_parameter('wheel_base', 0.16)
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 1.0)
        self.declare_parameter('position_tolerance', 0.1)
        self.declare_parameter('yaw_tolerance', 0.1)
        
        # Topic names
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('trajectory_topic', '/trajectory')
        self.declare_parameter('path_topic', '/smoothed_path')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('global_frame', 'map')
        
        # Get parameter values
        controller_str = self.get_parameter('controller_type').get_parameter_value().string_value
        self.controller_type = ControllerType(controller_str)
        self.control_frequency = 1.0 / self.get_parameter('control_frequency').get_parameter_value().double_value
        
        self.pp_lookahead_distance = self.get_parameter('pp_lookahead_distance').get_parameter_value().double_value
        self.pp_min_lookahead = self.get_parameter('pp_min_lookahead').get_parameter_value().double_value
        self.pp_max_lookahead = self.get_parameter('pp_max_lookahead').get_parameter_value().double_value
        self.pp_lookahead_ratio = self.get_parameter('pp_lookahead_ratio').get_parameter_value().double_value
        
        self.stanley_k_e = self.get_parameter('stanley_k_e').get_parameter_value().double_value
        self.stanley_k_v = self.get_parameter('stanley_k_v').get_parameter_value().double_value
        self.stanley_k_soft = self.get_parameter('stanley_k_soft').get_parameter_value().double_value
        
        self.wheel_base = self.get_parameter('wheel_base').get_parameter_value().double_value
        self.max_linear_vel = self.get_parameter('max_linear_vel').get_parameter_value().double_value
        self.max_angular_vel = self.get_parameter('max_angular_vel').get_parameter_value().double_value
        self.position_tolerance = self.get_parameter('position_tolerance').get_parameter_value().double_value
        self.yaw_tolerance = self.get_parameter('yaw_tolerance').get_parameter_value().double_value
        
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        self.odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        self.trajectory_topic = self.get_parameter('trajectory_topic').get_parameter_value().string_value
        self.path_topic = self.get_parameter('path_topic').get_parameter_value().string_value
        self.robot_frame = self.get_parameter('robot_frame').get_parameter_value().string_value
        self.global_frame = self.get_parameter('global_frame').get_parameter_value().string_value
    
    def _create_controller(self):
        """Create the appropriate controller based on parameters."""
        if self.controller_type == ControllerType.PURE_PURSUIT:
            params = PurePursuitParams(
                lookahead_distance=self.pp_lookahead_distance,
                min_lookahead=self.pp_min_lookahead,
                max_lookahead=self.pp_max_lookahead,
                lookahead_ratio=self.pp_lookahead_ratio,
                wheel_base=self.wheel_base,
                max_angular_vel=self.max_angular_vel,
                position_tolerance=self.position_tolerance,
                yaw_tolerance=self.yaw_tolerance
            )
            return PurePursuitController(params)
        
        elif self.controller_type == ControllerType.STANLEY:
            params = StanleyParams(
                k_e=self.stanley_k_e,
                k_v=self.stanley_k_v,
                k_soft=self.stanley_k_soft,
                max_angular_vel=self.max_angular_vel,
                position_tolerance=self.position_tolerance,
                yaw_tolerance=self.yaw_tolerance,
                wheel_base=self.wheel_base
            )
            return StanleyController(params)
        
        else:
            raise ValueError(f"Unknown controller type: {self.controller_type}")
    
    def _init_publishers(self):
        """Initialize ROS2 publishers."""
        self.cmd_vel_pub = self.create_publisher(
            Twist, self.cmd_vel_topic, self.qos_profile
        )
        
    def _init_subscribers(self):
        """Initialize ROS2 subscribers."""
        # Odometry subscriber
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, self.qos_profile
        )
        
        # Path subscriber (for simple path following)
        self.path_sub = self.create_subscription(
            Path, self.path_topic, self.path_callback, self.qos_profile
        )

    
    def odom_callback(self, msg: Odometry):
        """Handle odometry updates."""
        # Update robot state from odometry
        pose = msg.pose.pose
        twist = msg.twist.twist
        
        # Extract position and orientation
        x = pose.position.x
        y = pose.position.y
        
        # Convert quaternion to yaw
        quat = pose.orientation
        yaw = math.atan2(
            2.0 * (quat.w * quat.z + quat.x * quat.y),
            1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z)
        )
        
        # Update robot state
        self.current_state = RobotState(
            x=x, y=y, yaw=yaw,
            linear_vel=twist.linear.x,
            angular_vel=twist.angular.z
        )
    
    def path_callback(self, msg: Path):
        """Handle path messages."""
        if not msg.poses:
            return
        
        # Convert path to list of (x, y) points
        path_points = []
        for pose_stamped in msg.poses:
            x = pose_stamped.pose.position.x
            y = pose_stamped.pose.position.y
            path_points.append((x, y))
        
        # Set path for controller
        self.controller.set_path(path_points)
        self.is_following_trajectory = True
        self.trajectory_complete = False
        
        self.get_logger().info(f"Received path with {len(path_points)} points")
    
    def control_loop(self):
        """Main control loop - simplified for path following."""
        if not self.is_following_trajectory:
            # Send zero velocity when not following trajectory
            self._publish_zero_velocity()
            return

        # Check if trajectory is complete using controller's built-in method
        if self.controller.is_path_complete(self.current_state):
            if not self.trajectory_complete:
                self.get_logger().info("Path following complete!")
                self.trajectory_complete = True
                self.is_following_trajectory = False
            self._publish_zero_velocity()
            return

        # Get target velocity
        target_velocity = self._get_target_velocity()

        command = self.controller.compute_control(self.current_state, target_velocity)
        
        # Publish velocity command
        self._publish_velocity_command(command)
        
        # Log control info periodically
        if hasattr(self, '_last_log_time'):
            if self.get_clock().now().nanoseconds - self._last_log_time > 2e9:  # 2 seconds
                self._log_control_status(command)
                self._last_log_time = self.get_clock().now().nanoseconds
        else:
            self._last_log_time = self.get_clock().now().nanoseconds
                
    def _get_target_velocity(self) -> float:
        """Get target velocity based on trajectory or default."""
        if self.trajectory_points and self.current_trajectory_idx < len(self.trajectory_points):
            # Use velocity from trajectory point
            return self.trajectory_points[self.current_trajectory_idx].linear_vel
        else:
            # Use default velocity
            return self.max_linear_vel * 0.7  # 70% of max velocity
    
    def _publish_velocity_command(self, command: ControlCommand):
        """Publish velocity command."""
        twist = Twist()
        twist.linear.x = float(command.linear_vel)
        twist.angular.z = float(command.angular_vel)
        
        # Apply safety limits
        twist.linear.x = max(0.0, min(twist.linear.x, self.max_linear_vel))
        twist.angular.z = max(-self.max_angular_vel, min(twist.angular.z, self.max_angular_vel))
        
        self.cmd_vel_pub.publish(twist)
    
    def _publish_zero_velocity(self):
        """Publish zero velocity command."""
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)
    
    def _log_control_status(self, command: ControlCommand):
        """Log current control status."""
        cross_track_error = self.controller.get_cross_track_error(self.current_state)
        
        if hasattr(self.controller, 'get_current_target_index'):
            target_idx = self.controller.get_current_target_index()
        else:
            target_idx = getattr(self.controller, 'current_segment_idx', 0)
        
        self.get_logger().info(
            f"Control: v={command.linear_vel:.2f}m/s ω={command.angular_vel:.2f}rad/s | "
            f"Error: {cross_track_error:.3f}m | Target: {target_idx}"
        )
    
    def stop_robot(self):
        """Stop the robot immediately."""
        self.is_following_trajectory = False
        self._publish_zero_velocity()
        self.get_logger().info("Robot stopped")
    
    def reset_controller(self):
        """Reset controller state."""
        self.controller.reset()
        self.is_following_trajectory = False
        self.trajectory_complete = False
        self.current_trajectory_idx = 0
        self.get_logger().info("Controller reset")


def main(args=None):
    """Main function."""
    rclpy.init(args=args)
    
    try:
        node = RobotControllerNode()
        
        # Add signal handling for clean shutdown
        def signal_handler(signum, frame):
            node.get_logger().info("Shutting down robot controller...")
            node.stop_robot()
            rclpy.shutdown()
        
        import signal
        signal.signal(signal.SIGINT, signal_handler)
        signal.signal(signal.SIGTERM, signal_handler)
        
        rclpy.spin(node)
        
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error in robot controller node: {e}")
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()