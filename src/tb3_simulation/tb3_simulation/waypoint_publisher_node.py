#!/usr/bin/env python3
"""
Waypoint Publisher Node
Publishes predefined waypoints for testing trajectory control.
"""

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

from tb3_interfaces.msg import Waypoint, WaypointList


class WaypointPublisher(Node):
    """Node for publishing test waypoints."""
    
    def __init__(self):
        super().__init__('waypoint_publisher_node')
        
        # Parameters
        self.declare_parameter('waypoint_file', '')
        self.declare_parameter('publish_rate', 1.0)
        self.declare_parameter('frame_id', 'map')
        
        self.waypoint_file = self.get_parameter('waypoint_file').get_parameter_value().string_value
        self.publish_rate = self.get_parameter('publish_rate').get_parameter_value().double_value
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        
        # Publishers
        self.goal_pub = self.create_publisher(PoseStamped, 'goal_pose', 10)  # Individual goals (fallback)
        
        # Main publisher: Complete waypoint list for single spline generation
        if WaypointList is not None:
            self.waypoints_pub = self.create_publisher(WaypointList, 'waypoints', 10)
        else:
            self.waypoints_pub = None
            self.get_logger().warn("WaypointList interface not available, using individual goals")
        
        # Subscriber for robot position
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom', 
            self.odom_callback,
            10
        )
        
        # Load waypoints
        self.waypoints = self.load_waypoints()
        
        # State tracking
        self.robot_position = None
        self.waypoints_published = False
        
        # Timer for initial waypoint publishing (stops after successful publish)
        self.timer = self.create_timer(0.5, self.check_and_publish_once)
        
        self.get_logger().info(f"Waypoint Publisher started with {len(self.waypoints)} waypoints")
        self.get_logger().info("Waiting for robot position before publishing waypoints...")
    
    def load_waypoints(self):
        """Load waypoints from file."""
        waypoints = []
        
        if self.waypoint_file:
            with open(self.waypoint_file, 'r') as file:
                data = yaml.safe_load(file)
                waypoints = data.get('waypoints', [])
        

        if not waypoints:
            waypoints = [
            {'x': 1.0, 'y': 0.0},
            {'x': 2.0, 'y': 1.0},
            {'x': 3.0, 'y': 0.5},
            {'x': 4.0, 'y': 2.0},
            {'x': 3.5, 'y': 3.0}
            ]
        
        return waypoints
    
    def publish_complete_waypoint_list(self):
        """Publish ALL waypoints at once for single spline generation."""
        if self.waypoints_pub is None:
            self.get_logger().warn("WaypointList publisher not available")
            return
            
        # Create complete waypoint list starting with robot position
        waypoint_list = []
        
        # Add robot current position as first waypoint (if available)
        if self.robot_position is not None:
            start_waypoint = Waypoint()
            start_waypoint.x = float(self.robot_position[0])
            start_waypoint.y = float(self.robot_position[1])
            waypoint_list.append(start_waypoint)
            # self.get_logger().info(f"Added robot start position: ({start_waypoint.x:.3f}, {start_waypoint.y:.3f})")
        
        # Add all planned waypoints
        for wp in self.waypoints:
            waypoint = Waypoint()
            waypoint.x = float(wp['x'])
            waypoint.y = float(wp['y'])
            waypoint_list.append(waypoint)
        
        # Create and publish WaypointList message
        waypoint_msg = WaypointList()
        waypoint_msg.waypoints = waypoint_list
        
        self.waypoints_pub.publish(waypoint_msg)
        
        # self.get_logger().info(f"📍 Published COMPLETE waypoint list with {len(waypoint_list)} points")
        # self.get_logger().info("   This will generate ONE spline through ALL points!")
        # waypoint_coords = [(w.x, w.y) for w in waypoint_list]
        # self.get_logger().info(f"   Waypoints: {waypoint_coords}")
    
    def odom_callback(self, msg):
        """Update robot position from odometry."""
        was_none = self.robot_position is None
        self.robot_position = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y
        )
        
        # Log when robot position is first received, but don't publish here
        # Publishing is handled by check_and_publish_once() timer method
        if was_none:
            self.get_logger().info(f"🤖 Got robot position: {self.robot_position}")
            self.get_logger().info("Timer will publish waypoints once")
    
    def check_and_publish_once(self):
        """Publish complete waypoint list once when robot position is available, then stop."""
        if not self.waypoints_published and self.robot_position is not None:
            self.publish_complete_waypoint_list()
            self.waypoints_published = True
            self.timer.cancel()  # Stop the timer after successful publish
            self.get_logger().info("🎯 Waypoint publishing complete - timer stopped")


def main(args=None):
    """Main function."""
    rclpy.init(args=args)
    
    try:
        node = WaypointPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error in waypoint publisher: {e}")
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()