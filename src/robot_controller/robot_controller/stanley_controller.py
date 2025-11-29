#!/usr/bin/env python3
"""
Stanley Controller
Implements the Stanley controller for path following.

The Stanley controller is a nonlinear feedback control law that uses
cross-track error and heading error to generate steering commands.
"""

import logging
import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from robot_controller.pure_pursuit import ControlCommand, RobotState

logger = logging.getLogger(__name__)


@dataclass
class StanleyParams:
    """Parameters for Stanley controller."""
    k_e: float = 0.5  # Cross-track error gain
    k_v: float = 10.0  # Velocity-dependent gain
    k_soft: float = 1.0  # Softening constant
    max_angular_vel: float = 1.0  # rad/s
    position_tolerance: float = 0.1  # meters
    yaw_tolerance: float = 0.1  # radians
    wheel_base: float = 0.16  # meters (TurtleBot3)


class StanleyController:
    """Stanley path following controller."""
    
    def __init__(self, params: Optional[StanleyParams] = None):
        """Initialize Stanley controller."""
        self.params = params or StanleyParams()
        self.path_points = []
        self.current_segment_idx = 0
        
    def set_path(self, path_points: list):
        """
        Set the path to follow.
        
        Args:
            path_points: List of (x, y) tuples representing the path
        """
        self.path_points = [(float(x), float(y)) for x, y in path_points]
        self.current_segment_idx = 0
        logger.info(f"Set path with {len(self.path_points)} points")
    
    def compute_control(self, robot_state: RobotState, target_velocity: float) -> ControlCommand:
        """
        Compute control commands using Stanley controller.
        
        Args:
            robot_state: Current robot state
            target_velocity: Desired forward velocity
            
        Returns:
            ControlCommand with linear and angular velocities
        """
        if len(self.path_points) < 2:
            logger.warning("Insufficient path points for Stanley controller")
            return ControlCommand(0.0, 0.0)
        
        # Find closest path segment
        closest_point, closest_segment_idx, path_yaw = self._find_closest_path_segment(robot_state)
        self.current_segment_idx = closest_segment_idx
        
        # Calculate cross-track error
        cross_track_error = self._calculate_cross_track_error(robot_state, closest_point, path_yaw)
        
        # Calculate heading error
        heading_error = self._normalize_angle(path_yaw - robot_state.yaw)
        
        # Stanley control law
        angular_vel = self._stanley_control_law(
            cross_track_error, heading_error, target_velocity
        )
        
        # Calculate safe velocity
        linear_vel = min(target_velocity, self._calculate_safe_velocity(angular_vel))
        
        # Apply constraints
        angular_vel = np.clip(angular_vel, -self.params.max_angular_vel, self.params.max_angular_vel)
        
        return ControlCommand(linear_vel, angular_vel)
    
    def _find_closest_path_segment(self, robot_state: RobotState) -> Tuple[Tuple[float, float], int, float]:
        """Find the closest point on the path and corresponding segment."""
        robot_pos = np.array([robot_state.x, robot_state.y])
        
        min_distance = float('inf')
        closest_point = self.path_points[0]
        closest_segment_idx = 0
        path_yaw = 0.0
        
        # Check each path segment
        for i in range(len(self.path_points) - 1):
            p1 = np.array(self.path_points[i])
            p2 = np.array(self.path_points[i + 1])
            
            # Find closest point on this segment
            segment_closest_point = self._closest_point_on_segment(robot_pos, p1, p2)
            distance = np.linalg.norm(robot_pos - segment_closest_point)
            
            if distance < min_distance:
                min_distance = distance
                closest_point = tuple(segment_closest_point)
                closest_segment_idx = i
                
                # Calculate path yaw for this segment
                segment_vec = p2 - p1
                path_yaw = math.atan2(segment_vec[1], segment_vec[0])
        
        return closest_point, closest_segment_idx, path_yaw
    
    def _closest_point_on_segment(self, point: np.ndarray, seg_start: np.ndarray, seg_end: np.ndarray) -> np.ndarray:
        """Find closest point on line segment to given point."""
        segment_vec = seg_end - seg_start
        point_vec = point - seg_start
        
        segment_length_sq = np.dot(segment_vec, segment_vec)
        
        if segment_length_sq < 1e-10:  # Degenerate segment
            return seg_start
        
        # Project point onto line
        projection_param = np.dot(point_vec, segment_vec) / segment_length_sq
        
        # Clamp to segment
        projection_param = max(0.0, min(1.0, projection_param))
        
        return seg_start + projection_param * segment_vec
    
    def _calculate_cross_track_error(self, robot_state: RobotState, 
                                   closest_point: Tuple[float, float], 
                                   path_yaw: float) -> float:
        """Calculate signed cross-track error."""
        # Vector from closest point on path to robot
        dx = robot_state.x - closest_point[0]
        dy = robot_state.y - closest_point[1]
        
        # Cross-track error is the component perpendicular to path
        # Positive error means robot is to the left of the path
        cross_track_error = -dx * math.sin(path_yaw) + dy * math.cos(path_yaw)
        
        return cross_track_error
    
    def _stanley_control_law(self, cross_track_error: float, 
                           heading_error: float, 
                           velocity: float) -> float:
        """Stanley control law for steering angle calculation."""
        # Stanley formula: δ = ψ + arctan(k_e * e / (k_v + v))
        # Where:
        #   δ = steering angle (angular velocity for differential drive)
        #   ψ = heading error
        #   e = cross-track error
        #   v = velocity
        
        # Cross-track error correction term
        velocity_term = self.params.k_v + velocity
        if abs(velocity_term) < 0.01:
            velocity_term = 0.01  # Prevent division by zero
        
        cross_track_term = math.atan(
            self.params.k_e * cross_track_error / velocity_term
        )
        
        # Total steering angle (for car-like vehicle)
        steering_angle = heading_error + cross_track_term
        
        # Convert to angular velocity for differential drive robot
        # For small angles: angular_velocity ≈ velocity * tan(steering_angle) / wheelbase
        if abs(steering_angle) < math.pi/4:  # Small angle approximation
            angular_vel = velocity * math.tan(steering_angle) / self.params.wheel_base
        else:
            # For large angles, use direct mapping
            angular_vel = steering_angle * 2.0  # Empirical scaling factor
        
        return angular_vel
    
    def _calculate_safe_velocity(self, angular_vel: float) -> float:
        """Calculate safe linear velocity based on angular velocity."""
        # Reduce velocity for sharp turns
        angular_vel_norm = abs(angular_vel) / self.params.max_angular_vel
        
        if angular_vel_norm > 0.5:
            velocity_reduction = angular_vel_norm * 0.7
            return 0.5 * (1.0 - velocity_reduction)
        
        return 1.0  # Full speed for gentle turns
    
    def _normalize_angle(self, angle: float) -> float:
        """Normalize angle to [-pi, pi]."""
        return math.atan2(math.sin(angle), math.cos(angle))
    
    def is_path_complete(self, robot_state: RobotState) -> bool:
        """Check if robot has reached the end of the path."""
        if not self.path_points:
            return True
        
        final_point = self.path_points[-1]
        distance_to_goal = math.sqrt(
            (robot_state.x - final_point[0])**2 + 
            (robot_state.y - final_point[1])**2
        )
        
        return distance_to_goal < self.params.position_tolerance
    
    def get_cross_track_error(self, robot_state: RobotState) -> float:
        """Get current cross-track error."""
        if len(self.path_points) < 2:
            return 0.0
        
        closest_point, _, path_yaw = self._find_closest_path_segment(robot_state)
        return self._calculate_cross_track_error(robot_state, closest_point, path_yaw)
    
    def get_heading_error(self, robot_state: RobotState) -> float:
        """Get current heading error."""
        if len(self.path_points) < 2:
            return 0.0
        
        _, _, path_yaw = self._find_closest_path_segment(robot_state)
        return self._normalize_angle(path_yaw - robot_state.yaw)
    
    def get_current_segment_index(self) -> int:
        """Get current path segment index."""
        return self.current_segment_idx
    
    def reset(self):
        """Reset controller state."""
        self.current_segment_idx = 0


# Example usage and testing
if __name__ == "__main__":
    # Test Stanley controller
    params = StanleyParams(k_e=0.5, k_v=10.0)
    controller = StanleyController(params)
    
    # Example path
    path = [(0, 0), (1, 0), (2, 1), (3, 2), (4, 2)]
    controller.set_path(path)
    
    # Example robot state with some cross-track error
    robot_state = RobotState(x=0.5, y=0.2, yaw=0.1, linear_vel=0.3)
    
    # Compute control
    command = controller.compute_control(robot_state, target_velocity=0.5)
    
    print(f"Control command: v={command.linear_vel:.3f} m/s, ω={command.angular_vel:.3f} rad/s")
    print(f"Cross-track error: {controller.get_cross_track_error(robot_state):.3f} m")
    print(f"Heading error: {controller.get_heading_error(robot_state):.3f} rad")
    print(f"Path complete: {controller.is_path_complete(robot_state)}")
    print(f"Current segment: {controller.get_current_segment_index()}")