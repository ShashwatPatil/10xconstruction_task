#!/usr/bin/env python3

import logging
import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

logger = logging.getLogger(__name__)


@dataclass
class RobotState:
    """Current state of the robot."""
    x: float
    y: float
    yaw: float
    linear_vel: float = 0.0
    angular_vel: float = 0.0


@dataclass
class ControlCommand:
    """Control command output."""
    linear_vel: float
    angular_vel: float


@dataclass
class PurePursuitParams:
    """Parameters for Pure Pursuit controller."""
    lookahead_distance: float = 0.5  # meters
    min_lookahead: float = 0.2  # minimum lookahead distance
    max_lookahead: float = 1.0  # maximum lookahead distance
    lookahead_ratio: float = 0.1  # lookahead = velocity * ratio
    wheel_base: float = 0.16  # wheelbase of robot in meters (TurtleBot3)
    max_angular_vel: float = 0.5  # rad/s
    position_tolerance: float = 0.1  # meters
    yaw_tolerance: float = 0.1  # radians


class PurePursuitController:
    """Pure Pursuit path following controller."""
    
    def __init__(self, params: Optional[PurePursuitParams] = None):
        """Initialize Pure Pursuit controller."""
        self.params = params or PurePursuitParams()
        self.path_points = []
        self.current_target_idx = 0
        
    def set_path(self, path_points: list):
        """
        Set the path to follow.
        
        Args:
            path_points: List of (x, y) tuples representing the path
        """
        self.path_points = [(float(x), float(y)) for x, y in path_points]
        self.current_target_idx = 0
        logger.info(f"Set path with {len(self.path_points)} points")
    
    def compute_control(self, robot_state: RobotState, target_velocity: float) -> ControlCommand:
        """
        Compute control commands using Pure Pursuit algorithm.
        
        Args:
            robot_state: Current robot state
            target_velocity: Desired forward velocity
            
        Returns:
            ControlCommand with linear and angular velocities
        """
        if not self.path_points:
            logger.warning("No path set for Pure Pursuit controller")
            return ControlCommand(0.0, 0.0)
        
        # Find lookahead point
        lookahead_point = self._find_lookahead_point(robot_state, target_velocity)
        
        if lookahead_point is None:
            logger.warning("No valid lookahead point found")
            return ControlCommand(0.0, 0.0)
        
        # Calculate control commands
        angular_vel = self._calculate_angular_velocity(robot_state, lookahead_point)
        linear_vel = min(target_velocity, self._calculate_safe_velocity(angular_vel))
        
        # Apply constraints
        angular_vel = np.clip(angular_vel, -self.params.max_angular_vel, self.params.max_angular_vel)
        
        return ControlCommand(linear_vel, angular_vel)
    
    def _find_lookahead_point(self, robot_state: RobotState, velocity: float) -> Optional[Tuple[float, float]]:
        """Find the lookahead point on the path."""
        # Calculate dynamic lookahead distance
        lookahead_dist = self._calculate_lookahead_distance(velocity)
        
        robot_pos = np.array([robot_state.x, robot_state.y])
        
        # Find closest point on path first
        closest_idx = self._find_closest_point_index(robot_pos)
        
        # Search forward from closest point for lookahead point
        for i in range(closest_idx, len(self.path_points)):
            point = np.array(self.path_points[i])
            distance = np.linalg.norm(point - robot_pos)
            
            if distance >= lookahead_dist:
                self.current_target_idx = i
                return tuple(point)
        
        # If no point found at lookahead distance, use the last point
        if len(self.path_points) > 0:
            self.current_target_idx = len(self.path_points) - 1
            return self.path_points[-1]
        
        return None
    
    def _calculate_lookahead_distance(self, velocity: float) -> float:
        """Calculate adaptive lookahead distance based on velocity."""
        adaptive_lookahead = velocity * self.params.lookahead_ratio
        
        lookahead = max(
            self.params.min_lookahead,
            min(adaptive_lookahead, self.params.max_lookahead)
        )
        
        # Use base lookahead distance if adaptive is too small
        return max(lookahead, self.params.lookahead_distance)
    
    def _find_closest_point_index(self, robot_pos: np.ndarray) -> int:
        """Find index of closest point on path to robot."""
        if not self.path_points:
            return 0
        
        distances = [np.linalg.norm(np.array(point) - robot_pos) for point in self.path_points]
        return int(np.argmin(distances))
    
    def _calculate_angular_velocity(self, robot_state: RobotState, lookahead_point: Tuple[float, float]) -> float:
        """Calculate angular velocity using Pure Pursuit geometry."""
        # Vector from robot to lookahead point
        dx = lookahead_point[0] - robot_state.x
        dy = lookahead_point[1] - robot_state.y
        
        # Distance to lookahead point
        lookahead_dist = math.sqrt(dx**2 + dy**2)
        
        if lookahead_dist < 1e-6:
            return 0.0
        
        # Angle from robot heading to lookahead point
        alpha = math.atan2(dy, dx) - robot_state.yaw
        
        # Normalize angle to [-pi, pi]
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        
        # Calculate curvature using Pure Pursuit geometry
        curvature = 2.0 * math.sin(alpha) / lookahead_dist

        angular_vel = curvature * robot_state.linear_vel if robot_state.linear_vel > 0.01 else 0.0
        
        return angular_vel
    
    def _calculate_safe_velocity(self, angular_vel: float) -> float:
        """Calculate safe linear velocity based on angular velocity."""
        # Reduce linear velocity when turning sharply
        if abs(angular_vel) > 0.5:
            velocity_reduction = abs(angular_vel) / self.params.max_angular_vel
            return 0.3 * (1.0 - velocity_reduction * 0.5)
        return 1.0  # Max velocity when not turning
    
    def is_path_complete(self, robot_state: RobotState) -> bool:
        """Check if the robot has reached the end of the path."""
        if not self.path_points:
            return True
        
        # Must have a current target index set
        if not hasattr(self, 'current_target_idx') or self.current_target_idx is None:
            return False
        
        # Must have progressed through at least 80% of the path points
        min_progress_threshold = len(self.path_points) * 0.8
        if self.current_target_idx < min_progress_threshold:
            return False
        
        final_point = self.path_points[-1]
        distance_to_goal = math.sqrt(
            (robot_state.x - final_point[0])**2 + 
            (robot_state.y - final_point[1])**2
        )
        
        # Only consider complete if near final point AND have made significant progress
        is_near_goal = distance_to_goal < self.params.position_tolerance
        has_progressed = self.current_target_idx >= min_progress_threshold
        
        return is_near_goal and has_progressed
    
    def get_cross_track_error(self, robot_state: RobotState) -> float:
        """Calculate cross-track error (distance from robot to path)."""
        if len(self.path_points) < 2:
            return 0.0
        
        robot_pos = np.array([robot_state.x, robot_state.y])
        
        # Find closest segment on path
        min_distance = float('inf')
        
        for i in range(len(self.path_points) - 1):
            p1 = np.array(self.path_points[i])
            p2 = np.array(self.path_points[i + 1])
            
            # Calculate distance from point to line segment
            distance = self._point_to_line_distance(robot_pos, p1, p2)
            min_distance = min(min_distance, distance)
        
        return min_distance
    
    def _point_to_line_distance(self, point: np.ndarray, line_start: np.ndarray, line_end: np.ndarray) -> float:
        """Calculate distance from point to line segment."""
        line_vec = line_end - line_start
        point_vec = point - line_start
        
        line_length = np.linalg.norm(line_vec)
        if line_length < 1e-6:
            return np.linalg.norm(point_vec)
        
        line_unitvec = line_vec / line_length
        projection_length = np.dot(point_vec, line_unitvec)
        
        # Clamp projection to line segment
        projection_length = max(0, min(projection_length, line_length))
        
        projection = line_start + projection_length * line_unitvec
        return np.linalg.norm(point - projection)
    
    def get_current_target_index(self) -> int:
        """Get current target point index."""
        return self.current_target_idx
    
    def reset(self):
        """Reset controller state."""
        self.current_target_idx = 0


# Example usage and testing
if __name__ == "__main__":
    # Test Pure Pursuit controller
    params = PurePursuitParams(lookahead_distance=0.5)
    controller = PurePursuitController(params)
    
    # Example path
    path = [(0, 0), (1, 0), (2, 1), (3, 2), (4, 2)]
    controller.set_path(path)
    
    # Example robot state
    robot_state = RobotState(x=0.5, y=0.1, yaw=0.1, linear_vel=0.3)
    
    # Compute control
    command = controller.compute_control(robot_state, target_velocity=0.5)
    
    # print(f"Control command: v={command.linear_vel:.3f} m/s, ω={command.angular_vel:.3f} rad/s")
    # print(f"Cross-track error: {controller.get_cross_track_error(robot_state):.3f} m")
    # print(f"Path complete: {controller.is_path_complete(robot_state)}")
    # print(f"Current target index: {controller.get_current_target_index()}")