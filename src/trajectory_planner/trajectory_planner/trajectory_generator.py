#!/usr/bin/env python3

import logging
from dataclasses import dataclass
from enum import Enum
from typing import Any, Dict, List, Optional

import numpy as np

logger = logging.getLogger(__name__)


class VelocityProfile(Enum):
    """Velocity profile types for trajectory generation."""
    CONSTANT = "constant"
    TRAPEZOIDAL = "trapezoidal"
    SMOOTH = "smooth"
    CUSTOM = "custom"


@dataclass
class TrajectoryPoint:
    """Single trajectory point with full state information."""
    x: float
    y: float
    yaw: float
    linear_vel: float
    angular_vel: float
    time: float  # Changed from timestamp to time to match message
    curvature: float = 0.0
    acceleration: float = 0.0
    velocity: float = 0.0  # Added velocity field to match message


@dataclass
class VelocityConstraints:
    """Velocity and acceleration constraints for trajectory generation."""
    max_linear_vel: float = 0.5  # m/s
    max_angular_vel: float = 0.5  # rad/s
    max_linear_accel: float = 0.5  # m/s^2
    max_angular_accel: float = 1.0  # rad/s^2
    min_linear_vel: float = 0.05  # m/s (minimum to avoid stopping)


class TrajectoryGenerator:
    """Advanced trajectory generator using scientific computing libraries."""
    
    def __init__(self, velocity_profile: VelocityProfile = VelocityProfile.TRAPEZOIDAL):
        """
        Initialize trajectory generator.
        
        Args:
            velocity_profile: Type of velocity profile to use
        """
        self.velocity_profile = velocity_profile
        self.constraints = VelocityConstraints()
    
    def generate_trajectory(self, 
                          x_path: np.ndarray, 
                          y_path: np.ndarray,
                          curvature: Optional[np.ndarray] = None,
                          total_time: Optional[float] = None,
                          dt: float = 0.1) -> List[TrajectoryPoint]:
        """
        Generate time-parameterized trajectory from smoothed path.
        
        Args:
            x_path: X coordinates of smoothed path
            y_path: Y coordinates of smoothed path
            curvature: Curvature at each path point (optional)
            total_time: Total trajectory time (if None, calculated from constraints)
            dt: Time step for trajectory discretization
            
        Returns:
            List of trajectory points with timestamps
        """
        if len(x_path) != len(y_path):
            raise ValueError("X and Y path arrays must have same length")
        
        if len(x_path) < 2:
            raise ValueError("Need at least 2 points for trajectory generation")
        
        # Calculate path properties
        path_length = self._calculate_path_length(x_path, y_path)
        if curvature is None:
            curvature = self._calculate_curvature(x_path, y_path)
        
        # Calculate orientations
        yaw_angles = self._calculate_orientations(x_path, y_path)
        
        # Generate velocity profile
        distances = self._calculate_distances(x_path, y_path)
        
        if total_time is None:
            total_time = self._estimate_trajectory_time(path_length, curvature)
        
        # Generate time-parameterized trajectory
        trajectory_points = self._create_trajectory_points(
            x_path, y_path, yaw_angles, curvature, distances, total_time, dt
        )
        
        return trajectory_points
    
    def _calculate_path_length(self, x: np.ndarray, y: np.ndarray) -> float:
        """Calculate total path length."""
        distances = np.sqrt(np.diff(x)**2 + np.diff(y)**2)
        return float(np.sum(distances))
    
    def _calculate_curvature(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Calculate curvature along the path."""
        # First and second derivatives using central differences
        dx = np.gradient(x)
        dy = np.gradient(y)
        d2x = np.gradient(dx)
        d2y = np.gradient(dy)
        
        # Curvature formula: |x'y'' - y'x''| / (x'^2 + y'^2)^(3/2)
        numerator = np.abs(dx * d2y - dy * d2x)
        denominator = np.power(dx**2 + dy**2, 1.5)
        
        # Handle division by zero
        denominator[denominator < 1e-10] = 1e-10
        curvature = numerator / denominator
        
        return curvature
    
    def _calculate_orientations(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Calculate orientation angles (yaw) along the path."""
        dx = np.gradient(x)
        dy = np.gradient(y)
        yaw = np.arctan2(dy, dx)
        return yaw
    
    def _calculate_distances(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Calculate cumulative distances along path."""
        distances = np.sqrt(np.diff(x)**2 + np.diff(y)**2)
        cumulative_distances = np.insert(np.cumsum(distances), 0, 0)
        return cumulative_distances
    
    def _estimate_trajectory_time(self, path_length: float, curvature: np.ndarray) -> float:
        """Estimate total trajectory time based on path properties."""
        # Base time from path length and max velocity
        base_time = path_length / self.constraints.max_linear_vel
        
        # Add time penalty for high curvature sections
        max_curvature = np.max(curvature)
        curvature_penalty = max_curvature * 2.0  # Empirical factor
        
        total_time = base_time * (1 + curvature_penalty)
        return max(total_time, path_length / self.constraints.max_linear_vel)
    
    def _create_trajectory_points(self, 
                                x: np.ndarray, 
                                y: np.ndarray, 
                                yaw: np.ndarray,
                                curvature: np.ndarray, 
                                distances: np.ndarray,
                                total_time: float, 
                                dt: float) -> List[TrajectoryPoint]:
        """Create trajectory points with velocity profiles."""
        # Create time array
        time_steps = np.arange(0, total_time + dt, dt)
        
        # Generate velocity profile
        velocities = self._generate_velocity_profile(distances, time_steps, curvature)
        
        # Interpolate path points to match time steps
        trajectory_points = []
        
        for i, t in enumerate(time_steps):
            # Interpolate position based on time
            progress = t / total_time
            if progress > 1.0:
                progress = 1.0
            
            # Find corresponding path index
            path_idx = progress * (len(x) - 1)
            idx_low = int(np.floor(path_idx))
            idx_high = min(int(np.ceil(path_idx)), len(x) - 1)
            
            if idx_low == idx_high:
                # Exact index match
                pos_x = x[idx_low]
                pos_y = y[idx_low]
                pos_yaw = yaw[idx_low]
                pos_curvature = curvature[idx_low]
            else:
                # Interpolate between indices
                alpha = path_idx - idx_low
                pos_x = (1 - alpha) * x[idx_low] + alpha * x[idx_high]
                pos_y = (1 - alpha) * y[idx_low] + alpha * y[idx_high]
                pos_yaw = self._interpolate_angle(yaw[idx_low], yaw[idx_high], alpha)
                pos_curvature = (1 - alpha) * curvature[idx_low] + alpha * curvature[idx_high]
            
            # Get velocities
            linear_vel = velocities[i]
            angular_vel = linear_vel * pos_curvature
            
            # Enforce angular velocity constraints
            angular_vel = np.clip(angular_vel, 
                                -self.constraints.max_angular_vel, 
                                self.constraints.max_angular_vel)
            
            # Calculate acceleration
            acceleration = 0.0
            if i > 0:
                acceleration = (linear_vel - velocities[i-1]) / dt
            
            # Create trajectory point
            point = TrajectoryPoint(
                x=float(pos_x),
                y=float(pos_y),
                yaw=float(pos_yaw),
                linear_vel=float(linear_vel),
                angular_vel=float(angular_vel),
                time=float(t),
                curvature=float(pos_curvature),
                acceleration=float(acceleration),
                velocity=float(linear_vel)
            )
            
            trajectory_points.append(point)
        
        return trajectory_points
    
    def _generate_velocity_profile(self, 
                                 distances: np.ndarray, 
                                 time_steps: np.ndarray,
                                 curvature: np.ndarray) -> np.ndarray:
        """Generate velocity profile based on selected method."""
        if self.velocity_profile == VelocityProfile.CONSTANT:
            return self._constant_velocity_profile(time_steps)
        elif self.velocity_profile == VelocityProfile.TRAPEZOIDAL:
            return self._trapezoidal_velocity_profile(time_steps, curvature)
        elif self.velocity_profile == VelocityProfile.SMOOTH:
            return self._smooth_velocity_profile(time_steps, curvature)
        else:
            return self._constant_velocity_profile(time_steps)
    
    def _constant_velocity_profile(self, time_steps: np.ndarray) -> np.ndarray:
        """Generate constant velocity profile."""
        return np.full_like(time_steps, self.constraints.max_linear_vel * 0.7)
    
    def _trapezoidal_velocity_profile(self, time_steps: np.ndarray, curvature: np.ndarray) -> np.ndarray:
        """Generate trapezoidal velocity profile."""
        velocities = np.zeros_like(time_steps)
        total_time = time_steps[-1]
        
        # Acceleration, cruise, and deceleration phases
        accel_time = total_time * 0.2
        decel_start = total_time * 0.8
        
        max_vel = self.constraints.max_linear_vel
        
        for i, t in enumerate(time_steps):
            if t <= accel_time:
                # Acceleration phase
                vel = self.constraints.min_linear_vel + (max_vel - self.constraints.min_linear_vel) * (t / accel_time)
            elif t >= decel_start:
                # Deceleration phase
                progress = (t - decel_start) / (total_time - decel_start)
                vel = max_vel * (1 - progress) + self.constraints.min_linear_vel * progress
            else:
                # Cruise phase - adjust for curvature
                if i < len(curvature):
                    curvature_factor = max(0.3, 1.0 - curvature[i] * 2.0)
                else:
                    curvature_factor = 1.0
                vel = max_vel * curvature_factor
            
            velocities[i] = np.clip(vel, self.constraints.min_linear_vel, max_vel)
        
        return velocities
    
    def _smooth_velocity_profile(self, time_steps: np.ndarray, curvature: np.ndarray) -> np.ndarray:
        """Generate smooth velocity profile using cosine transition."""
        velocities = np.zeros_like(time_steps)
        total_time = time_steps[-1]
        max_vel = self.constraints.max_linear_vel
        
        for i, t in enumerate(time_steps):
            # Smooth acceleration/deceleration using cosine
            progress = t / total_time
            base_vel = max_vel * (1 - 0.5 * (np.cos(np.pi * progress) + 1) * 0.3)
            
            # Adjust for curvature
            if i < len(curvature):
                curvature_factor = max(0.3, 1.0 - curvature[i] * 1.5)
            else:
                curvature_factor = 1.0
            
            vel = base_vel * curvature_factor
            velocities[i] = np.clip(vel, self.constraints.min_linear_vel, max_vel)
        
        return velocities
    
    def _interpolate_angle(self, angle1: float, angle2: float, alpha: float) -> float:
        """Interpolate between two angles handling wraparound."""
        # Normalize angles to [-pi, pi]
        angle1 = np.arctan2(np.sin(angle1), np.cos(angle1))
        angle2 = np.arctan2(np.sin(angle2), np.cos(angle2))
        
        # Find shortest path
        diff = angle2 - angle1
        if diff > np.pi:
            diff -= 2 * np.pi
        elif diff < -np.pi:
            diff += 2 * np.pi
        
        result = angle1 + alpha * diff
        return np.arctan2(np.sin(result), np.cos(result))
    
    def set_velocity_constraints(self, constraints: VelocityConstraints) -> None:
        """Update velocity constraints."""
        self.constraints = constraints
    

# Example usage
if __name__ == "__main__":
    # Test trajectory generator
    generator = TrajectoryGenerator(VelocityProfile.TRAPEZOIDAL)
    
    # Example smoothed path
    x_path = np.linspace(0, 10, 50)
    y_path = np.sin(x_path * 0.5) * 2

    trajectory = generator.generate_trajectory(x_path, y_path, total_time=20.0, dt=0.1)