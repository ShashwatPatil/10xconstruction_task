#!/usr/bin/env python3
"""
Path Smoothing Module
Implements advanced path smoothing algorithms using scipy and numpy.

This module provides various path smoothing techniques including:
- B-spline interpolation
- Bezier curve fitting  
- Cubic spline interpolation
- Moving average smoothing
"""

import logging
from typing import List, Optional, Tuple

import matplotlib.pyplot as plt
import numpy as np
from scipy import interpolate

logger = logging.getLogger(__name__)


class PathSmoother:
    """Advanced path smoothing class using scientific computing libraries."""
    
    def __init__(self, smoothing_method: str = 'bspline'):
        """
        Initialize path smoother.
        
        Args:
            smoothing_method: Method to use ('bspline', 'bezier', 'cubic_spline', 'moving_average')
        """
        self.smoothing_method = smoothing_method
        self.valid_methods = ['bspline', 'bezier', 'cubic_spline', 'moving_average']
        
        if smoothing_method not in self.valid_methods:
            raise ValueError(f"Invalid smoothing method. Choose from: {self.valid_methods}")
    
    def smooth_path(self, waypoints: List[Tuple[float, float]], 
                   num_points: int = 100,
                   smoothing_factor: float = 0.0,
                   degree: int = 3) -> Tuple[np.ndarray, np.ndarray]:
        """
        Smooth a path given discrete waypoints.
        
        Args:
            waypoints: List of (x, y) coordinates
            num_points: Number of points in smoothed path
            smoothing_factor: Smoothing parameter (method dependent)
            degree: Polynomial degree for spline methods
            
        Returns:
            Tuple of (x_smooth, y_smooth) arrays
        """
        if len(waypoints) < 2:
            raise ValueError("Need at least 2 waypoints for smoothing")
        
        waypoints = np.array(waypoints)
        x_orig, y_orig = waypoints[:, 0], waypoints[:, 1]
        
        if self.smoothing_method == 'bspline':
            return self._bspline_smoothing(x_orig, y_orig, num_points, smoothing_factor, degree)
        elif self.smoothing_method == 'bezier':
            return self._bezier_smoothing(x_orig, y_orig, num_points)
        elif self.smoothing_method == 'cubic_spline':
            return self._cubic_spline_smoothing(x_orig, y_orig, num_points)
        elif self.smoothing_method == 'moving_average':
            return self._moving_average_smoothing(x_orig, y_orig, num_points, smoothing_factor)
    
    def _bspline_smoothing(self, x: np.ndarray, y: np.ndarray, 
                          num_points: int, smoothing_factor: float, degree: int) -> Tuple[np.ndarray, np.ndarray]:
        """B-spline smoothing using scipy."""
        # Create B-spline representation
        try:
            tck_x, _ = interpolate.splprep([x, y], s=smoothing_factor, k=min(degree, len(x)-1))
            t_smooth = np.linspace(0, 1, num_points)
            x_smooth, y_smooth = interpolate.splev(t_smooth, tck_x)
            
            return np.array(x_smooth), np.array(y_smooth)
        except Exception as e:
            logger.warning(f"B-spline smoothing failed: {e}. Falling back to linear interpolation.")
            return self._linear_interpolation(x, y, num_points)
    
    def _bezier_smoothing(self, x: np.ndarray, y: np.ndarray, num_points: int) -> Tuple[np.ndarray, np.ndarray]:
        """Bezier curve smoothing."""
        if len(x) < 4:
            # Use linear interpolation for insufficient points
            return self._linear_interpolation(x, y, num_points)
        
        # Generate control points using cubic Bezier
        n = len(x)
        control_points = []
        
        for i in range(0, n-1, 3):
            end_idx = min(i+4, n)
            if end_idx - i >= 2:
                segment_x = x[i:end_idx]
                segment_y = y[i:end_idx]
                control_points.extend(list(zip(segment_x, segment_y)))
        
        if len(control_points) < 2:
            return self._linear_interpolation(x, y, num_points)
        
        # Generate smooth curve
        t = np.linspace(0, 1, num_points)
        x_smooth, y_smooth = self._evaluate_bezier_curve(control_points, t)
        
        return x_smooth, y_smooth
    
    def _cubic_spline_smoothing(self, x: np.ndarray, y: np.ndarray, num_points: int) -> Tuple[np.ndarray, np.ndarray]:
        """Cubic spline interpolation."""
        # Parametric representation
        t = np.cumsum(np.sqrt(np.diff(x)**2 + np.diff(y)**2))
        t = np.insert(t, 0, 0)
        
        # Normalize parameter
        t = t / t[-1]
        
        # Create cubic splines
        try:
            cs_x = interpolate.CubicSpline(t, x, bc_type='natural')
            cs_y = interpolate.CubicSpline(t, y, bc_type='natural')
            
            t_smooth = np.linspace(0, 1, num_points)
            x_smooth = cs_x(t_smooth)
            y_smooth = cs_y(t_smooth)
            
            return x_smooth, y_smooth
        except Exception as e:
            logger.warning(f"Cubic spline smoothing failed: {e}. Falling back to linear interpolation.")
            return self._linear_interpolation(x, y, num_points)
    
    def _moving_average_smoothing(self, x: np.ndarray, y: np.ndarray, 
                                 num_points: int, window_size: float) -> Tuple[np.ndarray, np.ndarray]:
        """Moving average smoothing."""
        if window_size <= 0:
            window_size = max(1, len(x) // 10)  # Default window size
        
        window_size = int(window_size)
        if window_size >= len(x):
            window_size = len(x) - 1
        
        # Apply moving average
        x_smooth = self._moving_average(x, window_size)
        y_smooth = self._moving_average(y, window_size)
        
        # Interpolate to desired number of points
        if len(x_smooth) != num_points:
            t_orig = np.linspace(0, 1, len(x_smooth))
            t_new = np.linspace(0, 1, num_points)
            x_smooth = np.interp(t_new, t_orig, x_smooth)
            y_smooth = np.interp(t_new, t_orig, y_smooth)
        
        return x_smooth, y_smooth
    
    def _moving_average(self, data: np.ndarray, window_size: int) -> np.ndarray:
        """Apply moving average filter."""
        return np.convolve(data, np.ones(window_size)/window_size, mode='same')
    
    def _linear_interpolation(self, x: np.ndarray, y: np.ndarray, num_points: int) -> Tuple[np.ndarray, np.ndarray]:
        """Fallback linear interpolation."""
        t_orig = np.linspace(0, 1, len(x))
        t_new = np.linspace(0, 1, num_points)
        x_smooth = np.interp(t_new, t_orig, x)
        y_smooth = np.interp(t_new, t_orig, y)
        return x_smooth, y_smooth
    
    def _evaluate_bezier_curve(self, control_points: List[Tuple[float, float]], 
                              t: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Evaluate Bezier curve at parameter values t."""
        n = len(control_points) - 1
        x_curve = np.zeros_like(t)
        y_curve = np.zeros_like(t)
        
        for i, (px, py) in enumerate(control_points):
            # Bernstein polynomial
            bernstein = self._bernstein_poly(i, n, t)
            x_curve += px * bernstein
            y_curve += py * bernstein
        
        return x_curve, y_curve
    
    def _bernstein_poly(self, i: int, n: int, t: np.ndarray) -> np.ndarray:
        """Bernstein polynomial basis function."""
        from math import comb
        return comb(n, i) * (t**i) * ((1-t)**(n-i))
    
    def calculate_curvature(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Calculate curvature along the path."""
        # First and second derivatives
        dx_dt = np.gradient(x)
        dy_dt = np.gradient(y)
        d2x_dt2 = np.gradient(dx_dt)
        d2y_dt2 = np.gradient(dy_dt)
        
        # Curvature formula: |x'y'' - y'x''| / (x'^2 + y'^2)^(3/2)
        numerator = np.abs(dx_dt * d2y_dt2 - dy_dt * d2x_dt2)
        denominator = np.power(dx_dt**2 + dy_dt**2, 1.5)
        
        # Handle division by zero
        denominator[denominator < 1e-10] = 1e-10
        curvature = numerator / denominator
        
        return curvature
    
    def calculate_path_length(self, x: np.ndarray, y: np.ndarray) -> float:
        """Calculate total path length."""
        distances = np.sqrt(np.diff(x)**2 + np.diff(y)**2)
        return np.sum(distances)
    
    def visualize_smoothing(self, original_waypoints: List[Tuple[float, float]], 
                           smoothed_path: Tuple[np.ndarray, np.ndarray],
                           save_path: Optional[str] = None) -> None:
        """Visualize original waypoints and smoothed path."""
        waypoints = np.array(original_waypoints)
        x_smooth, y_smooth = smoothed_path
        
        plt.figure(figsize=(10, 8))
        plt.plot(waypoints[:, 0], waypoints[:, 1], 'ro-', label='Original Waypoints', markersize=8, linewidth=2)
        plt.plot(x_smooth, y_smooth, 'b-', label=f'Smoothed Path ({self.smoothing_method})', linewidth=2)
        
        # Add arrows to show direction
        for i in range(len(waypoints)-1):
            dx = waypoints[i+1, 0] - waypoints[i, 0]
            dy = waypoints[i+1, 1] - waypoints[i, 1]
            plt.arrow(waypoints[i, 0], waypoints[i, 1], dx*0.3, dy*0.3, 
                     head_width=0.1, head_length=0.1, fc='red', ec='red', alpha=0.7)
        
        plt.xlabel('X (m)')
        plt.ylabel('Y (m)')
        plt.title('Path Smoothing Visualization')
        plt.legend()
        plt.grid(True, alpha=0.3)
        plt.axis('equal')
        
        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
        plt.show()


# Example usage and testing
if __name__ == "__main__":
    # Test the path smoother
    smoother = PathSmoother('bspline')
    
    # Example waypoints
    waypoints = [(0, 0), (2, 1), (4, 3), (6, 2), (8, 4), (10, 3)]

    x_smooth, y_smooth = smoother.smooth_path(waypoints, num_points=50)
    curvature = smoother.calculate_curvature(x_smooth, y_smooth)
    path_length = smoother.calculate_path_length(x_smooth, y_smooth)