# Single trajectory point with time parameterization
# Used for time-stamped trajectory generation

float64 x              # X coordinate in meters
float64 y              # Y coordinate in meters
float64 yaw            # Orientation in radians
float64 linear_vel     # Linear velocity in m/s
float64 angular_vel    # Angular velocity in rad/s
float64 time           # Time offset from trajectory start in seconds
float64 curvature      # Path curvature at this point
float64 acceleration   # Linear acceleration in m/s²
float64 velocity       # Velocity magnitude for convenience