# Time-parameterized trajectory message
# Contains the complete trajectory with velocity profiles

std_msgs/Header header
tb3_interfaces/TrajectoryPoint[] trajectory_points
float64 total_duration    # Total trajectory duration in seconds