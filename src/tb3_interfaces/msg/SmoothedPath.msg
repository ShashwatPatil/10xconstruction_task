# Smoothed path message
# Contains the smoothed continuous path generated from discrete waypoints

std_msgs/Header header
geometry_msgs/Point[] path_points    # Smoothed path points
float64[] curvature                  # Curvature at each point
float64 total_length                 # Total path length in meters