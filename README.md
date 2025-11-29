# Path Smoothing and Trajectory Control in 2D Space

A comprehensive ROS2-based implementation for path smoothing and trajectory tracking control for differential drive robots, featuring multiple algorithms, real-time parameter tuning capabilities, and trajectory accuracy analysis.

## Submission Video

**[Watch Trajectory Control Submission Video](https://drive.google.com/file/d/1_NgsyaO4VQ4PKFHQEmPZaASDrxVm-knK/view?usp=sharing)**

## Features

### Path Smoothing Algorithms
- **B-spline Interpolation**: Smooth curves with adjustable control points and degrees
- **Bezier Curve Fitting**: Polynomial curve fitting for natural path generation  
- **Cubic Spline Interpolation**: Continuous second-derivative smoothing

### Trajectory Generation
- **Trapezoidal Velocity Profile**: Smooth acceleration/deceleration phases
- **Constant Velocity Profile**: Uniform motion along path
- **Smooth Velocity Profile**: Sinusoidal acceleration curves

### Tracking Controllers
- **Pure Pursuit Controller**: Geometric path following with adaptive lookahead
- **Stanley Controller**: Heading error-based lateral control

### Accuracy Analysis and Visualization
- **Real-time Trajectory Plotting**: Compare waypoints, generated paths, and actual robot trajectory
- **Cross-track Error Analysis**: Monitor tracking accuracy over time with statistical metrics
- **Velocity Profile Monitoring**: Analyze actual vs planned velocity profiles
- **Comprehensive Metrics**: RMS error, mean error, path completion ratio, and more
- **Automatic Plot Saving**: Generate publication-ready analysis plots and metrics

### Visualization and Monitoring
- Real-time RViz visualization of original waypoints, smoothed paths, and trajectories
- Comprehensive spline visualization with distinct color coding
- Performance metrics and control status logging

## Architecture

### Package Structure
```
src/
├── tb3_interfaces/          # Custom ROS2 message definitions
│   └── msg/
│       ├── Waypoint.msg
│       ├── WaypointList.msg  
│       ├── SmoothedPath.msg
│       ├── TrajectoryPoint.msg
│       └── Trajectory.msg
├── trajectory_planner/      # Path smoothing and trajectory generation
│   ├── trajectory_planner/
│   │   ├── path_smoother.py
│   │   ├── trajectory_generator.py
│   │   ├── trajectory_planner_node.py
│   │   └── accuracy_plotter.py
│   ├── config/
│   │   └── trajectory_params.yaml
│   └── launch/
│       └── accuracy_plotter.launch.py
├── robot_controller/        # Trajectory tracking controllers
│   ├── robot_controller/
│   │   ├── pure_pursuit.py
│   │   ├── stanley_controller.py
│   │   └── robot_controller_node.py
│   └── config/
│       └── controller_params.yaml
├── tb3_simulation/         # Simulation environment and testing
│   ├── launch/
│   │   └── tb3_trajectory_control.launch.py
│   ├── config/
│   │   ├── tb3_trajectory_control.rviz
│   │   └── test_configs/
│   └── tb3_simulation/
│       └── waypoint_publisher_node.py
└── tb3_testing/           # Unit tests and validation
    └── test/
```

## System Workflow

1. **Waypoint Publishing**: The `waypoint_publisher_node` publishes a complete list of waypoints once, including the robot's current position as the starting point.

2. **Path Smoothing**: The `trajectory_planner_node` receives the waypoint list and generates a single comprehensive spline through all points using the selected smoothing algorithm.

3. **Trajectory Generation**: The smoothed path is time-parameterized with the chosen velocity profile, creating a complete trajectory with position, velocity, and timing information.

4. **Control Execution**: The `robot_controller_node` follows the trajectory using the selected tracking controller, ensuring smooth and accurate path following.

5. **Visualization**: All components are visualized in RViz with distinct representations for original waypoints (green), smoothed intermediate points (cyan), and the spline curve (blue).

## Setup and Installation

### Prerequisites
- ROS2 Foxy (Can be used in humble as well, may need to solve some minor issues)
- Python 3.8+
- TurtleBot3 packages
- Required Python dependencies: scipy, numpy, matplotlib

### Installation
```bash
# Clone the repository
git clone <repository-url>
cd 10xconstruction_task

# Install dependencies
sudo apt update
sudo apt install ros-foxy-turtlebot3* ros-foxy-gazebo-ros-pkgs

# Install Python dependencies
pip3 install scipy numpy matplotlib

# Build the workspace
colcon build

# Source the workspace
source install/setup.bash
```

### Environment Setup
```bash
# Set TurtleBot3 model
export TURTLEBOT3_MODEL=burger

# Add to ~/.bashrc for persistence, else need to source in every terminal
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
```

## Usage

### Basic Operation
```bash
# Terminal 1: Launch Gazebo simulation
ros2 launch turtlebot3_gazebo empty_world.launch.py

# Terminal 2: Launch the trajectory control system --  default used bsplines and pure-persuit
ros2 launch tb3_simulation tb3_trajectory_control.launch.py

# Terminal 3: Start waypoint publisher (triggers execution)
ros2 run tb3_simulation waypoint_publisher_node

# Custom waypoint file Run waypoint publisher with custom file
ros2 run tb3_simulation waypoint_publisher_node --ros-args \
  -p waypoint_file:=src/tb3_simulation/config/waypoints/my_custom_path.yaml
```

### Algorithm Testing and Configuration

#### Change Path Smoothing Algorithm
```bash
# Test different smoothing algorithms
ros2 run trajectory_planner trajectory_planner_node --ros-args -p smoothing_algorithm:=bspline
ros2 run trajectory_planner trajectory_planner_node --ros-args -p smoothing_algorithm:=bezier
ros2 run trajectory_planner trajectory_planner_node --ros-args -p smoothing_algorithm:=cubic_spline
```

#### Change Velocity Profile
```bash
# Test different velocity profiles
ros2 run trajectory_planner trajectory_planner_node --ros-args -p velocity_profile:=trapezoidal
ros2 run trajectory_planner trajectory_planner_node --ros-args -p velocity_profile:=constant
ros2 run trajectory_planner trajectory_planner_node --ros-args -p velocity_profile:=smooth
```

#### Change Tracking Controller
```bash
# Test different controllers
ros2 run robot_controller robot_controller_node --ros-args -p controller_type:=pure_pursuit
ros2 run robot_controller robot_controller_node --ros-args -p controller_type:=stanley
```

#### Combined Configuration Testing
```bash
# Test complete system configurations
ros2 launch tb3_simulation tb3_trajectory_control.launch.py \
  smoothing_algorithm:=bezier \
  velocity_profile:=trapezoidal \
  controller_type:=stanley
```

### Parameter Tuning

#### Real-time Parameter Adjustment
```bash
# Adjust smoothing parameters
ros2 param set /trajectory_planner_node smoothing_factor 0.8
ros2 param set /trajectory_planner_node spline_degree 5

# Adjust controller parameters  
ros2 param set /robot_controller_node lookahead_distance 1.2
ros2 param set /robot_controller_node max_linear_velocity 0.8
```

#### Configuration Files
Use predefined configuration files for systematic testing:
```bash
# Aggressive configuration (faster, less smooth)
ros2 launch tb3_simulation tb3_trajectory_control.launch.py \
  params_file:=src/tb3_simulation/config/test_configs/aggressive_config.yaml

# Smooth configuration (slower, more precise)
ros2 launch tb3_simulation tb3_trajectory_control.launch.py \
  params_file:=src/tb3_simulation/config/test_configs/smooth_config.yaml
```

## Design Decisions and Architecture

### Modular Architecture
The system employs a modular, service-oriented architecture with clear separation of concerns:

- **Message Interface Layer**: Custom ROS2 messages ensure type safety and extensibility
- **Algorithm Layer**: Interchangeable implementations for smoothing and control algorithms
- **Coordination Layer**: ROS2 nodes handle communication and orchestration
- **Visualization Layer**: Comprehensive monitoring and debugging capabilities

### Algorithm Selection Rationale

#### Path Smoothing
- **B-spline**: Chosen as default for excellent balance of smoothness and computational efficiency
- **Bezier**: Provides intuitive control point manipulation for custom path shaping
- **Cubic Spline**: Offers mathematical guarantees for smoothness continuity
- **Moving Average**: Simple baseline for comparison and real-time applications

#### Trajectory Generation
- **Trapezoidal Profile**: Industry standard for smooth acceleration/deceleration
- **Smooth Profile**: Advanced technique for jerk-limited motion
- **Constant Profile**: Baseline for performance comparison

#### Control Methods
- **Pure Pursuit**: Robust geometric approach, excellent for smooth paths
- **Stanley**: Superior handling of heading errors, better for sharp corners


> Note: Due to time constraints I was not able to deploy the obstacle avoidance (bonus part) but would most likely use some simple controller over the base pure-persuit that will do obstacle avoidance, other way to implement this is to make a full stack planner like DWB or TEB but they are already well implemented in nav-stack. 

### Performance Optimizations
- Efficient scipy-based mathematical computations
- Adaptive sampling based on curvature for optimal point distribution
- Real-time parameter updates without system restart
- Minimal computational overhead through vectorized operations

## Real Robot Extension

### Hardware Requirements
- TurtleBot3 (Burger/Waffle) or compatible differential drive platform
- Onboard computer (Raspberry Pi 4+ or equivalent)
- 2D LiDAR (for localization and potential obstacle detection)
- IMU for enhanced state estimation

### Deployment Considerations

#### Localization and Mapping
```bash
# SLAM for map building
ros2 launch turtlebot3_cartographer cartographer.launch.py

# Localization in known map  
ros2 launch turtlebot3_navigation2 navigation2.launch.py map:=<map_file>
```

#### State Estimation
- Integration with robot_localization package for sensor fusion
- EKF implementation combining wheel odometry, IMU, and visual odometry
- Dead reckoning fallback for GPS-denied environments

#### Safety Systems
- Emergency stop integration via hardware kill switches
- Software safety limits for velocity and acceleration
- Watchdog timers for communication failure detection
- Graceful degradation modes for sensor failures

#### Performance Tuning
- Hardware-specific controller parameter optimization
- Real-time performance monitoring and adaptive parameter adjustment
- Battery voltage compensation for consistent performance
- Temperature-aware parameter scaling

## Obstacle Avoidance Extension

### Dynamic Window Approach (DWA) Integration
```python
# Velocity space sampling with obstacle constraints
def sample_velocities_with_obstacles(current_state, obstacles, trajectory_point):
    # Sample velocity space
    # Check collision for each velocity command
    # Score based on trajectory following + obstacle clearance
    # Return optimal velocity command
```

### Local Replanning Architecture
```python
# Hybrid global/local planning approach
class ObstacleAwareController:
    def __init__(self):
        self.global_trajectory = None
        self.local_planner = DWAPlanner()
        self.obstacle_detector = LidarObstacleDetector()
    
    def compute_control(self, state, obstacles):
        if obstacles_detected:
            return self.local_planner.plan(state, obstacles, self.global_trajectory)
        else:
            return self.trajectory_controller.compute_control(state)
```

### Implementation Strategy
1. **Perception Layer**: LiDAR-based obstacle detection with clustering and tracking
2. **Planning Layer**: Fast local replanning around obstacles while maintaining global trajectory intent
3. **Control Layer**: Smooth transitions between trajectory following and obstacle avoidance modes
4. **Recovery Layer**: Backup behaviors for complex scenarios (reversing, re-routing)

### Safety Guarantees
- Forward simulation for collision checking
- Conservative safety margins with robot footprint expansion
- Predictive obstacle motion modeling for dynamic environments
- Fail-safe stop behavior when no safe paths exist

## Trajectory Accuracy Analysis System

### Comprehensive Performance Metrics
The accuracy plotter provides detailed analysis of trajectory tracking performance:

- **Cross-track Error Analysis**: Real-time monitoring of perpendicular distance from planned path
- **RMS Error Calculation**: Root mean square error for emphasizing larger deviations
- **Path Completion Metrics**: Percentage of planned trajectory successfully completed
- **Velocity Profile Analysis**: Comparison between planned and actual velocity profiles
- **Statistical Distribution**: Histogram analysis of error patterns

### Usage Modes

#### Standalone Analysis (Quick Testing)
```bash
# Generate sample data and create analysis plots
python3 simple_accuracy_plotter.py
```

#### Real-time ROS2 Integration
```bash
# Launch trajectory control system
ros2 launch tb3_simulation accuracy_test.launch.py

# Or manually start components:
ros2 run trajectory_planner trajectory_planner_node
ros2 run trajectory_planner accuracy_plotter
ros2 run robot_controller robot_controller_node
ros2 run tb3_simulation waypoint_publisher_node --ros-args -p waypoint_file:=curved_path.yaml
```

#### Output Analysis
- **Real-time Plotting**: 4-panel analysis with trajectory comparison, error over time, velocity profiles, and error distribution
- **Automatic Saving**: Publication-ready plots saved to `/tmp/trajectory_plots/`
- **Metrics Export**: Detailed performance metrics saved as text files
- **Configurable Parameters**: Update rate, storage limits, and save directories

### Integration Benefits
- **Controller Comparison**: Easily compare Pure Pursuit vs Stanley controller performance
- **Parameter Optimization**: Quantitative feedback for tuning controller parameters
- **Path Analysis**: Identify challenging path segments that require special attention
- **System Validation**: Verify overall trajectory tracking system performance

For detailed usage instructions, see `ACCURACY_PLOTTER_README.md`.
