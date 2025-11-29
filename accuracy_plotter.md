# TurtleBot3 Trajectory Accuracy Plotter

This package provides tools to analyze and visualize the accuracy of trajectory tracking for the TurtleBot3 robot. It includes both ROS2-integrated and standalone plotting capabilities.

## Features

- **Real-time trajectory comparison**: Visualize waypoints, generated path, and actual robot trajectory
- **Cross-track error analysis**: Track and analyze tracking errors over time
- **Velocity profile plotting**: Monitor actual vs expected velocity profiles
- **Comprehensive metrics**: Calculate RMS error, mean error, path completion ratio, and more
- **Automatic plot saving**: Save plots and metrics for later analysis
- **Standalone mode**: Run analysis on saved data without ROS2

## Installation

1. Make sure you have built the workspace:
```bash
cd /home/shashwatgpatil/10xconstruction_task
colcon build --symlink-install
source install/setup.bash
```

2. Install required Python dependencies:
```bash
pip3 install matplotlib numpy
```

## Usage

This method runs the plotter as a ROS2 node that subscribes to live data topics.

1. **Start the simulation and trajectory planning**:
```bash
# Terminal 1: Launch TurtleBot3 simulation
ros2 launch tb3_simulation tb3_trajectory_control.launch.py

# Terminal 2: Start trajectory planner
ros2 run trajectory_planner trajectory_planner_node

# Terminal 3: Start waypoint publisher (use your desired waypoint file)
ros2 run tb3_simulation waypoint_publisher_node --ros-args -p waypoint_file:=curved_path.yaml
```

2. **Launch the accuracy plotter**:
```bash
# Terminal 4: Start accuracy plotter
ros2 launch trajectory_planner accuracy_plotter.launch.py
```

Or run directly:
```bash
ros2 run trajectory_planner accuracy_plotter
```

3. **Start robot controller**:
```bash
# Terminal 5: Start robot controller to begin trajectory following
ros2 run robot_controller robot_controller_node
```

The plotter will:
- Display live plots updating every 0.5 seconds (configurable)
- Save plots and metrics to `/tmp/trajectory_plots/` when tracking stops
- Show real-time accuracy metrics in the terminal

## Configuration Parameters

### ROS2 Parameters (accuracy_plotter_node)

- `max_trajectory_points` (int, default: 1000): Maximum number of trajectory points to store
- `plot_update_rate` (double, default: 2.0): Rate of plot updates in Hz
- `auto_save_plots` (bool, default: true): Whether to automatically save plots
- `save_directory` (string, default: "/tmp/trajectory_plots"): Directory for saving plots
- `odom_topic` (string, default: "/odom"): Odometry topic name
- `path_topic` (string, default: "/smoothed_path"): Generated path topic name
- `waypoints_topic` (string, default: "/waypoints"): Waypoints topic name

### Example Launch with Custom Parameters

```bash
ros2 launch trajectory_planner accuracy_plotter.launch.py \
  plot_update_rate:=1.0 \
  save_directory:=/home/user/my_plots \
  max_trajectory_points:=2000
```

## Output Files

When `auto_save_plots` is enabled, the following files are generated:

1. **`trajectory_analysis_YYYYMMDD_HHMMSS.png`**: Comprehensive 4-panel analysis plot
2. **`trajectory_metrics_YYYYMMDD_HHMMSS.txt`**: Detailed accuracy metrics

### Metrics Explained

- **Mean Cross-track Error**: Average perpendicular distance from the planned path
- **Max Cross-track Error**: Maximum deviation from the planned path
- **RMS Cross-track Error**: Root mean square error (emphasizes larger errors)
- **Path Completion Ratio**: Percentage of the planned path completed
- **Total Distance Traveled**: Actual distance covered by the robot
- **Average Speed**: Mean linear velocity during trajectory execution

## Plot Panels

The analysis generates 4 informative plots:

1. **Trajectory Comparison** (Top Left):
   - Red squares: Original waypoints
   - Blue line: Generated/smoothed path
   - Green line: Actual robot trajectory
   - Markers: Start (green circle) and end (red X) points

2. **Cross-track Error Over Time** (Top Right):
   - Purple line: Error magnitude over time
   - Statistics box: Mean, max, and RMS errors

3. **Velocity Profile** (Bottom Left):
   - Blue line: Linear velocity
   - Orange line: Angular velocity

4. **Error Distribution** (Bottom Right):
   - Histogram of error magnitudes
   - Statistics box: Mean, standard deviation, max error, sample count

## Troubleshooting

### Common Issues

1. **"Could not import tb3_interfaces" error**:
   ```bash
   cd /home/shashwatgpatil/10xconstruction_task
   colcon build --packages-select tb3_interfaces
   source install/setup.bash
   ```

2. **No data being plotted**:
   - Ensure all required nodes are running
   - Check topic names match your setup
   - Verify robot is actually moving (odometry changing)

3. **Matplotlib display issues**:
   ```bash
   export DISPLAY=:0  # For WSL/remote systems
   pip3 install --upgrade matplotlib
   ```

4. **Permission errors when saving plots**:
   ```bash
   mkdir -p /tmp/trajectory_plots
   chmod 755 /tmp/trajectory_plots
   ```

### Topic Verification

Check if topics are publishing data:
```bash
# Check if waypoints are being published
ros2 topic echo /waypoints --once

# Check if path is being generated
ros2 topic echo /smoothed_path --once

# Check if robot is moving
ros2 topic echo /odom --once
```

## Integration with Existing Workflow

The accuracy plotter integrates seamlessly with the existing TurtleBot3 trajectory control system:

1. **Waypoint Publisher** → publishes waypoints to `/waypoints`
2. **Trajectory Planner** → generates smooth path, publishes to `/smoothed_path`
3. **Robot Controller** → follows path, publishes odometry to `/odom`
4. **Accuracy Plotter** → analyzes all data streams and generates plots

## Example Complete Workflow

```bash
# 1. Build and source workspace
cd /home/shashwatgpatil/10xconstruction_task
colcon build --symlink-install
source install/setup.bash

# 2. Start simulation (Terminal 1)
ros2 launch tb3_simulation tb3_trajectory_control.launch.py

# 3. Start trajectory planner (Terminal 2)
ros2 run trajectory_planner trajectory_planner_node

# 4. Start accuracy plotter (Terminal 3)
ros2 run trajectory_planner accuracy_plotter

# 5. Publish waypoints (Terminal 4)
ros2 run tb3_simulation waypoint_publisher_node --ros-args -p waypoint_file:=curved_path.yaml

# 6. Start robot controller to begin tracking (Terminal 5)
ros2 run robot_controller robot_controller_node

# 7. Watch real-time plots and wait for completion
# Plots and metrics will be automatically saved to /tmp/trajectory_plots/
```

## Advanced Usage

### Recording Data for Later Analysis

You can record ROS2 bag files for later analysis:

```bash
# Record relevant topics
ros2 bag record /odom /smoothed_path /waypoints -o trajectory_data

# Play back for analysis
ros2 bag play trajectory_data
ros2 run trajectory_planner accuracy_plotter
```

### Comparing Multiple Runs

Save plots with descriptive names:

```bash
ros2 run trajectory_planner accuracy_plotter --ros-args \
  -p save_directory:=/home/user/comparison_study \
  -p auto_save_plots:=true
```

Then rename files based on test conditions (e.g., `curved_path_aggressive.png`, `curved_path_smooth.png`).