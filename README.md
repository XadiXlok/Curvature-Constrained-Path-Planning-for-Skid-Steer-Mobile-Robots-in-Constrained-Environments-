# Curvature-Constrained Path Planning for Skid-Steer Mobile Robots

`path_planner_follower` is a ROS 2 Jazzy Python package containing the implementation accompanying the paper:

> **Curvature-Constrained Path Planning for Skid-Steer Mobile Robots in Constrained Environments**  
> Milán Majoros and Rudolf Krecht

The package generates a continuous reference path from unordered waypoint poses and provides four interchangeable path-following controllers for skid-steer mobile robots.

## Features

- Direction-aware ordering of unordered waypoints
- Automatic grouping of waypoints into continuous path sections
- Intermediate point generation inside straight sections
- Case-based cubic spline transitions between sections
- Approximately uniform spline sampling by arc length
- Single Goal Pursuit, PID, Stanley, and Follow-the-Carrot controllers
- Curvature-dependent linear velocity adaptation
- ROS 2 launch files for the planner and each controller
- Central parameter configuration in `config/controllers.yaml`
- RViz-compatible debug markers

## Package Structure

```text
path_planner_follower/
├── config/
│   └── controllers.yaml
├── launch/
│   ├── follow_the_carrot.launch.py
│   ├── pid.launch.py
│   ├── pure_pursuit.launch.py
│   ├── stanley.launch.py
│   └── waypoint_sorter.launch.py
├── path_planner_follower/
│   ├── __init__.py
│   ├── follow_the_carrot.py
│   ├── pid.py
│   ├── ppc_plan.py
│   ├── stanley.py
│   └── wayp_sorter.py
├── resource/
│   └── path_planner_follower
├── package.xml
├── setup.cfg
├── setup.py
└── README.md
```

## Installed Executables

| Executable | Description |
|---|---|
| `waypoint_sorter` | Orders the input waypoints, inserts auxiliary points, and generates spline transitions. |
| `pure_pursuit` | Single Goal Pursuit controller with adaptive lookahead. |
| `pid_controller` | PID-based heading controller. |
| `stanley_controller` | Stanley-style controller using pursuit, cross-track, and heading-error terms. |
| `follow_the_carrot` | Direct target-point tracking controller. |

Only one controller should publish to `cmd_vel` at a time.

## Method Overview

### Waypoint Ordering

The planner receives an unordered `geometry_msgs/msg/PoseArray` on the `waypoints` topic. The current robot pose is obtained from the TF transform between `map` and `base_link`.

The waypoint closest to the robot is selected as the first point. The remaining poses are grouped into locally continuous sections according to Euclidean distance and directional consistency.

### Point-Density Refinement

Intermediate poses are inserted between consecutive original waypoints. The same target spacing is used for straight path sections and spline-generated transition points, resulting in a more uniform reference trajectory.

### Spline-Based Transitions

For every transition between two ordered sections, the planner uses:

- `p0`: last point of the current section
- `p1`: first point of the next section
- `p2`: second point of the next section
- `help_ori`: previous point of the current section

The relative positions of `p2` and `help_ori` with respect to the `p0 -> p1` transition line define three cases:

1. `side_decision = 1`: both examined points are on the same side
2. `side_decision = 0`: at least one examined point lies on the transition line
3. `side_decision = -1`: the examined points are on opposite sides

The selected case determines the auxiliary control-point placement used for cubic spline generation.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3
- NumPy
- SciPy

The ROS package dependencies are declared in `package.xml` and can be installed with `rosdep`.

## Installation

Create a ROS 2 workspace and clone the repository into its `src` directory:

```bash
source /opt/ros/jazzy/setup.bash

mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

git clone https://github.com/XadiXlok/Curvature-Constrained-Path-Planning-for-Skid-Steer-Mobile-Robots-in-Constrained-Environments-.git
```

Install dependencies:

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

Build the package:

```bash
colcon build --packages-select path_planner_follower --symlink-install
source install/setup.bash
```

To source the workspace automatically in new terminals:

```bash
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## Launch Files

Each controller launch file starts the waypoint sorter and exactly one controller using the parameters from `config/controllers.yaml`.

### Single Goal Pursuit

```bash
ros2 launch path_planner_follower pure_pursuit.launch.py
```

### PID

```bash
ros2 launch path_planner_follower pid.launch.py
```

### Stanley

```bash
ros2 launch path_planner_follower stanley.launch.py
```

### Follow the Carrot

```bash
ros2 launch path_planner_follower follow_the_carrot.launch.py
```

### Waypoint Sorter Only

```bash
ros2 launch path_planner_follower waypoint_sorter.launch.py
```

## Running Individual Nodes

```bash
ros2 run path_planner_follower waypoint_sorter
ros2 run path_planner_follower pure_pursuit
ros2 run path_planner_follower pid_controller
ros2 run path_planner_follower stanley_controller
ros2 run path_planner_follower follow_the_carrot
```

When nodes are started individually, parameters can be loaded from the package configuration file:

```bash
ros2 run path_planner_follower pure_pursuit --ros-args \
  --params-file "$(ros2 pkg prefix path_planner_follower)/share/path_planner_follower/config/controllers.yaml"
```

The YAML file contains node-specific parameter sections, so the runtime node name must match the corresponding YAML key.

## Required Input Data

The package requires:

1. original waypoint poses on the `waypoints` topic;
2. the current robot pose through the `map -> base_link` TF transform.

All input coordinates must be expressed in the same global frame, normally `map`.

### Original Waypoints

Publish the unordered task waypoints using:

```text
Topic: waypoints
Type:  geometry_msgs/msg/PoseArray
Frame: map
```

Required fields:

| Field | Description |
|---|---|
| `header.frame_id` | Global coordinate frame, normally `map`. |
| `poses[].position.x` | Waypoint x-coordinate in metres. |
| `poses[].position.y` | Waypoint y-coordinate in metres. |
| `poses[].position.z` | Normally `0.0` for planar motion. |
| `poses[].orientation` | Quaternion orientation. Use `w: 1.0` when no waypoint orientation is required. |

Example:

```bash
ros2 topic pub --once /waypoints geometry_msgs/msg/PoseArray "
header:
  frame_id: map
poses:
- position: {x: 0.0, y: 0.0, z: 0.0}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
- position: {x: 1.0, y: 0.0, z: 0.0}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
- position: {x: 2.0, y: 0.0, z: 0.0}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
- position: {x: 4.0, y: 1.0, z: 0.0}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
"
```

The message may contain unordered poses. The `waypoint_sorter` node determines their traversal order.

Identical repeated waypoint messages are ignored. Publish a new message when the waypoint set changes.

### Robot Pose

The planner and controllers require:

```text
Parent frame: map
Child frame:  base_link
Transport:    /tf
```

For a stationary test:

```bash
ros2 run tf2_ros static_transform_publisher \
  0.0 0.0 0.0 0.0 0.0 0.0 map base_link
```

During normal operation, the simulator or localization system must publish a continuously updated dynamic transform.

### Manual Controller Input

Normally, the planner publishes the ordered path automatically:

```text
Topic: pursuitgoal
Type:  geometry_msgs/msg/PoseArray
```

For controller-only testing, a path can be published manually:

```bash
ros2 topic pub --once /pursuitgoal geometry_msgs/msg/PoseArray "
header:
  frame_id: map
poses:
- position: {x: 0.0, y: 0.0, z: 0.0}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
- position: {x: 0.5, y: 0.0, z: 0.0}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
- position: {x: 1.0, y: 0.2, z: 0.0}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
"
```

When publishing `pursuitgoal` manually, also publish the original task points on `waypoints`. The controllers use the original waypoint list to apply a tighter switching tolerance to task waypoints and a larger tolerance to generated auxiliary points.

## ROS 2 Interfaces

### Subscribed Topics

| Node | Topic | Message Type | Description |
|---|---|---|---|
| `waypoint_sorter` | `waypoints` | `geometry_msgs/msg/PoseArray` | Unordered original waypoint poses. |
| All controllers | `pursuitgoal` | `geometry_msgs/msg/PoseArray` | Ordered and smoothed reference trajectory. |
| All controllers | `waypoints` | `geometry_msgs/msg/PoseArray` | Original task waypoints used for tolerance selection. |

### Published Topics

| Node | Topic | Message Type | Description |
|---|---|---|---|
| `waypoint_sorter` | `pursuitgoal` | `geometry_msgs/msg/PoseArray` | Final ordered reference trajectory. |
| `waypoint_sorter` | `spline_points` | `geometry_msgs/msg/PoseArray` | Generated spline and section-interpolation poses. |
| `waypoint_sorter` | `spline_markers22` | `visualization_msgs/msg/Marker` | RViz marker for generated path points. |
| `waypoint_sorter` | `interp_marker` | `visualization_msgs/msg/Marker` | RViz marker for control and interpolation points. |
| Controllers | `cmd_vel` | `geometry_msgs/msg/Twist` | Linear and angular velocity commands. |
| Controllers | `control_reinit` | `std_msgs/msg/Bool` | Notification that a new path was loaded. |
| Controllers | `pursuit_debug_point` | `visualization_msgs/msg/Marker` | Current target waypoint marker. |

## Parameter Configuration

All launch files load:

```text
config/controllers.yaml
```

### Waypoint Sorter

| Parameter | Default | Description |
|---|---:|---|
| `spline_point_distance` | `0.05` | Target distance between generated poses in metres. |
| `min_spline_points` | `40` | Minimum number of samples for short spline transitions. |
| `spline_fine_samples` | `500` | Internal sampling resolution used for arc-length approximation. |

### Shared Controller Parameters

| Parameter | Default | Description |
|---|---:|---|
| `waypoint_topic` | `pursuitgoal` | Ordered path input topic. |
| `cmd_topic` | `cmd_vel` | Velocity command output topic. |
| `lookahead_tolerance` | `0.05` | Switching tolerance for original waypoints. |
| `lookahead_tolerance_help` | `0.20` | Switching tolerance for generated points. |
| `map_frame` | `map` | Global coordinate frame. |
| `base_frame` | `base_link` | Robot coordinate frame. |
| `max_speed` | `0.50` | Maximum linear velocity. |
| `min_speed` | `0.20` | Minimum linear velocity during turns. |
| `max_turn_speed` | `0.50` | Angular velocity used for linear-speed scaling. |
| `tc_topic` | `waypoints` | Original waypoint input topic. |

### Single Goal Pursuit

| Parameter | Default | Description |
|---|---:|---|
| `wheelbase` | `0.63` | Effective wheelbase used in the pursuit calculation. |
| `dist_lim` | `1.0` | Distance used for adaptive lookahead scaling. |

### Stanley

| Parameter | Default | Description |
|---|---:|---|
| `wheelbase` | `0.63` | Effective wheelbase. |
| `heading_err_gain` | `1.0` | Heading-error contribution. |
| `cross_track_err_gain` | `1.0` | Cross-track correction gain. |
| `pursuit_gain` | `0.5` | Pursuit steering contribution. |
| `tc_visit_tolerance` | `0.05` | Distance used to mark an original waypoint as visited. |

### PID

The PID gains are currently defined directly in `pid.py`:

```text
Kp = 2.0
Ki = 10000.0
Kd = 0.0
```

These values should be retuned for the target robot or simulation model.

## Checking the System

```bash
ros2 pkg executables path_planner_follower
ros2 topic list
ros2 topic echo /pursuitgoal
ros2 topic echo /cmd_vel
ros2 run tf2_ros tf2_echo map base_link
```

## Simulation Evaluation

The package was evaluated using three representative geometric configurations corresponding to the three `side_decision` cases.

The accompanying paper reports that:

- continuous reference paths were generated in all three cases;
- spline transitions reduced abrupt changes between waypoint sections;
- all four controllers followed the generated reference trajectories;
- the largest controller differences occurred in transition and final turning regions;
- curvature-dependent speed reduction supported stable motion during sharper turns.

## Limitations

- The current evaluation is limited to simulation.
- No obstacle-avoidance module is included.
- Controller gains require platform-specific tuning.
- The implementation assumes planar motion.
- The waypoint-ordering method is intended for structured or semi-structured waypoint arrangements.

## Safety Notice

The controllers publish motion commands directly to `cmd_vel`.

Before using the package on a physical robot:

- verify the TF tree;
- verify command directions and units;
- reduce the initial maximum speed;
- tune the controller parameters in simulation;
- ensure that only one controller publishes to `cmd_vel`;
- keep an emergency stop available.

## Paper

This repository accompanies:

```text
Milán Majoros and Rudolf Krecht,
"Curvature-Constrained Path Planning for Skid-Steer Mobile Robots
in Constrained Environments," 2026.
```

Prepared for the Sustainable Mobility and Transportation Symposium 2026.

## Citation

```bibtex
@inproceedings{majoros2026curvature,
  author = {Majoros, Milán and Krecht, Rudolf},
  title = {Curvature-Constrained Path Planning for Skid-Steer Mobile Robots in Constrained Environments},
  year = {2026},
  note = {Manuscript submitted for conference proceedings}
}
```

## Authors

- Milán Majoros
- Rudolf Krecht

Széchenyi István University, Győr, Hungary.

## License

The ROS 2 package is licensed under the Apache License 2.0.