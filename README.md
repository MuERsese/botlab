# MBot Autonomy Stack

A ROS 2 Jazzy autonomy stack for the MBot Classic, connecting wheel control and odometry with mapping, localization, planning, exploration and task execution.

## Competition footage

| Competition course | Competition maze |
| :---: | :---: |
| <img src="competition-course.gif" alt="MBot on the competition course" width="320" height="180"> | <img src="competition-maze.gif" alt="MBot in the competition maze" width="320" height="180"> |

## Speed and accuracy runs

| Speed run | Accuracy run |
| :---: | :---: |
| <img src="speed-run.gif" alt="MBot navigating an obstacle course during a speed run" width="320" height="180"> | <img src="accuracy-run.gif" alt="MBot navigating an obstacle course during an accuracy run" width="320" height="180"> |

**Platform:** Raspberry Pi 5, Pico with micro-ROS firmware, RPLidar A1 and camera.

**Capabilities:** rotate-translate-rotate and pure pursuit control; gyro-assisted odometry; occupancy-grid mapping and Monte Carlo localization; path planning and frontier exploration; autonomous missions.

Developed for the ROB 550 Botlab competition.

## Repository layout

| Folder | Contents |
|---|---|
| `mbot_firmware_ros/` | Pico firmware: wheel PID (FF+PID), wheel odometry, **gyrodometry** (`/gyrodom`) |
| `mbot_ros_labs/mbot_slam/` | Occupancy grid mapping, Monte Carlo localization, SLAM |
| `mbot_ros_labs/mbot_nav/` | Motion controllers, path planning, frontier exploration |
| `mbot_ros_labs/mbot_competition/` | Competition missions: Event 1 runs, Event 2 patrol, Event 3 warehouse |
| `mbot_ros2_ws/` | Bringup, robot description, lidar/camera drivers, AprilTag pipeline |
| `mbot_servo_lib/` | Dynamixel servo library used by the forklift |

## Motion control and odometry

- **RTR controller** (`mbot_nav/src/controllers/rtr_controller.cpp`). A state machine that rotates to the target, translates, then rotates to the final heading. It uses PID on distance, heading and along-track progress, and limits speed and acceleration. Intermediate waypoints skip the final rotation, so the robot moves through a path smoothly.
- **Pure pursuit** (`pure_pursuit_controller.cpp`). Finds the lookahead point by intersecting the lookahead circle with the path segments, steers by curvature `2y/L²`, and slows down for tight turns and near the goal. Select it with `controller:=pure_pursuit`.
- **Gyrodometry** (`mbot_firmware_ros/src/mbot_odometry.c`). Uses wheel odometry for heading unless the gyro and the wheels disagree by more than a threshold; then it uses the gyro. The gyro bias is estimated online whenever the robot is stationary. Gyrodometry is published on `/gyrodom`. `ODOM_USE_GYRODOMETRY` selects which source drives `/odom`.
- **Wheel speed control**: feed-forward plus PID (`include/config/mbot_classic_pid.yaml`).
- **Path publisher** (`mbot_nav/src/path_publisher.cpp`). Sends the square and the Checkpoint 1 maze path (`path:=checkpoint1`, or `checkpoint1_round_trip`).
- **Data logging**: `python-tests/log_motion_data.py` and `plot_motion_data.py` log and plot commanded and measured velocity and the odometry paths.

```bash
ros2 launch mbot_bringup mbot_bringup.launch.py
ros2 run mbot_nav controller_node --ros-args -p controller:=rtr
ros2 run mbot_nav path_publisher --ros-args -p path:=checkpoint1
```

## Mapping and localization

- **Mapping** (`mbot_slam/src/common/mapping.cpp`). Log-odds occupancy grid with clamped hit/miss updates and Bresenham ray tracing in all octants.
- **Scan deskewing** (`moving_laser_scan.cpp`). Interpolates the ray origin and heading between the poses at the start and end of the scan.
- **Action model** (`action_model.cpp`). Rotate–translate–rotate odometry model with noise proportional to the motion. It handles pure rotation and driving backwards.
- **Sensor model** (`sensor_model.cpp`). Scores each ray by its endpoint, with partial credit for a hit in the cell just before or after the endpoint.
- **Particle filter** (`particle_filter.cpp`). Low-variance resampling and a weighted/circular mean pose estimate, plus:
  - **Global localization**: uniform particles over free space, with sharpened weights until the cloud converges.
  - **Augmented MCL**: random-particle injection driven by `w_slow`/`w_fast`.
- **SLAM** (`slam_node.cpp`). Localizes against the current map, then updates the map from the best pose.

```bash
ros2 run mbot_slam slam_node                                   # SLAM
ros2 launch mbot_nav navigation.launch.py map_name:=maze1      # localization + navigation on a saved map
ros2 topic pub --once /global_localization std_msgs/msg/Empty  # relocalize from an unknown pose
```

## Planning and exploration

- **Obstacle distance grid** (`obstacle_distance_grid.cpp`). Brushfire pass that propagates the nearest obstacle to every cell.
- **A\*** (`planners/astar_planner.cpp`):
  - 8-connected search with no corner cutting.
  - Hard robot-radius limit plus a soft quadratic cost for getting close to obstacles.
  - Snaps the goal to the nearest free cell and can escape a start cell that is inside an obstacle.
  - Line-of-sight path shortening.
- **Theta\*** (`theta_star_planner.cpp`). Any-angle planning that checks line of sight to the grandparent node. Select it with `planner:=theta_star`.
- **Navigation node**. Replans only when the current path becomes blocked or the robot drifts off it. Publishes `/nav_status` (ACTIVE / SUCCEEDED / FAILED / CANCELED) and accepts `/nav_cancel`.
- **Frontier exploration** (`frontier_explorer.cpp`, `exploration_node.cpp`):
  - A wavefront BFS from the robot over free space finds reachable frontier cells.
  - Frontier cells are grouped into clusters, and clusters are scored by travel distance and size.
  - Unreachable goals are blacklisted.
  - When exploration ends, the robot returns to its starting pose, and `/exploration_complete` is published.

```bash
ros2 launch mbot_nav exploration.launch.py planner:=astar controller:=rtr
```

Offline checks on the provided maze maps (desktop CPU):

| Test | Result |
|---|---|
| A* (maze1) | 2.21 m path, 4 ms |
| Theta* (maze1) | 2.18 m path, 17 ms |
| Clearance on both paths | ≥ 0.15 m |
| MCL tracking | 2 cm error, where raw odometry drifted 26 cm |
| Global localization | converged within 2 cm |

## Vision and AprilTags

Camera calibration is done with the course calibration tool. `mbot_vision/config/tags_custom48h12.yaml` configures the AprilTag pipeline (`apriltag.launch.py`) and names the tag frames `tag_<id>`.

## Autonomous missions (`mbot_ros_labs/mbot_competition`)

### Accuracy and speed runs

SLAM plus the controller, following the Checkpoint 1 path from Start to End and back to Start.

```bash
ros2 launch mbot_competition event1.launch.py run:=accuracy    # 0.25 m/s
ros2 launch mbot_competition event1.launch.py run:=speed       # 0.8 m/s, 3 rad/s
```

### Factory patrol

- **Level 1**: explore and return to the start. `tag_mapper` records each AprilTag's position and face direction in the map frame (`tags/tags.yaml`), and the map is saved when exploration completes.
- **Level 2**: start from the known pose and visit the tags in ascending ID order. At each tag the robot stops about 0.30 m in front of it, checks that the tag is in view and closer than 50 cm, spins 360°, and finally returns to the start.
- **Level 3**: start from an unknown pose. The robot turns until it sees a known tag and computes its own pose from the tag observation. It seeds the particle filter with that pose and does one turn so the filter converges on the walls. If that fails, it falls back to global localization. Then it patrols as in Level 2.

```bash
ros2 launch mbot_competition event2_level1.launch.py map_name:=event2
ros2 launch mbot_competition event2_patrol.launch.py map_name:=event2 level:=2
ros2 launch mbot_competition event2_patrol.launch.py map_name:=event2 level:=3
```

### Warehouse manipulation

- `forklift_node` wraps the Dynamixel fork servo. Its named positions are `down`, `carry`, `stack` and `release`; calibrate them in `config/competition.yaml`.
- `warehouse_node` handles each crate pair (1-2, 3-4, 5-6, 7-8):
  - It drives to the green crate's odd tag (the face with the fork slots), visually servos on the live tag pose to insert the fork, lifts the crate and backs out.
  - It then drives to the red crate with the same ID pair (the one inside the red start zone) and approaches it. It visually servos if the tag is still visible above the carried crate; otherwise it uses the localized pose. It lowers the crate onto the red crate and backs out.

```bash
ros2 launch mbot_competition event3_warehouse.launch.py map_name:=event3
ros2 launch mbot_competition event3_warehouse.launch.py map_name:=event3 fork_dry_run:=true   # no servo
```

## Build

```bash
cd ~/mbot_ros_labs && colcon build && source install/setup.bash
```
