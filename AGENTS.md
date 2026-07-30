# AGENTS.md

This file provides guidance to Codex (Codex.ai/code) when working with code in this repository.

## Project Overview

Autonomous navigation system for an RM3 / AgileX Ranger Mini 3 wheeled robot, built on **ROS 2 Humble** for **Ubuntu 22.04**. The system integrates a RoboSense RS-Helios-16P LiDAR, Bynav/NovAtel OEM7-compatible IMU, Ranger CAN bus base driver, FAST-LIO mapping, PCD-to-grid conversion, NDT_OMP point cloud localization, and Nav2 point-goal navigation.

The current navigation chain does **not** use GNSS position or wheel odometry as the main localization source. Bynav is used as an IMU source, and wheel odometry is published to `/wheel/odom` for diagnostics. Runtime pose for navigation is primarily produced by NDT scan matching against a pre-built PCD map.

## Build System

Single **colcon workspace**:

| Directory | Purpose |
|-----------|---------|
| `src/base_driver/` | AgileX/Weston `ugv_sdk`, `async_port`, and `ranger_ros2` base driver |
| `src/bynav_ros2_driver/` | Bynav/NovAtel ROS 2 driver and `novatel_oem7_msgs` |
| `src/lidar_driver/` | RoboSense `rslidar_sdk`, `rslidar_msg`, and `rs_to_velodyne` point cloud converter |
| `src/slam/` | FAST-LIO ROS 2 mapping, Livox compatibility messages, and `pcd2grid` |
| `src/navigation/` | `hdl_localization_ros2`, `ndt_omp_ros2`, Nav2 configuration, and `rm3_bringup` |
| `maps/` | Default `map.pcd`, `map.pgm`, and `map.yaml` |
| `scripts/` | Convenience scripts for CAN, mapping, sensors, and navigation |

### Building

```bash
source /opt/ros/humble/setup.bash
cd ~/rm3_nav_ros2
./build.sh
```

`build.sh` installs required system/ROS dependencies and runs:

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

After building, source the workspace in every terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/rm3_nav_ros2/install/setup.bash
```

## Running The System

### First-Time Or New-Site Workflow

For a new experimental site, create maps before running autonomous navigation:

```bash
cd ~/rm3_nav_ros2
./scripts/setup_can.sh can1
./scripts/start_mapping.sh
```

After remote-driving the robot through the area and saving the PCD map, convert it to a Nav2 occupancy grid:

```bash
PCD_FILE=$(pwd)/maps/map.pcd MAP_OUTPUT=$(pwd)/maps/map ./scripts/pcd2grid.sh
```

Expected map files:

- `maps/map.pcd` — 3D point cloud map for NDT localization
- `maps/map.pgm` — 2D occupancy grid for Nav2
- `maps/map.yaml` — 2D map metadata

### Existing-Map Navigation

When `maps/map.pcd`, `maps/map.pgm`, and `maps/map.yaml` already match the current site:

```bash
cd ~/rm3_nav_ros2
./scripts/setup_can.sh can1
./scripts/start_navigation.sh
```

`start_navigation.sh` opens multiple gnome-terminal tabs and starts:

- `start_base.sh` — Ranger base driver, subscribes `/cmd_vel`, publishes `/wheel/odom`
- `start_lidar.sh` — RoboSense LiDAR, publishes `/rslidar_points`, converts to `/velodyne_points`
- `start_bynav.sh` — Bynav/NovAtel driver and IMU corrector, publishes `/imu/data`
- `start_nav.sh` — NDT localization, Nav2 map server, Nav2 navigation stack, and RViz2

The full ROS 2 launch entry point is:

```bash
ros2 launch rm3_bringup all.launch.py
```

Common launch arguments:

- `can_port` (default: `can1`) — CAN adapter used by `ranger_ros2`
- `bynav_port` (default: `/dev/ttyUSB0`) — Bynav serial port
- `bynav_baud` (default: `460800`) — Bynav serial baud rate
- `bynav_imu_rate` (default: `125`) — IMU rate used by the correction node
- `start_lidar` (default: `true`) — starts RoboSense driver and converter
- `start_bynav` (default: `true`) — starts Bynav driver and IMU correction
- `map` (default: `maps/map.yaml`) — Nav2 2D map
- `globalmap_pcd` (default: `maps/map.pcd`) — NDT global point cloud map
- `rviz` (default: `true`) — starts RViz2

Example:

```bash
ros2 launch rm3_bringup all.launch.py \
  can_port:=can1 \
  bynav_port:=/dev/ttyUSB0 \
  bynav_baud:=460800 \
  map:=$(pwd)/maps/map.yaml \
  globalmap_pcd:=$(pwd)/maps/map.pcd \
  rviz:=true
```

## Architecture

### TF Tree

Current ROS 2 navigation uses a localization-driven TF tree:

```text
map -> base_link -> velodyne
              └──> imu_link
```

- `map -> base_link`: published by `hdl_localization_ros2` from NDT scan matching against `map.pcd`
- `base_link -> velodyne`: static transform in `rm3_bringup/launch/navigation.launch.py`
- `base_link -> imu_link`: static transform in `rm3_bringup/launch/navigation.launch.py`
- wheel odometry from the base driver is diagnostic only and is published on `/wheel/odom`

This differs from the ROS 1 project, which used a `map -> odom -> base_link` tree. Avoid adding another publisher for the same transform unless the localization architecture is deliberately changed.

When adjusting sensor calibration, keep the static LiDAR transform in `rm3_bringup/launch/navigation.launch.py` consistent with `lidar_to_base_translation` and `lidar_to_base_rpy` in `src/navigation/hdl_localization_ros2/config/rm3.yaml`.

### Sensor Data Flow

```text
RoboSense LiDAR
    -> /rslidar_points
    -> rs_to_velodyne
    -> /velodyne_points

Bynav/NovAtel
    -> /bynav/imu/data_raw
    -> imu_corrector
    -> /imu/data

Ranger base
    -> /wheel/odom diagnostic odometry
    <- /cmd_vel from Nav2
```

### Mapping Pipeline

```text
/velodyne_points + /imu/data
    -> FAST-LIO ROS 2
    -> /map_save
    -> maps/map.pcd
    -> pcd2grid
    -> maps/map.pgm + maps/map.yaml
```

### Localization Pipeline

```text
maps/map.pcd
    -> hdl_localization_ros2 global map target

/velodyne_points + /imu/data
    -> NDT_OMP scan matching
    -> /globalmap
    -> /aligned_points
    -> /hdl_status
    -> /odom
    -> TF map -> base_link
```

Key localization parameters are in:

```text
src/navigation/hdl_localization_ros2/config/rm3.yaml
```

### Navigation Stack

ROS 2 navigation uses Nav2 instead of ROS 1 `move_base`:

- Map server: `nav2_map_server`
- Global planner: `nav2_navfn_planner/NavfnPlanner`
- Local controller: `nav2_mppi_controller::MPPIController`
- Global costmap: static map + inflation
- Local costmap: rolling window + `spatio_temporal_voxel_layer` using `/velodyne_points`
- Optional multi-waypoint behavior: Nav2 `waypoint_follower`
- Velocity smoothing: Nav2 `velocity_smoother`

All Nav2 parameters are in:

```text
src/navigation/rm3_bringup/config/nav2_params.yaml
```

## Important Differences From The ROS 1 Project

- ROS 1 used five separate catkin workspaces; ROS 2 uses one colcon workspace.
- ROS 1 used `move_base + GlobalPlanner + TEB`; ROS 2 uses `Nav2 + Navfn + MPPI`.
- ROS 1 used nodelets for HDL localization; ROS 2 uses a normal `rclcpp` node.
- ROS 1 used `map -> odom -> base_link`; current ROS 2 code publishes `map -> base_link` directly.
- ROS 1 used `/odom` from the base more directly; ROS 2 publishes base odometry on `/wheel/odom` for diagnostics.
- ROS 1 had `mulity_task`; ROS 2 currently relies on Nav2 goal / waypoint interfaces.
- ROS 1 maps lived under `slam/maps/`; ROS 2 default maps live under `maps/`.

## Common Checks

```bash
ros2 topic list
ros2 topic hz /velodyne_points
ros2 topic hz /imu/data
ros2 topic echo /hdl_status
ros2 topic echo /cmd_vel
ros2 run tf2_tools view_frames
ros2 lifecycle get /map_server
candump can1
```

## Testing

The workspace has been organized as a ROS 2 Humble colcon workspace. Build verification is done with:

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Real-robot verification must be staged carefully:

1. Confirm CAN, LiDAR, and IMU topics.
2. Confirm TF and RViz2 visualization.
3. Build or load a map that matches the current site.
4. Use RViz2 `2D Pose Estimate` to initialize NDT.
5. Send a short, low-speed Nav2 goal with emergency stop available.

## Codex Desktop And WSL Command Notes

This repository lives inside WSL at `/home/xsun/rm3_nav_ros2`, while Codex Desktop may launch commands through Windows PowerShell. To avoid Windows/WSL boundary issues, follow these rules when running tools here:

- Prefer executing repository commands inside WSL with an explicit working directory:

```powershell
wsl -d Ubuntu-22.04 --cd /home/xsun/rm3_nav_ros2 -- bash -lc "<command>"
```

- Do not rely on PowerShell `workdir` being set to `\\wsl.localhost\...`; it may silently fall back to `C:\WINDOWS\System32\WindowsPowerShell\v1.0`, causing `git`, `rg`, or relative paths to run in the wrong directory.
- Be careful with shell metacharacters in commands sent from PowerShell. Pipes, heredocs, `<...>` C++ templates, `$()` substitutions, and nested quotes can be interpreted by PowerShell before WSL receives them. For complex scripts, put the script in a temporary file or run a simple `bash -lc` command whose quoting has been checked.
- Inside WSL, `rg` may resolve to the Codex Windows bundled binary under `/mnt/c/Program Files/...`, which can fail with permission errors. If that happens, use native WSL tools such as `find`, `grep`, `sed`, and `git grep`, or call `/usr/bin/rg` only if it exists.
- Prefer WSL paths (`/home/xsun/rm3_nav_ros2/...`) in commands and logs. Avoid mixing UNC paths and Linux paths in the same operation.
- For ROS 2 validation, source ROS and the workspace inside the same WSL shell invocation:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select <package> --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- If a repository script is documented as `./scripts/name.sh` but fails with `Permission denied`, check `ls -l scripts/name.sh` and set the executable bit with `chmod +x scripts/name.sh` when appropriate.

