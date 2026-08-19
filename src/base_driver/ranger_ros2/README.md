# ROS2 Packages for Ranger Robot

This repository contains ROS2 support packages for the Ranger robot bases to provide a ROS interface to the robot.

## Supported hardware

* Ranger Mini V1.0
<img src="https://raw.githubusercontent.com/westonrobot/ranger_ros2/4357bdfb9fda828e4b84880e9c34a874cf060b80/docs/ranger_mini_v1.png" width="350" />

* Ranger Mini V2.0
<img src="https://raw.githubusercontent.com/westonrobot/ranger_ros2/4357bdfb9fda828e4b84880e9c34a874cf060b80/docs/ranger_mini_v2.png" width="350" />

* Ranger
<img src="https://raw.githubusercontent.com/westonrobot/ranger_ros2/4357bdfb9fda828e4b84880e9c34a874cf060b80/docs/ranger.png" width="300" />

## Build the package

* Install dependencies

```bash
$ sudo apt install libasio-dev libboost-all-dev
```

* Clone and build the packages in a colcon workspace

```
$ cd ~/ros2_ws/src
$ git clone https://github.com/westonrobot/ugv_sdk.git
$ git clone https://github.com/westonrobot/ranger_ros2.git
$ cd ..
$ colcon build --symlink-install
```

## Setup CAN-To-USB adapter

This project runs on a Jetson. Its on-board `mttcan` controller normally uses
`can0`, so the USB-CAN adapter (`gs_usb`) is normally `can1`. The robot is not
itself detected as `can1`; `can1` is the USB-CAN adapter connected to it.

Confirm the interface/driver mapping before starting:

```bash
readlink -f /sys/class/net/can0/device/driver
readlink -f /sys/class/net/can1/device/driver
```

The interface connected to the robot must report `gs_usb`. Do not use the
Jetson `mttcan` interface unless the robot is physically wired to the Jetson's
on-board CAN transceiver.

First-time setup:

```bash
cd ~/rm3_nav_ros2/src
bash base_driver/ranger_ros2/ranger_bringup/scripts/setup_can2usb.bash
```

After rebooting or reconnecting the USB-CAN adapter:

```bash
bash ~/rm3_nav_ros2/src/base_driver/ranger_ros2/ranger_bringup/scripts/bringup_can2usb.bash
```

Both scripts automatically select the `gs_usb` interface. An interface may
also be supplied explicitly, for example `bringup_can2usb.bash can1`.

Verify that CAN is `ERROR-ACTIVE` and receiving frames:

```bash
ip -details -statistics link show can1
candump can1
```

`BUS-OFF` with a rising TX error counter means that transmitted frames are not
being acknowledged. Check that the correct interface is in use, the robot is
powered, emergency stop is released, CAN_H/CAN_L are not reversed, both ends
share ground, the bus has correct termination, and the bitrate is 500 kbit/s.
    
## Launch ROS2 nodes

* Start the base node for ranger

    ```shell
    $ ros2 launch ranger_bringup ranger.launch.xml # for ranger
    ```

* Start the base node for ranger_mini_v1

    ```shell
    $ ros2 launch ranger_bringup ranger_mini_v1.launch.xml # for ranger_mini 1.0
    ```

* Start the base node for ranger_mini_v2

    ```bash
    $ ros2 launch ranger_bringup ranger_mini_v2.launch.xml # for ranger_mini 2.0
    ```
* Start the base node for ranger_mini_v3

    ```bash
    $ ros2 launch ranger_bringup ranger_mini_v3.launch.xml # for ranger_mini 3.0
    ```

For this RM3 project, the complete system starts through `rm3_bringup` and
defaults to `can1`:

```bash
ros2 launch rm3_bringup all.launch.py
```

The workspace also provides operator scripts in `~/rm3_nav_ros2/scripts`.
Build the workspace once, then start individual components with:

```bash
cd ~/rm3_nav_ros2
./scripts/start_base.sh
./scripts/start_lidar.sh
./scripts/start_bynav.sh
./scripts/start_slam.sh
./scripts/start_nav.sh
```

Normally, use one of the two complete workflows instead. Each component opens
in a separate terminal tab so its output can be inspected independently:

```bash
# Base + LiDAR + ByNav/IMU + FAST-LIO mapping
./scripts/start_mapping.sh

# Base + LiDAR + ByNav/IMU + localization and Nav2
./scripts/start_navigation.sh
```

Optional environment variables can override device and map settings:

```bash
CAN_PORT=can1 ./scripts/start_base.sh
BYNAV_PORT=/dev/ttyUSB0 BYNAV_BAUD=460800 ./scripts/start_bynav.sh
SLAM_CONFIG=fast_lio.yaml SLAM_RVIZ=true ./scripts/start_slam.sh
MAP_FILE=/path/to/map.yaml GLOBALMAP_PCD=/path/to/map.pcd ./scripts/start_nav.sh
```

To override the detected/project interface at launch time:

```bash
ros2 launch rm3_bringup all.launch.py can_port:=can1
ros2 launch ranger_bringup ranger_mini_v2.launch.xml port_name:=can1
```


## ROS interface

### Parameters

* port_name (string): **can1** for this Jetson project
* robot_model (string): **ranger**/ranger_mini_v1/ranger_mini_v2/ranger_mini_v3
* update_rate (int): **50**
* base_frame (string): **base_link**
* odom_frame (string): **odom**
* publish_odom_tf (bool): **true**
* odom_topic_name (string): **odom**

### Published topics

* /system_state (ranger_msgs::SystemState)
* /motion_state (ranger_msgs::MotionState)
* /actuator_state (ranger_msgs::ActuatorStateArray)
* /odom (nav_msgs::Odometry)
* /battery_state (sensor_msgs::BatteryState)

### Subscribed topics

* /cmd_vel (geometry_msgs::Twist)

### Services

* /ranger_base_node/parking_service (ranger_msgs::srv:TriggerParkMode)
