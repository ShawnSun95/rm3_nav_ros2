# rm3_nav_ros2

RM3 / Ranger Mini 3 的 ROS 2 Humble 导航工作区，目标环境为 Ubuntu 22.04 + ROS 2 Humble。项目把底盘 CAN 驱动、RoboSense 16 线雷达、ByNav/NovAtel IMU、FAST-LIO 建图、PCD 转栅格地图、NDT_OMP 点云定位和 Nav2 导航整合到同一个 colcon workspace 中。

当前导航链路不使用 GNSS 位置或轮速里程计参与融合：ByNav 只提供 IMU，底盘轮速里程计只发布到 `/wheel/odom` 作为诊断，实时位姿主要由 PCD 地图上的 NDT 点云匹配给出。

## 目录结构

```text
rm3_nav_ros2/
├── build.sh                         # 一键安装依赖并编译
├── maps/                            # 当前默认 PCD/PGM/YAML 地图
├── scripts/                         # 常用启动脚本
└── src/
    ├── base_driver/                 # RM3 / Ranger Mini 3 底盘、CAN 和 ugv_sdk
    ├── bynav_ros2_driver/           # ByNav/NovAtel OEM7 驱动和消息
    ├── lidar_driver/                # RoboSense 驱动和点云格式转换
    ├── slam/                        # FAST-LIO 建图、Livox 兼容消息、pcd2grid
    └── navigation/                  # NDT_OMP 定位、Nav2 参数、整车 bringup
```

## 硬件与软件前提

- Ubuntu 22.04
- ROS 2 Humble，建议安装 Desktop 版
- RM3 / Ranger Mini 3 底盘和 CAN-USB 适配器
- RoboSense RSHELIOS_16P，默认 MSOP 端口 `6699`、DIFOP 端口 `7788`
- ByNav/NovAtel OEM7 兼容设备，默认串口 `/dev/ttyUSB0`、波特率 `460800`
- 默认工作区路径：`~/rm3_nav_ros2`，也可以放在别处，脚本会自动识别自身所在目录

## 一键安装依赖并编译

首次在目标机上安装 ROS 2 Humble 后，执行：

```bash
cd ~/rm3_nav_ros2
chmod +x build.sh scripts/*.sh
./build.sh
```

`build.sh` 会安装系统依赖和 ROS 依赖，初始化 rosdep，然后使用 Release 模式执行：

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

编译完成后，在每个新终端中加载环境：

```bash
source /opt/ros/humble/setup.bash
source ~/rm3_nav_ros2/install/setup.bash
```

如果想让终端自动加载，可以追加到 `~/.bashrc`：

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source ~/rm3_nav_ros2/install/setup.bash" >> ~/.bashrc
```

## 启动前检查

每次上车前建议先确认硬件链路：

```bash
ls -l /dev/ttyUSB0
ip link show can1
ros2 topic list
```

当前 launch 默认使用 `can1`，原因是 Jetson 板载 mttcan 常占用 `can0`，外接 gs_usb CAN 适配器通常是 `can1`。如果你的机器是 `can0`，启动时传入 `can_port:=can0` 或设置环境变量 `CAN_PORT=can0`。

## 项目启动

### 1. 启动 CAN

```bash
cd ~/rm3_nav_ros2
./scripts/setup_can.sh can1
```

如果使用默认 `can1`，也可以直接：

```bash
./scripts/setup_can.sh
```

### 2. 启动完整导航

推荐整车导航入口：

```bash
./scripts/start_navigation.sh
```

雷达转换节点 `rs_to_velodyne` 在已有转换循环内按需发布前方 XYZ 点云
`/navigation/front_points`。当前雷达与车体同向且前移 0.24 m，因此雷达坐标
`x >= -0.24` 对应车体前方 180°。调整安装位置时需同步检查
`sensors.launch.py` 的 `front_min_x` 和导航静态 TF。局部代价地图、全局实时障碍层和碰撞监控使用该话题；
NDT 定位继续使用完整点云。局部 STVL 的 `voxel_decay: 0.0` 使历史点在下次
地图更新时过期，避免原先前方的点在转向后仍保留两秒。后方实时点云不再
提供停车、减速或避障保护，包括倒车和原地旋转时。静态地图及全局障碍层
已有的记录仍可影响全局路径；此设置不删除静态地图障碍。

修改后编译 `colcon build --packages-select rs_to_velodyne rm3_bringup --symlink-install`，
再重启雷达和导航。


这个脚本会用 gnome-terminal 分标签页启动：

- `start_base.sh`：底盘驱动，订阅 `/cmd_vel`，发布 `/wheel/odom`
- `start_lidar.sh`：RoboSense 雷达，输出 `/rslidar_points` 并转换为 `/velodyne_points`
- `start_bynav.sh`：ByNav/NovAtel 驱动和 IMU 校正，输出 `/imu/data`
- `start_nav.sh`：NDT 点云定位、地图服务、Nav2、RViz2

也可以直接用 ROS launch 启动整车：

```bash
source install/setup.bash
ros2 launch rm3_bringup all.launch.py
```

常用参数：

```bash
ros2 launch rm3_bringup all.launch.py \
  can_port:=can1 \
  bynav_port:=/dev/ttyUSB0 \
  bynav_baud:=460800 \
  map:=$(pwd)/maps/map.yaml \
  globalmap_pcd:=$(pwd)/maps/map.pcd \
  rviz:=true
```

只启动导航后端，不启动传感器和底盘：

```bash
./scripts/start_nav.sh
```

只启动雷达或 ByNav：

```bash
./scripts/start_lidar.sh
./scripts/start_bynav.sh
```

### 3. RViz 中初始化和导航

启动后在 RViz2 中检查：

- `/globalmap` 是否出现 PCD 全局点云
- `/map` 是否出现 2D 栅格地图
- `/velodyne_points` 是否实时刷新
- TF 是否连通：`map -> base_link -> velodyne/imu_link`

第一次定位或位姿明显偏移时，使用 RViz2 的 **2D Pose Estimate** 发布 `/initialpose`，让 NDT 从接近真实位置的初值开始匹配。定位稳定后，再用 **Nav2 Goal** 发送导航目标。

## 建图流程

启动建图：

```bash
cd ~/rm3_nav_ros2
./scripts/start_mapping.sh
```

该脚本会启动雷达、ByNav/IMU 和 FAST-LIO。FAST-LIO 的当前参数位于：

```text
src/navigation/rm3_bringup/config/fast_lio.yaml
```

默认 PCD 保存到：

```text
maps/map.pcd
```

`start_slam.sh` 会定时调用 `/map_save`，并在退出时再尝试保存一次。需要修改保存路径时：

```bash
MAP_NAME=test_area.pcd ./scripts/start_slam.sh
```

将 PCD 转成 Nav2 可用的 2D 栅格地图：

```bash
PCD_FILE=$(pwd)/maps/map.pcd MAP_OUTPUT=$(pwd)/maps/map ./scripts/pcd2grid.sh
```

输出文件：

- `maps/map.pgm`
- `maps/map.yaml`

## 算法结构

### 传感器与底盘层

RoboSense 驱动 `rslidar_sdk` 从 UDP 接收 RSHELIOS_16P 数据，发布 `/rslidar_points`。由于后续 FAST-LIO 和 HDL/NDT 链路使用 Velodyne 风格点云字段，`rs_to_velodyne` 会把点云转换为 `/velodyne_points`，frame 为 `velodyne`。

ByNav/NovAtel 驱动只加载 IMU 相关 handler 和初始化命令，不启用 GNSS 位置、速度、里程计 handler。`imu_corrector` 将原始 IMU 转换到项目使用的坐标和尺度，发布 `/imu/data`。

Ranger 底盘通过 CAN 接收 Nav2 输出的 `/cmd_vel`。轮式里程计发布到 `/wheel/odom`，但不发布 TF，也不被 Nav2 或定位节点作为主定位来源。

### 建图：FAST-LIO

FAST-LIO 订阅 `/velodyne_points` 和 `/imu/data`。核心流程是 IMU 预积分预测运动、点云去畸变、迭代 ESKF 更新和局部 ikd-tree 地图维护。项目中关闭特征提取，使用直接点云匹配模式；外参、雷达线数、扫描频率、滤波分辨率和噪声参数都在 `fast_lio.yaml` 中配置。建图结果通过 `/map_save` 保存为 PCD。

### 地图转换：pcd2grid

`pcd2grid` 读取 FAST-LIO 生成的 PCD 点云，根据高度阈值和分辨率生成 Nav2 使用的 2D occupancy grid。默认启用 ground-relative 判断，用较低高度点估计地面，再把指定高度范围内的点投影为障碍物。

### 定位：hdl_localization_ros2 + NDT_OMP

定位节点读取 `maps/map.pcd` 作为全局点云地图，并下采样后设置为 NDT target。运行时订阅 `/velodyne_points`：

1. 将雷达点云按 `lidar_to_base_translation` 转到 `base_link`
2. 使用 voxel grid 按 `downsample_resolution` 下采样
3. 使用上一帧位姿作为初值
4. 如果 IMU 可用，用短时间累计 yaw 作为 NDT 初始朝向预测
5. 运行 NDT_OMP scan matching，当前默认 `DIRECT7`
6. 发布 `/odom`、`/aligned_points`、`/hdl_status` 和 TF

关键参数在：

```text
src/navigation/hdl_localization_ros2/config/rm3.yaml
```

当前 TF 发布方式是 `map -> base_link`。`navigation.launch.py` 同时静态发布：

- `base_link -> velodyne`
- `base_link -> imu_link`

### 导航：Nav2

Nav2 配置位于：

```text
src/navigation/rm3_bringup/config/nav2_params.yaml
```

主要结构：

- 全局规划器：`nav2_navfn_planner/NavfnPlanner`
- 局部控制器：`nav2_mppi_controller::MPPIController`
- 全局代价地图：静态地图层 + inflation，不写入实时点云，避免初始化位姿跳变后留下错误障碍
- 局部代价地图：rolling window + `spatio_temporal_voxel_layer`，使用 `/velodyne_points` 做实时障碍标记和清除
- 多航点：Nav2 `waypoint_follower`
- 速度平滑：Nav2 `velocity_smoother`

MPPI 以差速模型运行，限制横向速度为 0，最大线速度约 `0.75 m/s`，最大角速度约 `0.35 rad/s`。实车首测建议先降低目标速度并保留急停手段。

## 常用调试命令

```bash
ros2 topic hz /velodyne_points
ros2 topic hz /imu/data
ros2 topic echo /hdl_status
ros2 topic echo /cmd_vel
ros2 run tf2_tools view_frames
ros2 lifecycle get /map_server
candump can1
```

## 关键参数位置

- `src/navigation/rm3_bringup/config/rslidar.yaml`：雷达型号、端口、距离范围、话题
- `src/navigation/rm3_bringup/config/bynav_handlers.yaml`：ByNav/NovAtel 消息 handler
- `src/navigation/rm3_bringup/config/bynav_init_commands.yaml`：接收机初始化命令
- `src/navigation/rm3_bringup/config/fast_lio.yaml`：FAST-LIO 建图参数
- `src/navigation/hdl_localization_ros2/config/rm3.yaml`：NDT 定位参数
- `src/navigation/rm3_bringup/config/nav2_params.yaml`：Nav2 规划、控制和代价地图参数
- `src/navigation/rm3_bringup/launch/`：整车启动入口
- `maps/`：默认 PCD 和栅格地图

## 常见问题

### 找不到 ROS 环境

确认 ROS 2 Humble 已安装：

```bash
ls /opt/ros/humble/setup.bash
```

### 找不到 `/dev/ttyUSB0`

检查 ByNav 设备端口：

```bash
ls -l /dev/ttyUSB*
```

然后启动时覆盖参数：

```bash
BYNAV_PORT=/dev/ttyUSB1 ./scripts/start_bynav.sh
```

### CAN 不是 `can1`

查看接口：

```bash
ip link
```

然后指定：

```bash
CAN_PORT=can0 ./scripts/start_base.sh
```

### RViz 里点云有但定位不收敛

先确认 PCD 地图和当前场地一致，再用 **2D Pose Estimate** 给出接近真实位置的初值。NDT 对初值比较敏感，初值差太大时容易匹配到错误局部极值。

### `/map` 没有发布

检查地图文件是否存在：

```bash
ls -lh maps/map.yaml maps/map.pgm
ros2 lifecycle get /map_server
```

### STVL 插件加载失败

确认依赖已安装：

```bash
sudo apt install ros-humble-spatio-temporal-voxel-layer
```

然后重新 source 工作区。

## 当前验证范围

该工程已整理为 ROS 2 Humble colcon 工作区，核心包包括底盘、雷达、ByNav、FAST-LIO、NDT 定位和 Nav2 bringup。由于真实车辆、雷达、IMU、CAN 总线的状态会随现场变化，首次上车请低速验证：先看话题和 TF，再初始化定位，最后发送短距离导航目标。
