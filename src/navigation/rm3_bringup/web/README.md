# RM3 Web Control

浏览器通过 ROSBridge 直接连接 ROS 2，提供地图目标下发、任务取消、底盘遥控、
急停和状态监控。

## 安装依赖

```bash
sudo apt update
sudo apt install ros-humble-rosbridge-suite
```

## 启动

随整车启动（默认开启）：

```bash
ros2 launch rm3_bringup all.launch.py
```

或仅启动网页和 ROSBridge：

```bash
ros2 launch rm3_bringup web.launch.py
```

同一局域网设备访问 `http://机器人IP:8080`。默认连接
`ws://机器人IP:9090`，也可在右上角设置中修改。

> 手动控制和紧急停止依赖网络链路，不能替代车体上的硬件急停。
