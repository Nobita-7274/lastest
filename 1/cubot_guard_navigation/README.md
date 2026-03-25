# cubot_guard_navigation

cubot_guard 导航功能包，集成 FAST-LIO SLAM、pointcloud_to_laserscan 和 Nav2 导航栈。

## 主要模块

| 模块 | 功能说明 |
| :--: | :------: |
| `config/nav2_params.yaml` | Nav2 参数配置 |
| `config/pointcloud_to_laserscan.yaml` | 点云转激光扫描参数 |
| `config/rviz_nav2.rviz` | RViz 可视化配置 |
| `behavior_trees/` | 行为树 XML 配置 |
| `launch/slam_navigation.launch.py` | SLAM 导航启动文件 |

## 架构说明

```
/guard/points (点云)
    |
    +-> FAST-LIO SLAM
    |       |
    |       +-> /Odometry (里程计)
    |       +-> /Laser_map (激光地图)
    |       +-> TF: odom -> base_link
    |
    +-> pointcloud_to_laserscan
            |
            +-> /scan (2D 激光扫描)
                    |
                    +-> Nav2 Costmap
```

## 话题说明

### 输入话题

| 话题 | 类型 | 说明 |
| :--: | :--: | :--: |
| `/guard/points` | `sensor_msgs/PointCloud2` | 点云输入 (来自 restamp 节点) |
| `/guard/imu` | `sensor_msgs/Imu` | IMU 数据 |

### 输出话题

| 话题 | 类型 | 说明 |
| :--: | :--: | :--: |
| `/Odometry` | `nav_msgs/Odometry` | FAST-LIO 里程计 |
| `/Laser_map` | `sensor_msgs/PointCloud2` | FAST-LIO 激光地图 |
| `/scan` | `sensor_msgs/LaserScan` | 2D 激光扫描 |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 速度指令 |
| `/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | 局部代价地图 |
| `/global_costmap/costmap` | `nav_msgs/OccupancyGrid` | 全局代价地图 |

## 使用说明

### 启动 SLAM 导航

```bash
cd ~/cubot_guard_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# 仿真模式
ros2 launch cubot_guard_navigation slam_navigation.launch.py use_sim_time:=true

# 实机模式
ros2 launch cubot_guard_navigation slam_navigation.launch.py use_sim_time:=false
```

### 完整仿真流程

```bash
# 终端 1: 启动仿真环境
ros2 launch cubot_guard_sim simulation.launch.py use_sim_time:=true

# 终端 2: 启动导航 (等待仿真启动后)
ros2 launch cubot_guard_navigation slam_navigation.launch.py use_sim_time:=true
```

或使用一键启动脚本：

```bash
cd ~/cubot_guard_ws
./sim.sh
```

### 设置导航目标

1. 在 RViz 中使用 "2D Goal Pose" 工具
2. 或通过命令行发布目标：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}}}}"
```

## 参数说明

| 参数 | 默认值 | 说明 |
| :--: | :----: | :--: |
| `use_sim_time` | `true` | 使用仿真时间 |
| `use_rviz` | `true` | 启动 RViz 可视化 |
| `autostart` | `true` | 自动启动 Nav2 生命周期节点 |
| `map` | `` | 地图文件路径 (空则为 SLAM 模式) |

## TF 坐标系

```
map
 └── odom (静态 TF / FAST-LIO)
      └── base_link
           └── link_sensor_lidar
           └── link_sensor_imu
```

## 验证命令

```bash
# 检查 FAST-LIO 输出
ros2 topic info /Odometry
ros2 topic hz /Odometry

# 检查 2D 扫描
ros2 topic info /scan
ros2 topic hz /scan

# 检查 TF 树
ros2 run tf2_tools view_frames

# 检查 Nav2 生命周期状态
ros2 service call /lifecycle_manager_navigation/get_state \
    lifecycle_msgs/srv/GetState
```

## 依赖

- ROS 2 Jazzy
- Nav2
- FAST-LIO
- pointcloud_to_laserscan
