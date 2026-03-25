"""
Guard SLAM Launch File for Real Robot (边建图边导航模式)

与 guard_bringup.launch.py 的区别:
  - 不需要预建地图 (无 map_server)
  - 使用 slam_toolbox 在线异步建图, 实时生成 2D 占据栅格
  - slam_toolbox 自动发布 map → odom TF (替代 pose_to_tf_node)

启动的功能模块:
  1. 机器人模型发布 (URDF → TF)
  2. TF 坐标系桥接 (FAST-LIO ↔ Nav2)
  3. 里程计中继 (FAST-LIO Odometry → nav2 odom)
  4. 点云转 2D 激光扫描 (3D PointCloud → LaserScan)
  5. SLAM Toolbox 在线建图 (实时生成地图 + map→odom TF)
  6. Nav2 导航栈
  7. RViz2 可视化 (可选)

TF 树结构 (与 bringup 版的区别: map→odom 由 slam_toolbox 发布):
  map → odom (由 slam_toolbox 发布, 替代 pose_to_tf_node)
    odom → camera_init (静态, 单位变换)
      camera_init → body (由 FAST-LIO 发布)
    odom → base_link (由 odom_relay_node 从 FAST-LIO 里程计转发)
      base_link → lidar_link (由 robot_state_publisher 从 URDF 发布)
        lidar_link → body (静态, 单位变换, 桥接 FAST-LIO 的 body 帧)
      base_link → imu_link, *_wheel (由 robot_state_publisher 从 URDF 发布)

建图完成后保存地图:
  ros2 run nav2_map_server map_saver_cli -f <地图名称>

使用方法:
  ros2 launch cubot_guard_navigation guard_slam.launch.py
  ros2 launch cubot_guard_navigation guard_slam.launch.py use_rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory, get_package_prefix

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch.conditions import IfCondition

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # ======================== 路径定义 ========================
    nav_pkg_dir = get_package_share_directory('cubot_guard_navigation')
    nav_pkg_prefix = get_package_prefix('cubot_guard_navigation')
    nav2_bringup_pkg_dir = get_package_share_directory('nav2_bringup')

    # 配置文件路径
    nav2_params_file = os.path.join(nav_pkg_dir, 'config', 'nav2_params.yaml')
    slam_params_file = os.path.join(nav_pkg_dir, 'config', 'slam_toolbox.yaml')
    p2l_params_file = os.path.join(nav_pkg_dir, 'config', 'pointcloud_to_laserscan.yaml')
    rviz_config_file = os.path.join(nav_pkg_dir, 'config', 'rviz_nav2.rviz')
    default_urdf = os.path.join(nav_pkg_dir, 'urdf', 'guard.xacro')

    # ======================== Launch 参数 ========================
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    autostart = LaunchConfiguration('autostart')
    urdf_file = LaunchConfiguration('urdf')
    odom_topic = LaunchConfiguration('odom_topic')

    # ======================== 机器人模型发布 ========================

    # 关节状态发布器
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # 机器人状态发布器: URDF → TF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(Command(['xacro ', urdf_file]), value_type=str),
            'use_sim_time': use_sim_time,
        }]
    )

    # ======================== TF 坐标系桥接 ========================

    # 静态 TF: odom → camera_init (FAST-LIO 起始帧对齐)
    static_tf_odom_camera_init = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='odom_to_camera_init',
        arguments=['0', '0', '0', '0', '0', '0', 'odom', 'camera_init'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # 静态 TF: lidar_link → body (FAST-LIO 传感器帧桥接)
    static_tf_lidar_body = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_to_body',
        arguments=['0', '0', '0', '0', '0', '0', 'lidar_link', 'body'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # ======================== 里程计 ========================

    # 里程计中继: FAST-LIO Odometry → odom→base_link TF
    # 注意: SLAM 模式下不启动 pose_to_tf_node, 因为 slam_toolbox 负责 map→odom
    odom_relay_script = os.path.join(nav_pkg_prefix, 'lib', 'cubot_guard_navigation', 'odom_relay_node.py')
    odom_relay_node = ExecuteProcess(
        cmd=['python3', odom_relay_script,
             '--ros-args', '-p', ['use_sim_time:=', use_sim_time]],
        output='screen'
    )

    # ======================== 点云转激光扫描 ========================

    # 3D PointCloud → 2D LaserScan (供 slam_toolbox 和 costmap 使用)
    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        parameters=[p2l_params_file,
                    {'use_sim_time': use_sim_time}],
        remappings=[('cloud_in', '/cloud_registered_body'), ('scan', '/scan')],
        output='screen',
    )

    # ======================== SLAM Toolbox (替代 map_server) ========================

    # slam_toolbox 在线异步建图:
    #   - 订阅 /scan 和 odom→base_link TF
    #   - 实时构建 2D 占据栅格地图, 发布到 /map
    #   - 发布 map → odom TF 变换
    #   - global_costmap 的 static_layer (subscribe_to_updates: true) 会自动接收地图更新
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params_file,
                    {'use_sim_time': use_sim_time}],
    )

    # ======================== Nav2 导航栈 ========================

    # 复用同一份 nav2_params.yaml
    # global_costmap 的 static_layer 配置了 subscribe_to_updates: true,
    # 会自动订阅 slam_toolbox 发布的 /map 更新, 无需修改参数
    nav2_navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_pkg_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_file,
            'autostart': autostart,
            'use_composition': 'False',
        }.items()
    )

    # ======================== 可视化 ========================

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    # ======================== 组装 LaunchDescription ========================
    ld = LaunchDescription()

    # Launch 参数 (注意: SLAM 模式不需要 map 和 pose_topic 参数)
    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='false'))
    ld.add_action(DeclareLaunchArgument('use_rviz', default_value='true'))
    ld.add_action(DeclareLaunchArgument('autostart', default_value='true'))
    ld.add_action(DeclareLaunchArgument('urdf', default_value=default_urdf))
    ld.add_action(DeclareLaunchArgument('odom_topic', default_value='/Odometry'))

    # --- 基础层: 机器人模型 + TF ---
    ld.add_action(joint_state_publisher)
    ld.add_action(robot_state_publisher)
    ld.add_action(static_tf_odom_camera_init)
    ld.add_action(static_tf_lidar_body)

    # --- 感知层: 里程计 + 激光扫描 ---
    ld.add_action(odom_relay_node)
    ld.add_action(pointcloud_to_laserscan_node)

    # --- SLAM 建图 (替代 map_server + pose_to_tf_node) ---
    ld.add_action(slam_toolbox_node)

    # --- 导航层: Nav2 ---
    ld.add_action(nav2_navigation_cmd)

    # --- 可视化 ---
    ld.add_action(rviz_node)

    return ld
