"""
Guard Bringup Launch File for Real Robot (Perfect TF Alignment Version)

哨兵机器人完整启动文件，启动以下功能模块:
  1. 机器人模型发布 (URDF → TF)
  2. TF 坐标系桥接 (FAST-LIO ↔ Nav2)
  3. 里程计中继 (FAST-LIO Odometry → nav2 odom)
  4. 定位 TF 发布 (map → odom，来自外部 pose 估计)
  5. 点云转 2D 激光扫描 (3D PointCloud → LaserScan)
  6. 静态地图服务
  7. Nav2 导航栈
  8. RViz2 可视化 (可选)

TF 树结构:
  map → odom (由 pose_to_tf_node 发布)
    odom → camera_init (静态, 单位变换)
      camera_init → body (由 FAST-LIO 发布)
    odom → base_link (由 odom_relay_node 从 FAST-LIO 里程计转发)
      base_link → lidar_link (由 robot_state_publisher 从 URDF 发布)
        lidar_link → body (静态, 单位变换, 桥接 FAST-LIO 的 body 帧)
      base_link → imu_link (由 robot_state_publisher 从 URDF 发布)
      base_link → *_wheel (由 robot_state_publisher 从 URDF 发布)
"""

import os

from ament_index_python.packages import get_package_share_directory, get_package_prefix

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch.conditions import IfCondition

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # ======================== 路径定义 ========================
    # 获取本包和 nav2_bringup 包的 share 目录
    nav_pkg_dir = get_package_share_directory('cubot_guard_navigation')
    nav_pkg_prefix = get_package_prefix('cubot_guard_navigation')
    nav2_bringup_pkg_dir = get_package_share_directory('nav2_bringup')

    # 各配置文件的绝对路径
    nav2_params_file = os.path.join(nav_pkg_dir, 'config', 'nav2_params.yaml')    # Nav2 导航参数
    p2l_params_file = os.path.join(nav_pkg_dir, 'config', 'pointcloud_to_laserscan.yaml')  # 点云转激光配置
    rviz_config_file = os.path.join(nav_pkg_dir, 'config', 'rviz_nav2.rviz')      # RViz 显示配置
    default_urdf = os.path.join(nav_pkg_dir, 'urdf', 'guard.xacro')               # 机器人 URDF 模型
    default_map_file = os.path.join(nav_pkg_dir, 'maps', 'hallway.yaml')           # 默认地图文件

    # 行为树包路径
    bt_pkg_dir = get_package_share_directory('cubot_guard_behavior_tree')
    default_bt_xml = os.path.join(bt_pkg_dir, 'behavior_trees', 'sentinel_main_tree.xml')

    # ======================== Launch 参数声明 ========================
    use_sim_time = LaunchConfiguration('use_sim_time')     # 是否使用仿真时间
    use_rviz = LaunchConfiguration('use_rviz')             # 是否启动 RViz
    autostart = LaunchConfiguration('autostart')           # Nav2 是否自动启动
    urdf_file = LaunchConfiguration('urdf')                # URDF 文件路径
    pose_topic = LaunchConfiguration('pose_topic')         # 外部位姿估计话题 (用于 map→odom TF)
    odom_topic = LaunchConfiguration('odom_topic')         # FAST-LIO 里程计话题
    map_yaml_file = LaunchConfiguration('map')             # 地图 YAML 文件路径
    bt_xml_file = LaunchConfiguration('bt_xml')             # 行为树 XML 文件路径

    # ======================== 机器人模型发布 ========================

    # 关节状态发布器: 发布各关节 (轮子) 的默认状态
    # 实物机器人上轮子关节状态不影响导航, 但 robot_state_publisher 需要它来构建完整 TF 树
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # 机器人状态发布器: 解析 URDF/xacro 并发布 base_link → 各子坐标系 的 TF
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

    # 静态 TF: odom → camera_init (单位变换)
    # camera_init 是 FAST-LIO 的起始坐标系, 将其与 odom 对齐
    # 这样 FAST-LIO 发布的 camera_init → body TF 就能正确接入导航 TF 树
    static_tf_odom_camera_init = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='odom_to_camera_init',
        arguments=['0', '0', '0', '0', '0', '0', 'odom', 'camera_init'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # 静态 TF: lidar_link → body (单位变换)
    # body 是 FAST-LIO 使用的传感器坐标系名称
    # 将其与 URDF 中定义的 lidar_link 对齐, 实现 FAST-LIO 和 URDF 模型的统一
    static_tf_lidar_body = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_to_body',
        arguments=['0', '0', '0', '0', '0', '0', 'lidar_link', 'body'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # ======================== 里程计与定位 ========================

    # 里程计中继节点: 将 FAST-LIO 输出的里程计转换为标准 nav_msgs/Odometry
    # 并发布 odom → base_link 的 TF 变换
    odom_relay_script = os.path.join(nav_pkg_prefix, 'lib', 'cubot_guard_navigation', 'odom_relay_node.py')
    odom_relay_node = ExecuteProcess(
        cmd=['python3', odom_relay_script, 
             '--ros-args', '-p', ['use_sim_time:=', use_sim_time]], 
        output='screen'
    )

    # 位姿转 TF 节点: 订阅外部位姿估计 (如 AMCL 或 FAST-LIO 全局定位),
    # 计算并发布 map → odom 的 TF 变换, 实现全局定位
    pose_to_tf_script = os.path.join(nav_pkg_prefix, 'lib', 'cubot_guard_navigation', 'pose_to_tf_node.py')
    pose_to_tf_node = ExecuteProcess(
        cmd=['python3', pose_to_tf_script,
             '--ros-args', 
             '-p', ['pose_topic:=', pose_topic],     # 位姿输入话题
             '-p', ['odom_topic:=', odom_topic],      # 里程计话题 (用于计算 map→odom 偏移)
             '-p', 'map_frame:=map', 
             '-p', 'odom_frame:=odom', 
             '-p', ['use_sim_time:=', use_sim_time]], 
        output='screen',
    )

    # ======================== 点云转激光扫描 ========================

    # pointcloud_to_laserscan: 将 FAST-LIO 输出的 3D 点云转换为 2D LaserScan
    # 输入: /cloud_registered_body (机体坐标系下的配准点云, 延迟低)
    # 输出: /scan (2D 激光扫描, 供 Nav2 代价地图使用)
    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        parameters=[p2l_params_file, 
                    {'use_sim_time': use_sim_time}],
        remappings=[('cloud_in', '/cloud_registered_body'), ('scan', '/scan')],
        output='screen',
    )

    # ======================== 地图服务 ========================

    # 地图服务器: 加载预建的静态地图, 发布到 /map 话题
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}, 
                    {'yaml_filename': map_yaml_file}],
    )

    # 地图生命周期管理器: 负责激活 map_server 节点
    # 独立于 Nav2 的生命周期管理器, 确保地图先于导航栈就绪
    map_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time},
                    {'autostart': True},
                    {'node_names': ['map_server']}]
    )

    # ======================== Nav2 导航栈 ========================

    # 包含 nav2_bringup 的 navigation_launch.py, 启动完整的 Nav2 导航栈
    # 包括: controller_server, planner_server, behavior_server, bt_navigator 等
    nav2_navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_pkg_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_file,
            'autostart': autostart,
            'use_composition': 'False',     # 不使用组合节点, 便于调试
        }.items()
    )

    # ======================== 可视化 ========================

    # RViz2: 导航可视化工具 (可通过 use_rviz 参数控制是否启动)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    # ======================== 任务级行为树执行器 ========================

    # mission_executor: 加载 sentinel_main_tree.xml 并 tick 运行
    # 通过 NavigateToPose action 向 bt_navigator 发送导航目标
    # 延迟 5 秒启动, 等待 Nav2 生命周期管理器激活所有节点
    mission_executor_node = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='cubot_guard_behavior_tree',
                executable='mission_executor',
                name='mission_executor',
                output='screen',
                parameters=[nav2_params_file,
                            {'bt_xml_filename': bt_xml_file}],
            )
        ],
    )

    # ======================== 组装 LaunchDescription ========================
    ld = LaunchDescription()

    # 声明所有 launch 参数及其默认值
    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='false'))      # 仿真时间开关
    ld.add_action(DeclareLaunchArgument('use_rviz', default_value='true'))           # RViz 开关
    ld.add_action(DeclareLaunchArgument('autostart', default_value='true'))          # Nav2 自动启动
    ld.add_action(DeclareLaunchArgument('urdf', default_value=default_urdf))         # URDF 文件
    ld.add_action(DeclareLaunchArgument('pose_topic', default_value='/posestamped')) # 位姿话题
    ld.add_action(DeclareLaunchArgument('odom_topic', default_value='/Odometry'))    # 里程计话题
    ld.add_action(DeclareLaunchArgument('map', default_value=default_map_file))      # 地图文件
    ld.add_action(DeclareLaunchArgument('bt_xml', default_value=default_bt_xml))    # 行为树 XML

    # --- 基础层: 机器人模型 + TF ---
    ld.add_action(joint_state_publisher)
    ld.add_action(robot_state_publisher)
    ld.add_action(static_tf_odom_camera_init)
    ld.add_action(static_tf_lidar_body)       

    # --- 感知层: 里程计 + 定位 + 激光扫描 ---
    ld.add_action(odom_relay_node)
    ld.add_action(pose_to_tf_node)
    ld.add_action(pointcloud_to_laserscan_node)
    
    # --- 导航层: 地图 + Nav2 ---
    ld.add_action(map_server_node)
    ld.add_action(map_lifecycle_manager)
    ld.add_action(nav2_navigation_cmd)
    
    # --- 可视化 ---
    ld.add_action(rviz_node)

    # --- 任务层: 行为树决策执行器 (延迟 5 秒等 Nav2 就绪) ---
    ld.add_action(mission_executor_node)

    return ld
