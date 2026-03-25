/**
 * @file mission_executor.cpp
 * @brief 任务级行为树执行器 - 加载并运行 sentinel_main_tree.xml
 *
 * 独立 ROS 2 节点, 运行任务级行为树 (外层决策):
 * - 加载自定义 BT 插件 (cubot_guard_bt_plugins) 和 Nav2 BT 插件
 * - 配置黑板 (NavigateToPose BT 节点所需的 node/timeout 等条目)
 * - 以固定频率 tick 行为树主循环
 *
 * 架构层级:
 *   mission_executor (本节点, 外层)
 *     └── NavigateToPose BT 节点 ──action──> bt_navigator (Nav2, 内层)
 *           └── ComputePath + FollowPath + Recovery
 */

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/utils/shared_library.h"
#include "ament_index_cpp/get_package_share_directory.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = rclcpp::Node::make_shared("mission_executor");

  // ---- 参数声明 ----
  std::string default_bt_xml;
  try {
    std::string bt_pkg_dir =
      ament_index_cpp::get_package_share_directory("cubot_guard_behavior_tree");
    default_bt_xml = bt_pkg_dir + "/behavior_trees/sentinel_main_tree.xml";
  } catch (const std::exception &) {
    default_bt_xml = "";
  }

  auto bt_xml_filename = node->declare_parameter<std::string>(
    "bt_xml_filename", default_bt_xml);
  auto bt_loop_duration = node->declare_parameter<int>(
    "bt_loop_duration", 100);
  auto server_timeout = node->declare_parameter<int>(
    "server_timeout", 20000);
  auto wait_for_service_timeout = node->declare_parameter<int>(
    "wait_for_service_timeout", 1000);

  if (bt_xml_filename.empty()) {
    RCLCPP_ERROR(node->get_logger(),
      "[MissionExecutor] bt_xml_filename 为空, 无法加载行为树");
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(node->get_logger(),
    "[MissionExecutor] 行为树 XML: %s", bt_xml_filename.c_str());
  RCLCPP_INFO(node->get_logger(),
    "[MissionExecutor] tick 周期: %ld ms, server 超时: %ld ms",
    bt_loop_duration, server_timeout);

  // ---- 创建 BT 工厂并加载插件 ----
  BT::BehaviorTreeFactory factory;

  // 加载自定义 BT 插件
  try {
    factory.registerFromPlugin(
      BT::SharedLibrary::getOSName("cubot_guard_bt_plugins"));
    RCLCPP_INFO(node->get_logger(),
      "[MissionExecutor] 已加载自定义插件: cubot_guard_bt_plugins");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(),
      "[MissionExecutor] 加载 cubot_guard_bt_plugins 失败: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  // 加载 Nav2 NavigateToPose BT 节点插件
  try {
    factory.registerFromPlugin(
      BT::SharedLibrary::getOSName("nav2_navigate_to_pose_action_bt_node"));
    RCLCPP_INFO(node->get_logger(),
      "[MissionExecutor] 已加载 Nav2 插件: nav2_navigate_to_pose_action_bt_node");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(),
      "[MissionExecutor] 加载 nav2_navigate_to_pose_action_bt_node 失败: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  // ---- 配置黑板 ----
  // NavigateToPose BT 节点 (nav2_behavior_tree::BtActionNode) 构造时需要以下条目
  auto blackboard = BT::Blackboard::create();
  blackboard->set<rclcpp::Node::SharedPtr>("node", node);
  blackboard->set<std::chrono::milliseconds>(
    "server_timeout", std::chrono::milliseconds(server_timeout));
  blackboard->set<std::chrono::milliseconds>(
    "bt_loop_duration", std::chrono::milliseconds(bt_loop_duration));
  blackboard->set<std::chrono::milliseconds>(
    "wait_for_service_timeout", std::chrono::milliseconds(wait_for_service_timeout));

  // ---- 创建行为树 ----
  BT::Tree tree;
  try {
    tree = factory.createTreeFromFile(bt_xml_filename, blackboard);
    RCLCPP_INFO(node->get_logger(),
      "[MissionExecutor] 行为树创建成功");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(),
      "[MissionExecutor] 创建行为树失败: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  // ---- 主循环: tick 行为树 ----
  rclcpp::WallRate rate{std::chrono::milliseconds(bt_loop_duration)};

  RCLCPP_INFO(node->get_logger(),
    "[MissionExecutor] 开始 tick 主循环 (频率: %.1f Hz)",
    1000.0 / bt_loop_duration);

  while (rclcpp::ok()) {
    // 处理 ROS 2 回调 (NavigateToPose action client 需要)
    rclcpp::spin_some(node);

    // tick 行为树
    BT::NodeStatus status = tree.tickOnce();

    // 安全防护: sentinel_main_tree 有 Repeat(-1), 正常情况下始终 RUNNING
    if (status == BT::NodeStatus::SUCCESS ||
        status == BT::NodeStatus::FAILURE)
    {
      RCLCPP_WARN(node->get_logger(),
        "[MissionExecutor] 行为树返回 %s, 重置并继续",
        (status == BT::NodeStatus::SUCCESS) ? "SUCCESS" : "FAILURE");
      tree.haltTree();
    }

    rate.sleep();
  }

  // ---- 退出清理 ----
  tree.haltTree();
  RCLCPP_INFO(node->get_logger(), "[MissionExecutor] 已退出");
  rclcpp::shutdown();
  return 0;
}
