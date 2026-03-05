/**
 * main.cpp
 * GoAt Butler Robot — ROS2 node entry point.
 *
 * Navigation back-end: Nav2 NavigateToPose action (replaces TurtleSim).
 *
 * Responsibilities:
 *   1. Load cafe_config.yaml → populate blackboard with locations
 *   2. Subscribe /odom  → (optional telemetry, not used for navigation)
 *   3. Subscribe /order → update blackboard "table_list"
 *   4. Subscribe /skip  → update blackboard "skip_table"
 *   5. Subscribe /cancel → update blackboard "cancel_flag"
 *   6. Register all custom BT nodes
 *   7. Load behavior_trees/butler_tree.xml and tick at 50 ms
 *
 * Navigation is handled entirely by Nav2 via the NavigateToPose action.
 * No pose feedback is needed in main.cpp any more.
 */

#include <memory>
#include <string>
#include <map>
#include <vector>
#include <filesystem>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/empty.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "goat_butler_interfaces/msg/order.hpp"

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/loggers/bt_cout_logger.h"

#include "yaml-cpp/yaml.h"
#include "ament_index_cpp/get_package_share_directory.hpp"

#include "bt_nodes.hpp"

// ─────────────────────────────────────────────────────────────────────────────
// Load cafe_config.yaml and populate the blackboard
// ─────────────────────────────────────────────────────────────────────────────
static void loadConfig(const std::string & yaml_path,
                       BT::Blackboard::Ptr  bb,
                       std::shared_ptr<rclcpp::Node> node)
{
  YAML::Node cfg = YAML::LoadFile(yaml_path);

  // ── Locations ─────────────────────────────────────────────────────────────
  std::map<std::string, Pose2D> locations;
  for (auto kv : cfg["locations"]) {
    Pose2D p;
    p.x     = kv.second["x"].as<double>();
    p.y     = kv.second["y"].as<double>();
    p.theta = kv.second["theta"].as<double>(0.0);
    locations[kv.first.as<std::string>()] = p;
    RCLCPP_INFO(node->get_logger(),
                "  Loaded location '%s': (%.2f, %.2f, θ=%.2f)",
                kv.first.as<std::string>().c_str(), p.x, p.y, p.theta);
  }
  bb->set("locations", locations);

  // ── Timeouts ──────────────────────────────────────────────────────────────
  bb->set("confirmation_timeout_ms",
          cfg["timeouts"]["confirmation_ms"].as<unsigned int>(5000));

  RCLCPP_INFO(node->get_logger(), "Config loaded from: %s", yaml_path.c_str());
}

// ─────────────────────────────────────────────────────────────────────────────
// main
// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("butler_node");

  RCLCPP_INFO(node->get_logger(), "GoAt Butler Node starting (Nav2 back-end)...");

  // ── Blackboard ────────────────────────────────────────────────────────────
  auto bb = BT::Blackboard::create();

  bb->set<std::vector<std::string>>("table_list",   {});
  bb->set<std::string>("skip_table",                "");
  bb->set<bool>("cancel_flag",                      false);
  bb->set<bool>("kitchen_ok",                       false);
  bb->set<bool>("table_ok",                         false);
  bb->set<std::string>("current_table",             "");
  bb->set<bool>("is_last_table",                    false);
  bb->set<int>("table_index",                       0);

  // ── Load YAML config ──────────────────────────────────────────────────────
  std::string pkg_share = ament_index_cpp::get_package_share_directory("goat_butler_logic");
  std::string yaml_path = pkg_share + "/config/cafe_config.yaml";
  loadConfig(yaml_path, bb, node);

  // ── ROS2 Subscribers ──────────────────────────────────────────────────────

  // /odom → kept for future telemetry / monitoring (not used by BT nodes)
  auto odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", 10,
    [&node](const nav_msgs::msg::Odometry::SharedPtr msg) {
      // Pose available here if needed by future BT nodes
      (void)msg;
    });

  // /order → blackboard "table_list"
  auto order_sub = node->create_subscription<goat_butler_interfaces::msg::Order>(
    "/order", 10,
    [&bb, node](const goat_butler_interfaces::msg::Order::SharedPtr msg) {
      if (msg->status == "new") {
        std::vector<std::string> tables(msg->table_ids.begin(), msg->table_ids.end());
        bb->set("table_list", tables);
        RCLCPP_INFO(node->get_logger(),
                    "[/order] New order received: %zu tables.", tables.size());
      } else if (msg->status == "cancel") {
        bb->set<bool>("cancel_flag", true);
        RCLCPP_INFO(node->get_logger(), "[/order] Cancel received.");
      }
    });

  // /skip → blackboard "skip_table"
  auto skip_sub = node->create_subscription<std_msgs::msg::String>(
    "/skip", 10,
    [&bb, node](const std_msgs::msg::String::SharedPtr msg) {
      bb->set<std::string>("skip_table", msg->data);
      RCLCPP_INFO(node->get_logger(),
                  "[/skip] Skip requested for: '%s'", msg->data.c_str());
    });

  // /cancel → blackboard "cancel_flag"
  auto cancel_sub = node->create_subscription<std_msgs::msg::Empty>(
    "/cancel", 10,
    [&bb, node](const std_msgs::msg::Empty::SharedPtr) {
      bb->set<bool>("cancel_flag", true);
      RCLCPP_INFO(node->get_logger(), "[/cancel] Cancel signal received.");
    });

  // ── Behavior Tree Factory ─────────────────────────────────────────────────
  BT::BehaviorTreeFactory factory;
  registerButlerNodes(factory, node);

  // ── Load XML ──────────────────────────────────────────────────────────────
  std::string xml_path = pkg_share + "/behavior_trees/butler_tree.xml";
  auto tree = factory.createTreeFromFile(xml_path, bb);

  BT::StdCoutLogger logger(tree);

  RCLCPP_INFO(node->get_logger(),
              "BT loaded. Ticking at 50ms. Publish /order to begin.");
  RCLCPP_INFO(node->get_logger(),
              "Navigation: Nav2 NavigateToPose action on /navigate_to_pose");

  // ── Main loop: spin ROS2 + tick BT ───────────────────────────────────────
  rclcpp::Rate rate(20);  // 20 Hz = 50ms tick
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);
    tree.tickRoot();
    rate.sleep();
  }

  rclcpp::shutdown();
  return 0;
}
