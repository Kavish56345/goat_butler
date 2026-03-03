/**
 * main.cpp
 * GoAt Butler Robot — ROS2 node entry point.
 *
 * Responsibilities:
 *   1. Load cafe_config.yaml → populate blackboard with locations + controller params
 *   2. Subscribe /turtle1/pose  → update blackboard "current_pose"
 *   3. Subscribe /order          → update blackboard "table_list"
 *   4. Subscribe /skip           → update blackboard "skip_table"
 *   5. Subscribe /cancel         → update blackboard "cancel_flag"
 *   6. Register all custom BT nodes
 *   7. Load behavior_trees/butler_tree.xml and tick at 50 ms
 */

#include <memory>
#include <string>
#include <map>
#include <vector>
#include <filesystem>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/empty.hpp"
#include "turtlesim/msg/pose.hpp"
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
    RCLCPP_INFO(node->get_logger(), "  Loaded location '%s': (%.2f, %.2f)",
                kv.first.as<std::string>().c_str(), p.x, p.y);
  }
  bb->set("locations", locations);

  // ── Controller params ─────────────────────────────────────────────────────
  auto ctrl = cfg["controller"];
  bb->set("linear_speed",        ctrl["linear_speed"].as<double>(0.8));
  bb->set("angular_kp",          ctrl["angular_kp"].as<double>(3.5));
  bb->set("goal_tolerance",      ctrl["goal_tolerance"].as<double>(0.40));
  bb->set("alignment_threshold", ctrl["alignment_threshold"].as<double>(0.087));
  bb->set("heading_threshold",   ctrl["heading_threshold"].as<double>(0.785));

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

  RCLCPP_INFO(node->get_logger(), "GoAt Butler Node starting...");

  // ── Blackboard ────────────────────────────────────────────────────────────
  auto bb = BT::Blackboard::create();

  // Initialise all blackboard variables to safe defaults
  bb->set<std::vector<std::string>>("table_list",  {});
  bb->set<std::string>("skip_table",               "");
  bb->set<bool>("cancel_flag",                     false);
  bb->set<bool>("kitchen_ok",                      false);
  bb->set<bool>("table_ok",                        false);
  bb->set<std::string>("current_table",            "");
  bb->set<bool>("is_last_table",                   false);
  bb->set<int>("table_index",                      0);    // IterateTables index
  bb->set<turtlesim::msg::Pose>("current_pose",    turtlesim::msg::Pose{});

  // ── Load YAML config ──────────────────────────────────────────────────────
  // Resolve path relative to the installed share directory
  std::string pkg_share  = ament_index_cpp::get_package_share_directory("goat_butler_logic");
  std::string yaml_path  = pkg_share + "/config/cafe_config.yaml";
  loadConfig(yaml_path, bb, node);

  // ── ROS2 Subscribers ──────────────────────────────────────────────────────

  // /turtle1/pose → blackboard "current_pose"
  auto pose_sub = node->create_subscription<turtlesim::msg::Pose>(
    "/turtle1/pose", 10,
    [&bb](const turtlesim::msg::Pose::SharedPtr msg) {
      bb->set("current_pose", *msg);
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

  // /skip → blackboard "skip_table" (table name to skip)
  auto skip_sub = node->create_subscription<std_msgs::msg::String>(
    "/skip", 10,
    [&bb, node](const std_msgs::msg::String::SharedPtr msg) {
      bb->set<std::string>("skip_table", msg->data);
      RCLCPP_INFO(node->get_logger(), "[/skip] Skip requested for: '%s'", msg->data.c_str());
    });

  // /cancel → blackboard "cancel_flag" (emergency cancel via standalone topic)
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

  // ── Logger (prints tree status to console) ────────────────────────────────
  BT::StdCoutLogger logger(tree);

  RCLCPP_INFO(node->get_logger(),
              "BT loaded. Ticking at 50ms. Publish /order to begin.");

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
