/**
 * bt_nodes.hpp
 * GoAt Butler Robot — BehaviorTree.CPP v3 custom node declarations.
 *
 * Navigation back-end: Nav2 NavigateToPose action (replaces TurtleSim P-controller).
 *
 * All nodes share a single rclcpp::Node for ROS2 communication.
 * The node pointer is injected at construction via NodeConfiguration.
 *
 * Blackboard keys (written/read by these nodes):
 *   "table_list"             : std::vector<std::string>
 *   "skip_table"             : std::string  (empty = no skip pending)
 *   "cancel_flag"            : bool
 *   "kitchen_ok"             : bool
 *   "table_ok"               : bool
 *   "current_table"          : std::string
 *   "is_last_table"          : bool
 *   "confirmation_timeout_ms": int
 *   "locations"              : std::map<std::string, Pose2D>
 */

#pragma once

#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include <chrono>
#include <map>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/empty.hpp"
#include "goat_butler_interfaces/srv/confirm.hpp"

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/decorators/timeout_node.h"

// ─────────────────────────────────────────────────────────────────────────────
// Helper: 2D pose struct stored on the blackboard for each named location.
// theta is the desired final heading (radians) at the destination.
// ─────────────────────────────────────────────────────────────────────────────
struct Pose2D {
  double x{0.0};
  double y{0.0};
  double theta{0.0};   // yaw in radians → converted to quaternion for Nav2
};

// ─────────────────────────────────────────────────────────────────────────────
// NavigateTo
//
// Sends a NavigateToPose goal to Nav2 and waits asynchronously until
// Nav2 reports SUCCESS or ABORTED/CANCELLED.
//
// States:
//   onStart()   — build and send goal to /navigate_to_pose action server
//   onRunning() — poll rclcpp_action result handle; cancel goal on halt
//   onHalted()  — cancel goal if still in-flight
// ─────────────────────────────────────────────────────────────────────────────
class NavigateTo : public BT::StatefulActionNode
{
public:
  using Nav2Goal = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Nav2Goal>;

  NavigateTo(const std::string & name,
             const BT::NodeConfiguration & config,
             std::shared_ptr<rclcpp::Node> node);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart()   override;
  BT::NodeStatus onRunning() override;
  void           onHalted()  override;

private:
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp_action::Client<Nav2Goal>::SharedPtr nav_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  std::shared_future<GoalHandle::SharedPtr>  goal_future_;
  GoalHandle::SharedPtr                      goal_handle_;

  bool goal_sent_{false};   // true after send_goal_async returned
  bool result_ready_{false};
  bool success_{false};

  // Convert yaw angle to quaternion (z, w components for 2D rotation)
  static void yawToQuaternion(double yaw, double & qz, double & qw);
};

// ─────────────────────────────────────────────────────────────────────────────
// WaitForOrder
// Blocks until the blackboard's "table_list" is populated by the /order
// subscriber in main.cpp. Returns SUCCESS on first non-empty list.
// ─────────────────────────────────────────────────────────────────────────────
class WaitForOrder : public BT::StatefulActionNode
{
public:
  WaitForOrder(const std::string & name,
               const BT::NodeConfiguration & config,
               std::shared_ptr<rclcpp::Node> node);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart()   override;
  BT::NodeStatus onRunning() override;
  void           onHalted()  override {}

private:
  std::shared_ptr<rclcpp::Node> node_;
};

// ─────────────────────────────────────────────────────────────────────────────
// WaitForConfirmation
// Creates a ROS2 service server for goat_butler_interfaces/Confirm.
// Blocks (RUNNING) until the host calls the service for the specified location.
// On success, writes true to the "confirmed" output port.
// onHalted() destroys the server so it doesn't linger.
// ─────────────────────────────────────────────────────────────────────────────
class WaitForConfirmation : public BT::StatefulActionNode
{
public:
  WaitForConfirmation(const std::string & name,
                      const BT::NodeConfiguration & config,
                      std::shared_ptr<rclcpp::Node> node);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart()   override;
  BT::NodeStatus onRunning() override;
  void           onHalted()  override;

private:
  using Confirm = goat_butler_interfaces::srv::Confirm;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<Confirm>::SharedPtr srv_;
  bool        confirmed_{false};
  std::string location_;
};

// ─────────────────────────────────────────────────────────────────────────────
// CheckConfirmed — returns SUCCESS if boolean port "flag" is true.
// ─────────────────────────────────────────────────────────────────────────────
class CheckConfirmed : public BT::ConditionNode
{
public:
  CheckConfirmed(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// ─────────────────────────────────────────────────────────────────────────────
// CheckCancel — returns SUCCESS when cancel_flag is true (resets flag after read).
// ─────────────────────────────────────────────────────────────────────────────
class CheckCancel : public BT::ConditionNode
{
public:
  CheckCancel(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// ─────────────────────────────────────────────────────────────────────────────
// WasCancelRequested — returns SUCCESS if cancel_flag is true (does NOT reset).
// ─────────────────────────────────────────────────────────────────────────────
class WasCancelRequested : public BT::ConditionNode
{
public:
  WasCancelRequested(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// ─────────────────────────────────────────────────────────────────────────────
// SetFlag — sets a boolean blackboard key to a specific value.
// ─────────────────────────────────────────────────────────────────────────────
class SetFlag : public BT::SyncActionNode
{
public:
  SetFlag(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// ─────────────────────────────────────────────────────────────────────────────
// CheckSkipMatch — returns SUCCESS if skip_table == current_table.
// ─────────────────────────────────────────────────────────────────────────────
class CheckSkipMatch : public BT::ConditionNode
{
public:
  CheckSkipMatch(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// ─────────────────────────────────────────────────────────────────────────────
// CheckIsLastTable — returns SUCCESS if is_last_table flag is true.
// ─────────────────────────────────────────────────────────────────────────────
class CheckIsLastTable : public BT::ConditionNode
{
public:
  CheckIsLastTable(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// ─────────────────────────────────────────────────────────────────────────────
// IterateTables
// Synchronous node — advances through table_list one table per tick.
// The current index ("table_index") is stored on the blackboard so it
// survives across KeepRunningUntilFailure re-ticks.
// Returns SUCCESS with {current_table} set, or FAILURE when all tables done.
// WaitForOrder resets "table_index" to 0 at the start of each new order.
// ─────────────────────────────────────────────────────────────────────────────
class IterateTables : public BT::SyncActionNode
{
public:
  IterateTables(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// ─────────────────────────────────────────────────────────────────────────────
// Registration helper — call this in main.cpp
// ─────────────────────────────────────────────────────────────────────────────
void registerButlerNodes(BT::BehaviorTreeFactory & factory,
                         std::shared_ptr<rclcpp::Node> node);
