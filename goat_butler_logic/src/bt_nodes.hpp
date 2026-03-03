/**
 * bt_nodes.hpp
 * GoAt Butler Robot — BehaviorTree.CPP v3 custom node declarations.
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
 *   "current_pose"           : turtlesim::msg::Pose  (written by main.cpp)
 *   "locations"              : std::map<std::string, geometry_msgs::msg::Pose2D>
 */

#pragma once

#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "turtlesim/msg/pose.hpp"
#include "std_msgs/msg/empty.hpp"
#include "goat_butler_interfaces/srv/confirm.hpp"

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/decorators/timeout_node.h"

// ─────────────────────────────────────────────────────────────────────────────
// Helper: Pose2D-like struct stored on the blackboard for each named location
// ─────────────────────────────────────────────────────────────────────────────
struct Pose2D {
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};

// ─────────────────────────────────────────────────────────────────────────────
// NavigateTo
// Drives the turtle to a named location (looked up from blackboard "locations").
// Two-phase P-controller: rotate-first if |heading_err| > heading_threshold,
// then translate+steer simultaneously.
// ─────────────────────────────────────────────────────────────────────────────
class NavigateTo : public BT::StatefulActionNode
{
public:
  NavigateTo(const std::string & name,
             const BT::NodeConfiguration & config,
             std::shared_ptr<rclcpp::Node> node);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart()   override;
  BT::NodeStatus onRunning() override;
  void           onHalted()  override;

private:
  void stop();
  static double normalizeAngle(double a);

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;

  Pose2D goal_;                       // target location loaded in onStart()
  double linear_speed_{0.8};          // fixed forward speed (Phase 2)
  double angular_kp_{3.5};
  double goal_tolerance_{0.40};
  double alignment_threshold_{0.087}; // ~5° — must face goal before moving
  double heading_threshold_{0.785};   // ~45° — above this: rotate only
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
  rclcpp::Service<Confirm>::SharedPtr srv_;
  bool confirmed_{false};
  std::string location_;
};

// ─────────────────────────────────────────────────────────────────────────────
// CheckConfirmed
// Simple condition: returns SUCCESS if the boolean port "flag" is true.
// ─────────────────────────────────────────────────────────────────────────────
class CheckConfirmed : public BT::ConditionNode
{
public:
  CheckConfirmed(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// ─────────────────────────────────────────────────────────────────────────────
// CheckCancel
// Returns SUCCESS (causing Inverter to fail the ReactiveSequence) when
// the cancel_flag blackboard variable is true. Resets the flag after read.
// ─────────────────────────────────────────────────────────────────────────────
class CheckCancel : public BT::ConditionNode
{
public:
  CheckCancel(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// ─────────────────────────────────────────────────────────────────────────────
// CheckSkipMatch
// Returns SUCCESS if skip_table == current_table (triggering the Inverter
// to halt NavigateTo). Clears skip_table after matching.
// ─────────────────────────────────────────────────────────────────────────────
class CheckSkipMatch : public BT::ConditionNode
{
public:
  CheckSkipMatch(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// ─────────────────────────────────────────────────────────────────────────────
// CheckIsLastTable
// Returns SUCCESS if the "flag" (is_last_table) blackboard variable is true.
// Used in TableGate to decide whether to go back to kitchen on timeout.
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
// Returns SUCCESS with {current_table} set, or FAILURE when all tables
// have been visited (which breaks the KeepRunningUntilFailure loop).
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
