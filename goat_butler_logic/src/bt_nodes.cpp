/**
 * bt_nodes.cpp
 * GoAt Butler Robot — BehaviorTree.CPP v3 custom node implementations.
 */

#include "bt_nodes.hpp"

#include <algorithm>
#include <map>

// ═════════════════════════════════════════════════════════════════════════════
// NavigateTo
// ═════════════════════════════════════════════════════════════════════════════

NavigateTo::NavigateTo(const std::string & name,
                       const BT::NodeConfiguration & config,
                       std::shared_ptr<rclcpp::Node> node)
: BT::StatefulActionNode(name, config), node_(node)
{
  vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);
}

BT::PortsList NavigateTo::providedPorts()
{
  return {
    BT::InputPort<std::string>("goal")  // Named location key from cafe_config.yaml
  };
}

BT::NodeStatus NavigateTo::onStart()
{
  std::string goal_name;
  if (!getInput("goal", goal_name)) {
    RCLCPP_ERROR(node_->get_logger(), "[NavigateTo] Missing 'goal' port.");
    return BT::NodeStatus::FAILURE;
  }

  // Load controller params from blackboard (set by main.cpp from YAML)
  config().blackboard->get("linear_speed",         linear_speed_);
  config().blackboard->get("angular_kp",           angular_kp_);
  config().blackboard->get("goal_tolerance",       goal_tolerance_);
  config().blackboard->get("alignment_threshold",  alignment_threshold_);
  config().blackboard->get("heading_threshold",    heading_threshold_);

  // Look up the target pose from the locations map on the blackboard
  std::map<std::string, Pose2D> locations;
  config().blackboard->get("locations", locations);

  auto it = locations.find(goal_name);
  if (it == locations.end()) {
    RCLCPP_ERROR(node_->get_logger(), "[NavigateTo] Unknown goal: '%s'", goal_name.c_str());
    return BT::NodeStatus::FAILURE;
  }

  goal_ = it->second;
  RCLCPP_INFO(node_->get_logger(), "[NavigateTo] Heading to '%s' (%.2f, %.2f)",
              goal_name.c_str(), goal_.x, goal_.y);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavigateTo::onRunning()
{
  // Read current turtle pose from blackboard (updated by /turtle1/pose subscriber)
  turtlesim::msg::Pose pose;
  config().blackboard->get("current_pose", pose);

  double dx   = goal_.x - pose.x;
  double dy   = goal_.y - pose.y;
  double dist = std::hypot(dx, dy);

  // ── Goal reached ──────────────────────────────────────────────────────────
  if (dist < goal_tolerance_) {
    stop();
    RCLCPP_INFO(node_->get_logger(), "[NavigateTo] Goal reached (dist=%.3f).", dist);
    return BT::NodeStatus::SUCCESS;
  }

  double target_angle = std::atan2(dy, dx);
  double angle_err    = normalizeAngle(target_angle - pose.theta);

  geometry_msgs::msg::Twist cmd;

  // ── Phase 1: ROTATE ONLY until well-aligned ───────────────────────────────
  //    Robot spins in place until |angle_err| < alignment_threshold (~5°)
  //    heading_threshold (~45°) is a coarser cutoff for big corrections
  if (std::abs(angle_err) > alignment_threshold_) {
    cmd.linear.x  = 0.0;                       // NO forward motion
    cmd.angular.z = angular_kp_ * angle_err;   // proportional rotation

  // ── Phase 2: MOVE at constant speed + light heading correction ────────────
  //    Once aligned, drive forward at fixed speed.
  //    Small corrections allowed so it doesn't drift off course.
  } else {
    cmd.linear.x  = linear_speed_;             // constant speed, NOT proportional
    cmd.angular.z = angular_kp_ * angle_err;   // small correction while moving
  }

  vel_pub_->publish(cmd);
  return BT::NodeStatus::RUNNING;
}

void NavigateTo::onHalted()
{
  stop();
  RCLCPP_INFO(node_->get_logger(), "[NavigateTo] Halted — turtle stopped.");
}

void NavigateTo::stop()
{
  vel_pub_->publish(geometry_msgs::msg::Twist{});
}

double NavigateTo::normalizeAngle(double a)
{
  while (a >  M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

// ═════════════════════════════════════════════════════════════════════════════
// WaitForOrder
// ═════════════════════════════════════════════════════════════════════════════

WaitForOrder::WaitForOrder(const std::string & name,
                           const BT::NodeConfiguration & config,
                           std::shared_ptr<rclcpp::Node> node)
: BT::StatefulActionNode(name, config), node_(node) {}

BT::PortsList WaitForOrder::providedPorts()
{
  return {
    BT::OutputPort<std::vector<std::string>>("table_list")
  };
}

BT::NodeStatus WaitForOrder::onStart()
{
  // Clear any stale order from a previous cycle
  config().blackboard->set<std::vector<std::string>>("table_list", {});
  config().blackboard->set<std::string>("skip_table", "");
  config().blackboard->set<bool>("cancel_flag", false);
  config().blackboard->set<bool>("kitchen_ok",  false);
  config().blackboard->set<bool>("table_ok",    false);
  config().blackboard->set<int>("table_index",  0);   // Reset iterator for new order

  RCLCPP_INFO(node_->get_logger(), "[WaitForOrder] Waiting for order on /order ...");
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus WaitForOrder::onRunning()
{
  std::vector<std::string> tables;
  config().blackboard->get("table_list", tables);

  if (!tables.empty()) {
    setOutput("table_list", tables);
    RCLCPP_INFO(node_->get_logger(), "[WaitForOrder] Order received: %zu tables.", tables.size());
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

// ═════════════════════════════════════════════════════════════════════════════
// WaitForConfirmation
// ═════════════════════════════════════════════════════════════════════════════

WaitForConfirmation::WaitForConfirmation(const std::string & name,
                                         const BT::NodeConfiguration & config,
                                         std::shared_ptr<rclcpp::Node> node)
: BT::StatefulActionNode(name, config), node_(node) {}

BT::PortsList WaitForConfirmation::providedPorts()
{
  return {
    BT::InputPort<std::string>("location"),   // e.g. "kitchen", "table1"
    BT::OutputPort<bool>("confirmed")
  };
}

BT::NodeStatus WaitForConfirmation::onStart()
{
  confirmed_ = false;
  getInput("location", location_);
  RCLCPP_INFO(node_->get_logger(),
              "[WaitForConfirmation] Waiting for confirmation at '%s'...",
              location_.c_str());

  // Create a service server that the host calls to confirm robot arrival
  srv_ = node_->create_service<Confirm>(
    "/confirm",
    [this](const std::shared_ptr<Confirm::Request>  req,
                 std::shared_ptr<Confirm::Response> res)
    {
      if (req->location_id == location_) {
        confirmed_  = true;
        res->confirmed = true;
        RCLCPP_INFO(node_->get_logger(),
                    "[WaitForConfirmation] Confirmed at '%s'!", location_.c_str());
      } else {
        res->confirmed = false;  // Wrong location — ignore
      }
    });

  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus WaitForConfirmation::onRunning()
{
  if (confirmed_) {
    setOutput("confirmed", true);
    srv_.reset();  // Server no longer needed
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void WaitForConfirmation::onHalted()
{
  srv_.reset();   // Destroy service server on timeout/halt
  RCLCPP_INFO(node_->get_logger(),
              "[WaitForConfirmation] Halted at '%s' (timeout).", location_.c_str());
}

// ═════════════════════════════════════════════════════════════════════════════
// CheckConfirmed
// ═════════════════════════════════════════════════════════════════════════════

CheckConfirmed::CheckConfirmed(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config) {}

BT::PortsList CheckConfirmed::providedPorts()
{
  return { BT::InputPort<bool>("flag") };
}

BT::NodeStatus CheckConfirmed::tick()
{
  bool flag = false;
  getInput("flag", flag);
  return flag ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ═════════════════════════════════════════════════════════════════════════════
// CheckCancel
// ═════════════════════════════════════════════════════════════════════════════

CheckCancel::CheckCancel(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config) {}

BT::PortsList CheckCancel::providedPorts()
{
  return { BT::InputPort<bool>("flag") };
}

BT::NodeStatus CheckCancel::tick()
{
  bool flag = false;
  getInput("flag", flag);
  if (flag) {
    // Reset immediately so only one navigation step is cancelled
    config().blackboard->set("cancel_flag", false);
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// ═════════════════════════════════════════════════════════════════════════════
// CheckSkipMatch
// ═════════════════════════════════════════════════════════════════════════════

CheckSkipMatch::CheckSkipMatch(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config) {}

BT::PortsList CheckSkipMatch::providedPorts()
{
  return {
    BT::InputPort<std::string>("skip_table"),
    BT::InputPort<std::string>("current_table")
  };
}

BT::NodeStatus CheckSkipMatch::tick()
{
  std::string skip, current;
  getInput("skip_table",    skip);
  getInput("current_table", current);

  if (!skip.empty() && skip == current) {
    // NOTE: We intentionally do NOT clear skip_table here.
    // DeliveryRecovery needs to read it again to distinguish skip vs cancel.
    // skip_table is only cleared by WaitForOrder at the start of each new order.
    RCLCPP_INFO(rclcpp::get_logger("CheckSkipMatch"),
                "Skip match: '%s'", current.c_str());
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// ═════════════════════════════════════════════════════════════════════════════
// CheckIsLastTable
// ═════════════════════════════════════════════════════════════════════════════

CheckIsLastTable::CheckIsLastTable(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config) {}

BT::PortsList CheckIsLastTable::providedPorts()
{
  return { BT::InputPort<bool>("flag") };
}

BT::NodeStatus CheckIsLastTable::tick()
{
  bool flag = false;
  getInput("flag", flag);
  return flag ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ═════════════════════════════════════════════════════════════════════════════
// IterateTables
// ═════════════════════════════════════════════════════════════════════════════

IterateTables::IterateTables(const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config) {}

BT::PortsList IterateTables::providedPorts()
{
  return {
    BT::InputPort<std::vector<std::string>>("table_list"),
    BT::OutputPort<std::string>("current_table"),
    BT::OutputPort<bool>("is_last_table")
  };
}

BT::NodeStatus IterateTables::tick()
{
  std::vector<std::string> tables;
  getInput("table_list", tables);

  if (tables.empty()) {
    return BT::NodeStatus::FAILURE;
  }

  // Read persisted index from blackboard (survives re-ticks of outer loop)
  int index = 0;
  config().blackboard->get("table_index", index);

  if (index >= static_cast<int>(tables.size())) {
    // All tables visited — reset for the next order
    config().blackboard->set("table_index", 0);
    RCLCPP_INFO(rclcpp::get_logger("IterateTables"), "All tables processed.");
    return BT::NodeStatus::FAILURE;
  }

  const std::string & table = tables[static_cast<std::size_t>(index)];
  bool is_last = (index == static_cast<int>(tables.size()) - 1);

  setOutput("current_table", table);
  setOutput("is_last_table", is_last);

  // Advance index on blackboard BEFORE returning so next tick gets the next table
  config().blackboard->set("table_index", index + 1);

  RCLCPP_INFO(rclcpp::get_logger("IterateTables"),
              "→ Table %d/%zu: '%s'%s",
              index + 1, tables.size(), table.c_str(),
              is_last ? " (last)" : "");

  return BT::NodeStatus::SUCCESS;
}


// ═════════════════════════════════════════════════════════════════════════════
// registerButlerNodes — called once in main.cpp
// ═════════════════════════════════════════════════════════════════════════════

void registerButlerNodes(BT::BehaviorTreeFactory & factory,
                         std::shared_ptr<rclcpp::Node> node)
{
  // Nodes that need the ROS2 node handle use a builder lambda
  factory.registerBuilder<NavigateTo>(
    "NavigateTo",
    [node](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<NavigateTo>(name, config, node);
    });

  factory.registerBuilder<WaitForOrder>(
    "WaitForOrder",
    [node](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<WaitForOrder>(name, config, node);
    });

  factory.registerBuilder<WaitForConfirmation>(
    "WaitForConfirmation",
    [node](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<WaitForConfirmation>(name, config, node);
    });

  // IterateTables is a SyncActionNode — no ROS node handle needed
  factory.registerNodeType<IterateTables>("IterateTables");

  // Pure condition nodes — no ROS2 handle needed
  factory.registerNodeType<CheckConfirmed>("CheckConfirmed");
  factory.registerNodeType<CheckCancel>("CheckCancel");
  factory.registerNodeType<CheckSkipMatch>("CheckSkipMatch");
  factory.registerNodeType<CheckIsLastTable>("CheckIsLastTable");
}
