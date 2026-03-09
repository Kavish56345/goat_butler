/**
 * bt_nodes.cpp
 * GoAt Butler Robot — BehaviorTree.CPP v3 custom node implementations.
 *
 * Navigation back-end: Nav2 NavigateToPose action.
 */

#include "bt_nodes.hpp"

#include <algorithm>
#include <map>

// ═════════════════════════════════════════════════════════════════════════════
// NavigateTo  — Nav2 NavigateToPose action client
// ═════════════════════════════════════════════════════════════════════════════

NavigateTo::NavigateTo(const std::string & name,
                       const BT::NodeConfiguration & config,
                       std::shared_ptr<rclcpp::Node> node)
: BT::StatefulActionNode(name, config), node_(node)
{
  nav_client_  = rclcpp_action::create_client<Nav2Goal>(node_, "navigate_to_pose");
  status_pub_  = node_->create_publisher<std_msgs::msg::String>("/butler_status", 10);
}

BT::PortsList NavigateTo::providedPorts()
{
  return {
    BT::InputPort<std::string>("goal")   // Named location key from cafe_config.yaml
  };
}

void NavigateTo::yawToQuaternion(double yaw, double & qz, double & qw)
{
  qz = std::sin(yaw / 2.0);
  qw = std::cos(yaw / 2.0);
}

BT::NodeStatus NavigateTo::onStart()
{
  std::string goal_name;
  if (!getInput("goal", goal_name)) {
    RCLCPP_ERROR(node_->get_logger(), "[NavigateTo] Missing 'goal' port.");
    return BT::NodeStatus::FAILURE;
  }

  // Look up the target pose from the locations map on the blackboard
  std::map<std::string, Pose2D> locations;
  config().blackboard->get("locations", locations);

  auto it = locations.find(goal_name);
  if (it == locations.end()) {
    RCLCPP_ERROR(node_->get_logger(), "[NavigateTo] Unknown goal: '%s'", goal_name.c_str());
    return BT::NodeStatus::FAILURE;
  }

  const Pose2D & goal = it->second;

  // Wait up to 10 s for the Nav2 action server to come up
  if (!nav_client_->wait_for_action_server(std::chrono::seconds(10))) {
    RCLCPP_ERROR(node_->get_logger(),
                 "[NavigateTo] Nav2 /navigate_to_pose action server not available.");
    return BT::NodeStatus::FAILURE;
  }

  // Build the Nav2 goal message
  Nav2Goal::Goal nav_goal;
  nav_goal.pose.header.stamp    = node_->now();
  nav_goal.pose.header.frame_id = "map";
  nav_goal.pose.pose.position.x = goal.x;
  nav_goal.pose.pose.position.y = goal.y;
  nav_goal.pose.pose.position.z = 0.0;

  double qz, qw;
  yawToQuaternion(goal.theta, qz, qw);
  nav_goal.pose.pose.orientation.x = 0.0;
  nav_goal.pose.pose.orientation.y = 0.0;
  nav_goal.pose.pose.orientation.z = qz;
  nav_goal.pose.pose.orientation.w = qw;

  RCLCPP_INFO(node_->get_logger(),
              "[NavigateTo] Sending Nav2 goal → '%s' (%.2f, %.2f, θ=%.2f)",
              goal_name.c_str(), goal.x, goal.y, goal.theta);

  // Publish live status to /butler_status so the GUI log updates
  auto status_msg = std_msgs::msg::String();
  status_msg.data = "Navigating to " + goal_name;
  status_pub_->publish(status_msg);

  goal_sent_    = false;
  result_ready_ = false;
  success_      = false;
  goal_handle_.reset();

  // Result callback — store outcome asynchronously
  auto result_cb = [this](const GoalHandle::WrappedResult & result) {
    result_ready_ = true;
    success_      = (result.code == rclcpp_action::ResultCode::SUCCEEDED);
    if (success_) {
      RCLCPP_INFO(node_->get_logger(), "[NavigateTo] Goal SUCCEEDED.");
    } else {
      RCLCPP_WARN(node_->get_logger(), "[NavigateTo] Goal FAILED (code=%d).",
                  static_cast<int>(result.code));
    }
  };

  rclcpp_action::Client<Nav2Goal>::SendGoalOptions opts;
  opts.result_callback = result_cb;
  opts.goal_response_callback =
    [this](const GoalHandle::SharedPtr & handle) {
      goal_handle_ = handle;
      if (!goal_handle_) {
        RCLCPP_ERROR(node_->get_logger(), "[NavigateTo] Goal rejected by Nav2.");
        result_ready_ = true;
        success_      = false;
      }
    };

  goal_future_ = nav_client_->async_send_goal(nav_goal, opts);
  goal_sent_   = true;

  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavigateTo::onRunning()
{
  // Spin once so callbacks are processed
  rclcpp::spin_some(node_);

  if (result_ready_) {
    goal_handle_.reset();
    return success_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  return BT::NodeStatus::RUNNING;
}

void NavigateTo::onHalted()
{
  if (goal_handle_) {
    RCLCPP_INFO(node_->get_logger(), "[NavigateTo] Halted — cancelling Nav2 goal.");
    nav_client_->async_cancel_goal(goal_handle_);
    goal_handle_.reset();
  }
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
  config().blackboard->set<std::string>("skip_table",  "");
  config().blackboard->set<bool>("cancel_flag", false);
  config().blackboard->set<bool>("kitchen_ok",  false);
  config().blackboard->set<bool>("table_ok",    false);
  config().blackboard->set<bool>("needs_kitchen_return", false);
  config().blackboard->set<int>("table_index",  0);  // Reset iterator for new order

  RCLCPP_INFO(node_->get_logger(), "[WaitForOrder] Waiting for order on /order ...");
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus WaitForOrder::onRunning()
{
  std::vector<std::string> tables;
  config().blackboard->get("table_list", tables);

  if (!tables.empty()) {
    setOutput("table_list", tables);
    RCLCPP_INFO(node_->get_logger(),
                "[WaitForOrder] Order received: %zu tables.", tables.size());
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
: BT::StatefulActionNode(name, config), node_(node)
{
  status_pub_ = node_->create_publisher<std_msgs::msg::String>("/butler_status", 10);
}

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

  // Notify GUI that robot is waiting at this location
  auto smsg = std_msgs::msg::String();
  smsg.data  = "Waiting at " + location_;
  status_pub_->publish(smsg);

  // Create a service server that the host calls to confirm robot arrival
  srv_ = node_->create_service<Confirm>(
    "/confirm",
    [this](const std::shared_ptr<Confirm::Request>  req,
                 std::shared_ptr<Confirm::Response> res)
    {
      if (req->location_id == location_) {
        confirmed_      = true;
        res->confirmed  = true;
        // Notify GUI that confirmation was received
        auto cmsg = std_msgs::msg::String();
        cmsg.data  = "Confirmed at " + location_;
        status_pub_->publish(cmsg);
        RCLCPP_INFO(node_->get_logger(),
                    "[WaitForConfirmation] Confirmed at '%s'!", location_.c_str());
      } else {
        res->confirmed = false;
      }
    });

  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus WaitForConfirmation::onRunning()
{
  if (confirmed_) {
    setOutput("confirmed", true);
    srv_.reset();
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void WaitForConfirmation::onHalted()
{
  srv_.reset();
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
    config().blackboard->set("cancel_flag", false);  // Reset after read
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// ═════════════════════════════════════════════════════════════════════════════
// WasCancelRequested
// ═════════════════════════════════════════════════════════════════════════════

WasCancelRequested::WasCancelRequested(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config) {}

BT::PortsList WasCancelRequested::providedPorts()
{
  return { BT::InputPort<bool>("flag") };
}

BT::NodeStatus WasCancelRequested::tick()
{
  bool flag = false;
  getInput("flag", flag);
  return flag ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ═════════════════════════════════════════════════════════════════════════════
// SetFlag
// ═════════════════════════════════════════════════════════════════════════════

SetFlag::SetFlag(const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config) {}

BT::PortsList SetFlag::providedPorts()
{
  return {
    BT::InputPort<std::string>("field"),
    BT::InputPort<bool>("value")
  };
}

BT::NodeStatus SetFlag::tick()
{
  std::string field;
  bool value;
  if (!getInput("field", field) || !getInput("value", value)) {
    return BT::NodeStatus::FAILURE;
  }
  config().blackboard->set(field, value);
  return BT::NodeStatus::SUCCESS;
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
    // Intentionally NOT clearing skip_table here.
    // DeliveryRecovery needs to read it again to distinguish skip vs cancel.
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

  int index = 0;
  config().blackboard->get("table_index", index);

  if (index >= static_cast<int>(tables.size())) {
    config().blackboard->set("table_index", 0);
    RCLCPP_INFO(rclcpp::get_logger("IterateTables"), "All tables processed.");
    return BT::NodeStatus::FAILURE;
  }

  const std::string & table = tables[static_cast<std::size_t>(index)];
  bool is_last = (index == static_cast<int>(tables.size()) - 1);

  setOutput("current_table", table);
  setOutput("is_last_table", is_last);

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

  factory.registerNodeType<IterateTables>("IterateTables");

  factory.registerNodeType<CheckConfirmed>("CheckConfirmed");
  factory.registerNodeType<CheckCancel>("CheckCancel");
  factory.registerNodeType<WasCancelRequested>("WasCancelRequested");
  factory.registerNodeType<SetFlag>("SetFlag");
  factory.registerNodeType<CheckSkipMatch>("CheckSkipMatch");
  factory.registerNodeType<CheckIsLastTable>("CheckIsLastTable");
}
