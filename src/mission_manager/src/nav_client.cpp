#include "mission_manager/nav_client.hpp"

namespace mission_manager
{

NavClient::NavClient(const rclcpp::Node::SharedPtr & node)
: node_(node)
{
  client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
}

bool NavClient::server_ready() const
{
  return client_->wait_for_action_server(std::chrono::seconds(1));
}

bool NavClient::send_goal(const geometry_msgs::msg::PoseStamped & pose, ResultCallback callback)
{
  if (!server_ready()) {
    RCLCPP_ERROR(node_->get_logger(), "navigate_to_pose action server not available");
    return false;
  }

  NavigateToPose::Goal goal;
  goal.pose = pose;

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback =
    [this](GoalHandleNavigateToPose::SharedPtr goal_handle) {
      active_goal_ = goal_handle;
    };
  options.result_callback =
    [callback](const GoalHandleNavigateToPose::WrappedResult & result) {
      callback(result.code == rclcpp_action::ResultCode::SUCCEEDED, static_cast<int16_t>(result.code));
    };

  client_->async_send_goal(goal, options);
  return true;
}

bool NavClient::cancel_goal()
{
  if (!active_goal_) {
    return false;
  }
  client_->async_cancel_goal(active_goal_);
  return true;
}

}  // namespace mission_manager
