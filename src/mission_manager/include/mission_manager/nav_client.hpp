#pragma once

#include <functional>
#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace mission_manager
{

class NavClient
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using ResultCallback = std::function<void(bool, int16_t)>;

  explicit NavClient(const rclcpp::Node::SharedPtr & node);

  bool send_goal(const geometry_msgs::msg::PoseStamped & pose, ResultCallback callback);
  bool cancel_goal();
  bool server_ready() const;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  GoalHandleNavigateToPose::SharedPtr active_goal_;
};

}  // namespace mission_manager
