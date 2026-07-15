#pragma once

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mission_manager/srv/pick_target.hpp"
#include "mission_manager/srv/place_target.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mission_manager
{

class ArmClient
{
public:
  using PickTarget = mission_manager::srv::PickTarget;
  using PlaceTarget = mission_manager::srv::PlaceTarget;

  explicit ArmClient(const rclcpp::Node::SharedPtr & node);

  bool available() const;
  PickTarget::Response::SharedPtr pick(
    const geometry_msgs::msg::PoseStamped & target_pose,
    const std::string & target_type);
  PlaceTarget::Response::SharedPtr place(
    const std::string & zone_name,
    const geometry_msgs::msg::PoseStamped & target_pose);

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<PickTarget>::SharedPtr pick_client_;
  rclcpp::Client<PlaceTarget>::SharedPtr place_client_;
};

}  // namespace mission_manager
