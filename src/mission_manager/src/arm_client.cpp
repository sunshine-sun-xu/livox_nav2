#include "mission_manager/arm_client.hpp"

namespace mission_manager
{

ArmClient::ArmClient(const rclcpp::Node::SharedPtr & node)
: node_(node)
{
  pick_client_ = node_->create_client<PickTarget>("/arm/pick");
  place_client_ = node_->create_client<PlaceTarget>("/arm/place");
}

bool ArmClient::available() const
{
  return pick_client_->wait_for_service(std::chrono::seconds(1)) &&
         place_client_->wait_for_service(std::chrono::seconds(1));
}

ArmClient::PickTarget::Response::SharedPtr ArmClient::pick(
  const geometry_msgs::msg::PoseStamped & target_pose, const std::string & target_type)
{
  auto request = std::make_shared<PickTarget::Request>();
  request->target_pose = target_pose;
  request->target_type = target_type;

  if (!pick_client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_WARN(node_->get_logger(), "Pick service not available");
    return nullptr;
  }

  auto future = pick_client_->async_send_request(request);
  return future.get();
}

ArmClient::PlaceTarget::Response::SharedPtr ArmClient::place(
  const std::string & zone_name, const geometry_msgs::msg::PoseStamped & target_pose)
{
  auto request = std::make_shared<PlaceTarget::Request>();
  request->zone_name = zone_name;
  request->target_pose = target_pose;

  if (!place_client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_WARN(node_->get_logger(), "Place service not available");
    return nullptr;
  }

  auto future = place_client_->async_send_request(request);
  return future.get();
}

}  // namespace mission_manager
