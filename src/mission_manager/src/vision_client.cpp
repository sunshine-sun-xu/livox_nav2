#include "mission_manager/vision_client.hpp"

namespace mission_manager
{

VisionClient::VisionClient(const rclcpp::Node::SharedPtr & node)
: node_(node)
{
  client_ = node_->create_client<DetectTarget>("/vision/detect_target");
}

bool VisionClient::available() const
{
  return client_->wait_for_service(std::chrono::seconds(1));
}

VisionClient::DetectTarget::Response::SharedPtr VisionClient::detect(
  const std::string & zone_name, double timeout_sec)
{
  auto request = std::make_shared<DetectTarget::Request>();
  request->zone_name = zone_name;
  request->timeout_sec = timeout_sec;

  if (!available()) {
    RCLCPP_WARN(node_->get_logger(), "Vision service not available");
    return nullptr;
  }

  auto future = client_->async_send_request(request);
  const auto status = future.wait_for(std::chrono::milliseconds(
      static_cast<int>(timeout_sec * 1000.0)));
  if (status != std::future_status::ready) {
    RCLCPP_WARN(node_->get_logger(), "Vision service timed out");
    return nullptr;
  }
  return future.get();
}

}  // namespace mission_manager
