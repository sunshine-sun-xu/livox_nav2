#pragma once

#include <memory>
#include <string>

#include "mission_manager/srv/detect_target.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mission_manager
{

class VisionClient
{
public:
  using DetectTarget = mission_manager::srv::DetectTarget;

  explicit VisionClient(const rclcpp::Node::SharedPtr & node);

  bool available() const;
  DetectTarget::Response::SharedPtr detect(const std::string & zone_name, double timeout_sec);

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<DetectTarget>::SharedPtr client_;
};

}  // namespace mission_manager
