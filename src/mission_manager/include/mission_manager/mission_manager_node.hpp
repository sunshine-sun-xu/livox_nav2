#pragma once

#include <memory>
#include <vector>

#include "mission_manager/arm_client.hpp"
#include "mission_manager/mission_loader.hpp"
#include "mission_manager/mission_types.hpp"
#include "mission_manager/nav_client.hpp"
#include "mission_manager/vision_client.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mission_manager
{

class MissionManagerNode : public rclcpp::Node
{
public:
  MissionManagerNode();

private:
  void load_config();
  void dispatch_current_step();
  void handle_nav_result(bool success, int16_t error_code);
  void handle_step_failure(const MissionStep & step, const std::string & reason);
  void advance_step();
  bool run_pick_place_loop(const MissionStep & step);
  bool navigate_to_pose(const geometry_msgs::msg::PoseStamped & pose);

  std::string mission_yaml_path_;
  std::vector<MissionStep> mission_steps_;
  MissionContext context_;
  std::shared_ptr<NavClient> nav_client_;
  std::shared_ptr<VisionClient> vision_client_;
  std::shared_ptr<ArmClient> arm_client_;
};

}  // namespace mission_manager
