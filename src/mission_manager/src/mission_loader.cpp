#include "mission_manager/mission_loader.hpp"

#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace mission_manager
{

namespace
{

TaskType parse_task_type(const std::string & value)
{
  if (value == "navigate_only") {
    return TaskType::NavigateOnly;
  }
  if (value == "pick_place_loop") {
    return TaskType::PickPlaceLoop;
  }
  throw std::runtime_error("Unknown task_type: " + value);
}

}  // namespace

std::vector<MissionStep> MissionLoader::load(const std::string & yaml_path) const
{
  YAML::Node root = YAML::LoadFile(yaml_path);
  if (!root["mission"]) {
    throw std::runtime_error("mission key missing in " + yaml_path);
  }

  std::vector<MissionStep> steps;
  for (const auto & item : root["mission"]) {
    MissionStep step;
    step.name = item["name"].as<std::string>();
    step.task_type = parse_task_type(item["task_type"].as<std::string>());

    const auto pose = item["pose"].as<std::vector<double>>();
    if (pose.size() != 3) {
      throw std::runtime_error("pose must contain [x, y, yaw] for step " + step.name);
    }
    step.pose.header.frame_id = "map";
    step.pose.pose.position.x = pose[0];
    step.pose.pose.position.y = pose[1];
    step.pose.pose.orientation.z = std::sin(pose[2] * 0.5);
    step.pose.pose.orientation.w = std::cos(pose[2] * 0.5);

    if (item["secondary_pose"]) {
      const auto secondary_pose = item["secondary_pose"].as<std::vector<double>>();
      if (secondary_pose.size() != 3) {
        throw std::runtime_error("secondary_pose must contain [x, y, yaw] for step " + step.name);
      }
      step.secondary_pose.header.frame_id = "map";
      step.secondary_pose.pose.position.x = secondary_pose[0];
      step.secondary_pose.pose.position.y = secondary_pose[1];
      step.secondary_pose.pose.orientation.z = std::sin(secondary_pose[2] * 0.5);
      step.secondary_pose.pose.orientation.w = std::cos(secondary_pose[2] * 0.5);
    }

    step.nav_retry_limit = item["nav_retry_limit"] ? item["nav_retry_limit"].as<int>() : 1;
    step.nav_timeout_sec = item["nav_timeout_sec"] ? item["nav_timeout_sec"].as<double>() : 20.0;
    step.skip_on_nav_failure =
      item["skip_on_nav_failure"] ? item["skip_on_nav_failure"].as<bool>() : false;
    step.max_success_cycles =
      item["max_success_cycles"] ? item["max_success_cycles"].as<int>() : 1;
    step.max_total_attempts =
      item["max_total_attempts"] ? item["max_total_attempts"].as<int>() : 1;
    step.vision_wait_timeout_sec =
      item["vision_wait_timeout_sec"] ? item["vision_wait_timeout_sec"].as<double>() : 2.0;
    step.total_task_timeout_sec =
      item["total_task_timeout_sec"] ? item["total_task_timeout_sec"].as<double>() : 20.0;
    step.need_vision = item["need_vision"] ? item["need_vision"].as<bool>() : false;
    step.need_arm = item["need_arm"] ? item["need_arm"].as<bool>() : false;

    steps.push_back(step);
  }
  return steps;
}

}  // namespace mission_manager
