#pragma once

#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"

namespace mission_manager
{

enum class TaskType
{
  NavigateOnly,
  PickPlaceLoop
};

enum class MissionState
{
  Idle,
  DispatchStep,
  Navigating,
  Arrived,
  WaitVision,
  ExecutePick,
  ExecutePlace,
  EvaluateLoop,
  StepDone,
  MissionDone,
  Failed
};

struct MissionStep
{
  std::string name;
  TaskType task_type{TaskType::NavigateOnly};
  geometry_msgs::msg::PoseStamped pose;
  geometry_msgs::msg::PoseStamped secondary_pose;

  int nav_retry_limit{1};
  double nav_timeout_sec{20.0};
  bool skip_on_nav_failure{false};

  int max_success_cycles{1};
  int max_total_attempts{1};
  double vision_wait_timeout_sec{2.0};
  double total_task_timeout_sec{20.0};

  bool need_vision{false};
  bool need_arm{false};
};

struct MissionContext
{
  size_t current_index{0};
  MissionState state{MissionState::Idle};
  int nav_retry_count{0};
  int success_count{0};
  int attempt_count{0};
};

inline std::string to_string(TaskType task_type)
{
  switch (task_type) {
    case TaskType::NavigateOnly:
      return "navigate_only";
    case TaskType::PickPlaceLoop:
      return "pick_place_loop";
    default:
      return "unknown";
  }
}

}  // namespace mission_manager
