#include "mission_manager/mission_manager_node.hpp"

#include <chrono>
#include <utility>

#include "rclcpp/rclcpp.hpp"

namespace mission_manager
{

MissionManagerNode::MissionManagerNode()
: Node("mission_manager_node")
{
  load_config();

  auto self = std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node *) {});
  nav_client_ = std::make_shared<NavClient>(self);
  vision_client_ = std::make_shared<VisionClient>(self);
  arm_client_ = std::make_shared<ArmClient>(self);

  context_.state = MissionState::DispatchStep;
  dispatch_current_step();
}

void MissionManagerNode::load_config()
{
  mission_yaml_path_ = this->declare_parameter<std::string>("mission_yaml", "");
  if (mission_yaml_path_.empty()) {
    throw std::runtime_error("mission_yaml parameter must not be empty");
  }

  MissionLoader loader;
  mission_steps_ = loader.load(mission_yaml_path_);

  RCLCPP_INFO(this->get_logger(), "Loaded %zu mission steps", mission_steps_.size());
}

void MissionManagerNode::dispatch_current_step()
{
  if (context_.current_index >= mission_steps_.size()) {
    context_.state = MissionState::MissionDone;
    RCLCPP_INFO(this->get_logger(), "Mission completed");
    return;
  }

  const auto & step = mission_steps_[context_.current_index];
  context_.state = MissionState::Navigating;
  context_.nav_retry_count = 0;
  context_.success_count = 0;
  context_.attempt_count = 0;

  RCLCPP_INFO(
    this->get_logger(),
    "Dispatch step %zu: %s (%s)",
    context_.current_index,
    step.name.c_str(),
    to_string(step.task_type).c_str());

  auto goal_pose = step.pose;
  goal_pose.header.stamp = this->now();
  nav_client_->send_goal(
    goal_pose,
    [this](bool success, int16_t error_code) {
      handle_nav_result(success, error_code);
    });
}

void MissionManagerNode::handle_nav_result(bool success, int16_t error_code)
{
  auto & step = mission_steps_[context_.current_index];
  if (!success) {
    handle_step_failure(step, "navigation failed with code " + std::to_string(error_code));
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Arrived at step %s", step.name.c_str());
  context_.state = MissionState::Arrived;

  switch (step.task_type) {
    case TaskType::NavigateOnly:
      advance_step();
      break;
    case TaskType::PickPlaceLoop:
      run_pick_place_loop(step);
      advance_step();
      break;
    default:
      handle_step_failure(step, "unsupported task type");
      break;
  }
}

void MissionManagerNode::handle_step_failure(const MissionStep & step, const std::string & reason)
{
  RCLCPP_WARN(
    this->get_logger(),
    "Step %s failed: %s",
    step.name.c_str(),
    reason.c_str());

  if (context_.nav_retry_count < step.nav_retry_limit) {
    ++context_.nav_retry_count;
    RCLCPP_INFO(
      this->get_logger(),
      "Retry navigation for step %s (%d/%d)",
      step.name.c_str(),
      context_.nav_retry_count,
      step.nav_retry_limit);

    auto retry_pose = step.pose;
    retry_pose.header.stamp = this->now();
    nav_client_->send_goal(
      retry_pose,
      [this](bool success, int16_t error_code) {
        handle_nav_result(success, error_code);
      });
    return;
  }

  if (step.skip_on_nav_failure) {
    RCLCPP_WARN(this->get_logger(), "Skip step %s on failure", step.name.c_str());
    advance_step();
    return;
  }

  context_.state = MissionState::Failed;
  RCLCPP_ERROR(this->get_logger(), "Mission failed at step %s", step.name.c_str());
}

void MissionManagerNode::advance_step()
{
  ++context_.current_index;
  context_.state = MissionState::StepDone;
  dispatch_current_step();
}

bool MissionManagerNode::navigate_to_pose(const geometry_msgs::msg::PoseStamped & pose)
{
  auto goal_pose = pose;
  goal_pose.header.stamp = this->now();

  bool nav_done = false;
  bool nav_success = false;
  int16_t nav_error = 0;

  if (!nav_client_->send_goal(
      goal_pose,
      [&nav_done, &nav_success, &nav_error](bool success, int16_t error_code) {
        nav_done = true;
        nav_success = success;
        nav_error = error_code;
      }))
  {
    return false;
  }

  rclcpp::Rate rate(20.0);
  while (rclcpp::ok() && !nav_done) {
    rclcpp::spin_some(this->get_node_base_interface());
    rate.sleep();
  }

  if (!nav_success) {
    RCLCPP_WARN(this->get_logger(), "Loop navigation failed with code %d", nav_error);
  }
  return nav_success;
}

bool MissionManagerNode::run_pick_place_loop(const MissionStep & step)
{
  RCLCPP_INFO(this->get_logger(), "Enter pick-place loop at step %s", step.name.c_str());
  const auto start = this->now();
  context_.success_count = 0;
  context_.attempt_count = 0;

  while (rclcpp::ok()) {
    const double elapsed = (this->now() - start).seconds();
    if (elapsed > step.total_task_timeout_sec) {
      RCLCPP_WARN(this->get_logger(), "Pick-place loop timeout at %s", step.name.c_str());
      return true;
    }
    if (context_.attempt_count >= step.max_total_attempts) {
      RCLCPP_INFO(this->get_logger(), "Pick-place loop max attempts reached at %s", step.name.c_str());
      return true;
    }
    if (context_.success_count >= step.max_success_cycles) {
      RCLCPP_INFO(this->get_logger(), "Pick-place loop target count reached at %s", step.name.c_str());
      return true;
    }

    auto vision_ret = vision_client_->detect(step.name, step.vision_wait_timeout_sec);
    if (!vision_ret || !vision_ret->success || !vision_ret->has_object) {
      RCLCPP_INFO(this->get_logger(), "No object detected at %s, exit pick-place loop", step.name.c_str());
      return true;
    }

    auto pick_ret = arm_client_->pick(vision_ret->target_pose, vision_ret->target_type);
    ++context_.attempt_count;
    if (!pick_ret || !pick_ret->success) {
      RCLCPP_WARN(this->get_logger(), "Pick failed at %s", step.name.c_str());
      continue;
    }

    RCLCPP_INFO(this->get_logger(), "Pick success at %s, navigate to place pose", step.name.c_str());
    if (!navigate_to_pose(step.secondary_pose)) {
      RCLCPP_WARN(this->get_logger(), "Failed to navigate to place pose for %s", step.name.c_str());
      continue;
    }

    auto place_ret = arm_client_->place(step.name, vision_ret->target_pose);
    if (place_ret && place_ret->success) {
      ++context_.success_count;
      RCLCPP_INFO(
        this->get_logger(),
        "Place success for %s (%d/%d)",
        step.name.c_str(),
        context_.success_count,
        step.max_success_cycles);
    } else {
      RCLCPP_WARN(this->get_logger(), "Place failed for %s", step.name.c_str());
    }

    if (context_.success_count >= step.max_success_cycles) {
      return true;
    }

    if (!navigate_to_pose(step.pose)) {
      RCLCPP_WARN(this->get_logger(), "Failed to navigate back to pick pose for %s", step.name.c_str());
      return true;
    }
  }

  return false;
}

}  // namespace mission_manager
