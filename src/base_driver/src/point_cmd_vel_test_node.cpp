#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class PointCmdVelTestNode : public rclcpp::Node
{
public:
  PointCmdVelTestNode()
  : Node("point_cmd_vel_test_node")
  {
    global_frame_ = this->declare_parameter<std::string>("global_frame", "map");
    robot_base_frame_ = this->declare_parameter<std::string>("robot_base_frame", "body");
    goal_topic_ = this->declare_parameter<std::string>("goal_topic", "/clicked_point");
    cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", 20.0);
    linear_kp_ = this->declare_parameter<double>("linear_kp", 0.6);
    angular_kp_ = this->declare_parameter<double>("angular_kp", 1.8);
    max_linear_speed_ = this->declare_parameter<double>("max_linear_speed", 0.20);
    max_angular_speed_ = this->declare_parameter<double>("max_angular_speed", 1.0);
    goal_tolerance_ = this->declare_parameter<double>("goal_tolerance", 0.10);
    heading_tolerance_ = this->declare_parameter<double>("heading_tolerance", 0.25);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
      goal_topic_,
      rclcpp::QoS(rclcpp::KeepLast(10)),
      std::bind(&PointCmdVelTestNode::goal_callback, this, std::placeholders::_1));

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);

    const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&PointCmdVelTestNode::control_loop, this));

    RCLCPP_INFO(
      this->get_logger(),
      "point_cmd_vel_test_node started: goal_topic=%s cmd_vel_topic=%s global_frame=%s robot_base_frame=%s",
      goal_topic_.c_str(),
      cmd_vel_topic_.c_str(),
      global_frame_.c_str(),
      robot_base_frame_.c_str());
  }

private:
  static double normalize_angle(double angle)
  {
    while (angle > M_PI) {
      angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI) {
      angle += 2.0 * M_PI;
    }
    return angle;
  }

  void goal_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    goal_ = *msg;
    has_goal_ = true;
    RCLCPP_INFO(
      this->get_logger(),
      "Received goal point: frame=%s x=%.3f y=%.3f",
      goal_.header.frame_id.c_str(),
      goal_.point.x,
      goal_.point.y);
  }

  bool lookup_robot_pose(double & x, double & y, double & yaw)
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(
        global_frame_,
        robot_base_frame_,
        tf2::TimePointZero,
        tf2::durationFromSec(0.1));

      x = tf.transform.translation.x;
      y = tf.transform.translation.y;

      tf2::Quaternion q(
        tf.transform.rotation.x,
        tf.transform.rotation.y,
        tf.transform.rotation.z,
        tf.transform.rotation.w);
      double roll = 0.0;
      double pitch = 0.0;
      tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Failed to lookup transform %s -> %s: %s",
        global_frame_.c_str(),
        robot_base_frame_.c_str(),
        ex.what());
      return false;
    }
  }

  void publish_zero()
  {
    geometry_msgs::msg::Twist cmd;
    cmd_pub_->publish(cmd);
  }

  void control_loop()
  {
    if (!has_goal_) {
      publish_zero();
      return;
    }

    if (goal_.header.frame_id != global_frame_) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Goal frame '%s' does not match control frame '%s'",
        goal_.header.frame_id.c_str(),
        global_frame_.c_str());
      publish_zero();
      return;
    }

    double robot_x = 0.0;
    double robot_y = 0.0;
    double robot_yaw = 0.0;
    if (!lookup_robot_pose(robot_x, robot_y, robot_yaw)) {
      publish_zero();
      return;
    }

    const double dx = goal_.point.x - robot_x;
    const double dy = goal_.point.y - robot_y;
    const double distance = std::hypot(dx, dy);
    const double target_yaw = std::atan2(dy, dx);
    const double yaw_error = normalize_angle(target_yaw - robot_yaw);

    geometry_msgs::msg::Twist cmd;

    if (distance < goal_tolerance_) {
      has_goal_ = false;
      cmd_pub_->publish(cmd);
      RCLCPP_INFO(this->get_logger(), "Reached goal point, stopping.");
      return;
    }

    if (std::abs(yaw_error) > heading_tolerance_) {
      cmd.angular.z = std::clamp(angular_kp_ * yaw_error, -max_angular_speed_, max_angular_speed_);
    } else {
      cmd.linear.x = std::clamp(linear_kp_ * distance, 0.0, max_linear_speed_);
      cmd.angular.z = std::clamp(angular_kp_ * yaw_error, -max_angular_speed_, max_angular_speed_);
    }

    cmd_pub_->publish(cmd);
  }

  bool has_goal_{false};
  double control_rate_hz_{20.0};
  double linear_kp_{0.6};
  double angular_kp_{1.8};
  double max_linear_speed_{0.20};
  double max_angular_speed_{1.0};
  double goal_tolerance_{0.10};
  double heading_tolerance_{0.25};
  std::string global_frame_;
  std::string robot_base_frame_;
  std::string goal_topic_;
  std::string cmd_vel_topic_;
  geometry_msgs::msg::PointStamped goal_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PointCmdVelTestNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

