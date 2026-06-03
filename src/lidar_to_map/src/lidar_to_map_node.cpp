#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/exceptions.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class LidarToMapNode : public rclcpp::Node
{
public:
  LidarToMapNode()
  : Node("lidar_to_map_node")
  {
    input_topic_ = this->declare_parameter<std::string>("input_topic", "/fastlio2/world_cloud");
    output_topic_ = this->declare_parameter<std::string>("output_topic", "/map");
    target_frame_ = this->declare_parameter<std::string>("target_frame", "lidar");
    map_resolution_ = this->declare_parameter<double>("map_resolution", 0.05);
    map_width_ = this->declare_parameter<int>("map_width", 500);
    map_height_ = this->declare_parameter<int>("map_height", 500);
    min_z_ = this->declare_parameter<double>("min_z", -std::numeric_limits<double>::infinity());
    max_z_ = this->declare_parameter<double>("max_z", std::numeric_limits<double>::infinity());
    occupied_value_ = this->declare_parameter<int>("occupied_value", 100);
    free_value_ = this->declare_parameter<int>("free_value", 0);
    unknown_value_ = this->declare_parameter<int>("unknown_value", -1);
    height_diff_threshold_ = this->declare_parameter<double>("height_diff_threshold", 0.15);

    if (map_resolution_ <= 0.0) {
      throw std::invalid_argument("map_resolution must be > 0");
    }
    if (map_width_ <= 0 || map_height_ <= 0) {
      throw std::invalid_argument("map_width and map_height must be > 0");
    }
    if (min_z_ > max_z_) {
      throw std::invalid_argument("min_z must be <= max_z");
    }

    occupied_value_ = std::clamp(occupied_value_, 0, 100);
    free_value_ = std::clamp(free_value_, 0, 100);
    unknown_value_ = std::clamp(unknown_value_, -1, 100);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&LidarToMapNode::pointCloudCallback, this, std::placeholders::_1));

    map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
      output_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());

    RCLCPP_INFO(
      this->get_logger(),
      "lidar_to_map_node started: input=%s output=%s target_frame=%s resolution=%.3f size=%dx%d",
      input_topic_.c_str(),
      output_topic_.c_str(),
      target_frame_.empty() ? "<cloud_frame>" : target_frame_.c_str(),
      map_resolution_,
      map_width_,
      map_height_);
  }

private:
  struct HeightStats
  {
    bool observed = false;
    double min_z = std::numeric_limits<double>::infinity();
    double max_z = -std::numeric_limits<double>::infinity();
  };

  bool transformPointCloud(
    const sensor_msgs::msg::PointCloud2 & cloud_in,
    sensor_msgs::msg::PointCloud2 & cloud_out,
    std::string & map_frame)
  {
    if (target_frame_.empty() || cloud_in.header.frame_id == target_frame_) {
      cloud_out = cloud_in;
      map_frame = cloud_in.header.frame_id;
      return true;
    }

    if (cloud_in.header.frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        5000,
        "Point cloud frame_id is empty, cannot transform to target frame '%s'",
        target_frame_.c_str());
      return false;
    }

    try {
      const auto transform = tf_buffer_->lookupTransform(
        target_frame_,
        cloud_in.header.frame_id,
        tf2::TimePointZero,
        tf2::durationFromSec(0.1));
      tf2::doTransform(cloud_in, cloud_out, transform);
      map_frame = target_frame_;
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        5000,
        "Failed to transform point cloud from '%s' to '%s': %s",
        cloud_in.header.frame_id.c_str(),
        target_frame_.c_str(),
        ex.what());
      return false;
    }
  }

  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr cloud)
  {
    sensor_msgs::msg::PointCloud2 cloud_for_map;
    std::string map_frame;
    if (!transformPointCloud(*cloud, cloud_for_map, map_frame)) {
      return;
    }

    if (map_frame.empty()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        5000,
        "Point cloud frame_id is empty and no target_frame was configured");
      return;
    }

    nav_msgs::msg::OccupancyGrid map_msg;
    map_msg.header.stamp = cloud->header.stamp;
    map_msg.header.frame_id = map_frame;
    map_msg.info.map_load_time = cloud->header.stamp;
    map_msg.info.resolution = map_resolution_;
    map_msg.info.width = static_cast<uint32_t>(map_width_);
    map_msg.info.height = static_cast<uint32_t>(map_height_);
    map_msg.info.origin.position.x = -map_width_ * map_resolution_ / 2.0;
    map_msg.info.origin.position.y = -map_height_ * map_resolution_ / 2.0;
    map_msg.info.origin.position.z = 0.0;
    map_msg.info.origin.orientation.w = 1.0;
    map_msg.data.assign(
      static_cast<size_t>(map_width_) * static_cast<size_t>(map_height_),
      static_cast<int8_t>(unknown_value_));

    const size_t map_size = static_cast<size_t>(map_width_) * static_cast<size_t>(map_height_);
    std::vector<HeightStats> height_stats(map_size);

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud_for_map, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud_for_map, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud_for_map, "z");

    for (size_t i = 0; i < static_cast<size_t>(cloud_for_map.width) * cloud_for_map.height;
      ++i, ++iter_x, ++iter_y, ++iter_z)
    {
      const double x = *iter_x;
      const double y = *iter_y;
      const double z = *iter_z;

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      if (z < min_z_ || z > max_z_) {
        continue;
      }

      const int mx = static_cast<int>(std::floor(
          (x - map_msg.info.origin.position.x) / map_resolution_));
      const int my = static_cast<int>(std::floor(
          (y - map_msg.info.origin.position.y) / map_resolution_));

      if (mx >= 0 && mx < map_width_ && my >= 0 && my < map_height_) {
        const size_t index =
          static_cast<size_t>(my) * static_cast<size_t>(map_width_) + mx;
        auto & stats = height_stats[index];
        stats.observed = true;
        stats.min_z = std::min(stats.min_z, z);
        stats.max_z = std::max(stats.max_z, z);
      }
    }

    const int origin_mx = static_cast<int>(std::floor(
        (0.0 - map_msg.info.origin.position.x) / map_resolution_));
    const int origin_my = static_cast<int>(std::floor(
        (0.0 - map_msg.info.origin.position.y) / map_resolution_));
    const bool origin_in_map =
      origin_mx >= 0 && origin_mx < map_width_ && origin_my >= 0 && origin_my < map_height_;

    for (int my = 0; my < map_height_; ++my) {
      for (int mx = 0; mx < map_width_; ++mx) {
        const size_t index =
          static_cast<size_t>(my) * static_cast<size_t>(map_width_) + static_cast<size_t>(mx);
        const auto & stats = height_stats[index];
        if (!stats.observed) {
          continue;
        }

        const bool occupied = isOccupiedByLocalHeightDiff(mx, my, height_stats);
        if (!occupied) {
          map_msg.data[index] = static_cast<int8_t>(free_value_);
          continue;
        }

        if (origin_in_map) {
          markRayFree(origin_mx, origin_my, mx, my, map_msg);
        }
        map_msg.data[index] = static_cast<int8_t>(occupied_value_);
      }
    }

    map_pub_->publish(map_msg);
  }

  void markRayFree(
    const int start_x,
    const int start_y,
    const int end_x,
    const int end_y,
    nav_msgs::msg::OccupancyGrid & map_msg) const
  {
    int x = start_x;
    int y = start_y;
    const int dx = std::abs(end_x - start_x);
    const int sx = start_x < end_x ? 1 : -1;
    const int dy = -std::abs(end_y - start_y);
    const int sy = start_y < end_y ? 1 : -1;
    int error = dx + dy;

    while (!(x == end_x && y == end_y)) {
      if (x >= 0 && x < map_width_ && y >= 0 && y < map_height_) {
        const size_t index =
          static_cast<size_t>(y) * static_cast<size_t>(map_width_) + static_cast<size_t>(x);
        if (map_msg.data[index] != static_cast<int8_t>(occupied_value_)) {
          map_msg.data[index] = static_cast<int8_t>(free_value_);
        }
      }

      const int error2 = 2 * error;
      if (error2 >= dy) {
        error += dy;
        x += sx;
      }
      if (error2 <= dx) {
        error += dx;
        y += sy;
      }
    }
  }

  bool isOccupiedByLocalHeightDiff(
    const int mx,
    const int my,
    const std::vector<HeightStats> & height_stats) const
  {
    if (height_diff_threshold_ <= 0.0) {
      return true;
    }

    const auto & center = height_stats[cellIndex(mx, my)];
    if ((center.max_z - center.min_z) >= height_diff_threshold_) {
      return true;
    }

    const double center_z = 0.5 * (center.min_z + center.max_z);
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {
          continue;
        }

        const int nx = mx + dx;
        const int ny = my + dy;
        if (nx < 0 || nx >= map_width_ || ny < 0 || ny >= map_height_) {
          continue;
        }

        const auto & neighbor = height_stats[cellIndex(nx, ny)];
        if (!neighbor.observed) {
          continue;
        }

        const double neighbor_z = 0.5 * (neighbor.min_z + neighbor.max_z);
        if (std::abs(center_z - neighbor_z) >= height_diff_threshold_) {
          return true;
        }
      }
    }

    return false;
  }

  size_t cellIndex(const int mx, const int my) const
  {
    return static_cast<size_t>(my) * static_cast<size_t>(map_width_) + static_cast<size_t>(mx);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  double map_resolution_;
  int map_width_;
  int map_height_;
  double min_z_;
  double max_z_;
  int occupied_value_;
  int free_value_;
  int unknown_value_;
  double height_diff_threshold_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LidarToMapNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
