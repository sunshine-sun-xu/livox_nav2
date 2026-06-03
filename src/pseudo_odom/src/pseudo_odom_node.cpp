// pseudo_odom_node.cpp
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"

class PseudoOdomNode : public rclcpp::Node
{
public:
    PseudoOdomNode() : Node("pseudo_odom_node")
    {
        // 订阅 FAST-LIO 输出
        fastlio_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/fastlio/odom/pointcloud2",  // 根据你的实际 topic 改
            10,
            std::bind(&PseudoOdomNode::fastlioCallback, this, std::placeholders::_1));

        // 发布标准 odom
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);

        // 初始化 TF 广播器
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        RCLCPP_INFO(this->get_logger(), "pseudo_odom_node started");
    }

private:
    void fastlioCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // 1. 转换 FAST-LIO 输出为标准 odom
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = this->now();
        odom_msg.header.frame_id = "odom";       // odom frame
        odom_msg.child_frame_id = "base_link";   // 机器人机身
        odom_msg.pose.pose = msg->pose.pose;
        odom_msg.twist.twist = msg->twist.twist;

        // 发布 odom
        odom_pub_->publish(odom_msg);

        // 2. 发布 odom -> base_link TF
        geometry_msgs::msg::TransformStamped t_base;
        t_base.header.stamp = this->now();
        t_base.header.frame_id = "odom";
        t_base.child_frame_id = "base_link";
        t_base.transform.translation.x = odom_msg.pose.pose.position.x;
        t_base.transform.translation.y = odom_msg.pose.pose.position.y;
        t_base.transform.translation.z = odom_msg.pose.pose.position.z;
        t_base.transform.rotation = odom_msg.pose.pose.orientation;
        tf_broadcaster_->sendTransform(t_base);

        // 3. 发布 map -> odom TF（动态）
        // 假设 map 原点和 lidar 对齐
        geometry_msgs::msg::TransformStamped t_map;
        t_map.header.stamp = this->now();
        t_map.header.frame_id = "map";
        t_map.child_frame_id = "odom";

        // 这里可以直接用 lidar 静态坐标作为 map -> odom 偏移
        // 或者如果有二维化地图的原点，计算偏移量
        t_map.transform.translation.x = 0.0;
        t_map.transform.translation.y = 0.0;
        t_map.transform.translation.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, 0.0);  // 假设地图方向和 odom 对齐
        t_map.transform.rotation.x = q.x();
        t_map.transform.rotation.y = q.y();
        t_map.transform.rotation.z = q.z();
        t_map.transform.rotation.w = q.w();

        tf_broadcaster_->sendTransform(t_map);
    }

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr fastlio_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PseudoOdomNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
