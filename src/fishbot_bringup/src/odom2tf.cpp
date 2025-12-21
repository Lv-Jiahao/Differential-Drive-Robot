/*

1.创建一个ROS2节点，订阅 odom 话题
2.将接收到的里程计消息（Odometry）转换为TF变换信息
3.通过 tf_broadcaster_ 广播坐标系变换，实现从父坐标系到子坐标系的转换

*/
#include <rclcpp/rclcpp.hpp>
#include <tf2/utils.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

class OdomTopic2Tf : public rclcpp::Node {
public:
    OdomTopic2Tf(std::string name) : Node(name) {
        // 创建 odom topic 订阅者，使用传感器数据的 QoS
        odom_subscribe_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", rclcpp::SensorDataQoS(),
            std::bind(&OdomTopic2Tf::odom_callback_, this, std::placeholders::_1));
        // 创建一个tf2_ros::TransformBroadcaster用于广播坐标系
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    }

private:
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscribe_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    // 声明回调函数Odom回调函数，发布tf
    void odom_callback_(const nav_msgs::msg::Odometry::SharedPtr msg) {
        geometry_msgs::msg::TransformStamped transform;
        transform. header.stamp = this->get_clock()->now();  // 使用电脑当前时间
        transform.header.frame_id = "odom";  // 明确设置 frame_id

        // transform.header = msg->header; // 复制消息头包括时间戳和框架ID
        
        transform.child_frame_id = msg->child_frame_id;
        transform.transform.translation.x = msg->pose.pose.position.x;
        transform.transform.translation.y = msg->pose.pose.position.y;
        transform.transform.translation.z = msg->pose.pose.position.z;
        transform.transform.rotation.x = msg->pose.pose.orientation.x;
        transform.transform.rotation.y = msg->pose.pose.orientation.y;
        transform.transform.rotation.z = msg->pose.pose.orientation.z;
        transform.transform.rotation.w = msg->pose.pose.orientation.w;
        // 广播坐标变换信息
        tf_broadcaster_->sendTransform(transform);
    }
};

// 添加 main 函数
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<OdomTopic2Tf>("odom2tf");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}