#ifndef LOCALIZATION_H
#define LOCALIZATION_H

#include <ExtendedKalmanFilter/ExtendedKalmanFilter.h>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_ros/buffer.hpp"

#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include <memory>

class Localization : public rclcpp::Node {
public:

    Localization(rclcpp::NodeOptions options = rclcpp::NodeOptions());

private:

    ExtendedKalmanFilter ekf_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
    rclcpp::TimerBase::SharedPtr prediction_timer_;
    rclcpp::Time last_prediction_time_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    double linear_velocity_{0.0};
    double angular_velocity_{0.0};

    bool odom_received_{false};

    void predictionLoop();

    void imuTopicCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

    void odomTopicCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

    void broadcastMapToOdomTransform();

    /**
     * @brief Normalizes an angle to the range [-pi, pi].
     * @param angle Angle to normalize in radians
     * @return Normalized angle in radians
     */
    double normalizeAngle(double angle) const;
};

#endif