#ifndef TELEMETRY_DASHBOARD_H
#define TELEMETRY_DASHBOARD_H

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include <memory>

/**
 * @brief Struct used to store the current pose of the robot.
 */
struct Pose {
    double x{0.0};
    double y{0.0};
    double theta{0.0};
};

/**
 * @brief Provides a dashboard which presents the current speed and pose [x, y, theta] of the robot. 
 */
class TelemetryDashboard: public rclcpp::Node
{
public:

    /**
     * @brief Constructs the dashboard by initializing odometry and pose estimation subscriptions.
     * @param options Configuration options for Node initialization
     */
    explicit TelemetryDashboard(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    State current_estimated_pose_;    // Represents the current estimated pose [x, y, theta] of the robot.
    double current_speed_;             // Represents the current speed (m/s) of the robot.

    rclcpp::Subscription < nav_msgs::msg::Odometry > ::SharedPtr odom_subscription_;
    rclcpp::Subscription < geometry_msgs::msg::PoseWithCovarianceStamped > ::SharedPtr pose_estimation_subscription_;

    /**
     * @brief Processes data published to the /odom topic.
     * 
     * Saves the current speed of the robot.
     * 
     * @param msg Data packet recieved from odometry.
     */
    void odomTopicCallback(nav_msgs::msg::Odometry::UniquePtr msg);

    /**
     * @brief Process data published to the /localization/estimate topic.
     * 
     * Saves the current estimated pose of the robot.
     * 
     * @param msg Data packet received from localization.
     */
    void poseEstimationCallback(geometry_msgs::msg::PoseWithCovarianceStamped::UniquePtr msg);
    
    /**
     * @brief Logs the current twist and prints it to the console.
     */
    void printTelemetryData();
};

#endif