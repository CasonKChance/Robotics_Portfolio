#include <project_8_localizing_treasure_hunting_robot/TelemetryDashboard.h>

#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"

#include <functional>
#include <cmath>
#include <cstdio>
#include <iostream>

using namespace std::placeholders;

static constexpr double kZeroThreshold = 1e-2;

/* Public Member Functions */

TelemetryDashboard::TelemetryDashboard(const rclcpp::NodeOptions & options)
: rclcpp::Node("telemetry_dashboard", options)
{
    odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom",
        10,
        std::bind(&TelemetryDashboard::odomTopicCallback, this, _1)
    );

    pose_estimation_subscription_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/localization/estimation",
        10,
        std::bind(&TelemetryDashboard::poseEstimationCallback, this, _1)
    );
}

/* Private Member Functions */

void TelemetryDashboard::odomTopicCallback(nav_msgs::msg::Odometry::UniquePtr msg)
{
    current_speed_ = msg->twist.twist.linear.x;

    printTelemetryData();
}

void TelemetryDashboard::poseEstimationCallback(geometry_msgs::msg::PoseWithCovarianceStamped::UniquePtr msg)
{
    current_estimated_pose_.x = msg->pose.pose.position.x;
    current_estimated_pose_.y = msg->pose.pose.position.y;

    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w
    );

    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);

    current_estimated_pose_.theta = yaw;

    printTelemetryData();
}

void TelemetryDashboard::printTelemetryData()
{
    RCLCPP_DEBUG(
        this->get_logger(),
        "\tSpeed (m/s): %.2f\n\n"
        "\tEstimated Pose: \n"
        "\t\tx: %.2f\n"
        "\t\ty: %.2f\n"
        "\t\ttheta (rad): %.2f\n",
        current_speed_,
        current_estimated_pose_.x,
        current_estimated_pose_.y,
        current_estimated_pose_.theta
    );

    static bool initialized = false;

    if (!initialized) {
        // Hide the cursor (\033[?25l)
        // Erase display (\033[2J)
        // Move cursor to top-left (1,1) (\033[1;1H)
        std::cout << "\033[?25l\033[2J\033[1;1H";
        initialized = true;
    }

    char buffer[256];
    std::snprintf(
        buffer, sizeof(buffer),
        "\n\tSpeed (m/s): %5.2f\033[K\n\n"
        "\tEstimated Pose:\n"
        "\t\tx: %5.2f\033[K\n"
        "\t\ty: %5.2f\033[K\n"
        "\t\ttheta (rad): %5.2f\033[K\n",
        std::abs(current_speed_) > kZeroThreshold ? current_speed_ : 0.00,
        std::abs(current_estimated_pose_.x) > kZeroThreshold ? current_estimated_pose_.x : 0.00,
        std::abs(current_estimated_pose_.y) > kZeroThreshold ? current_estimated_pose_.y : 0.00,
        std::abs(current_estimated_pose_.theta) > kZeroThreshold ? current_estimated_pose_.theta : 0.00
    );

    // Save current cursor position (\033[s)
    // Jump to top-left (\033[1;1H)
    // Print velocity data
    // Restore cursor position (\033[u)
    // Flush the buffer
    std::cout << "\033[s\033[1;1H" << buffer << "\033[u" << std::flush;
}