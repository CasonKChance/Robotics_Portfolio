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
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include <memory>

/**
 * @brief Estimates the robot's planar pose using an Extended Kalman Filter.
 *
 * Fuses wheel odometry and IMU orientation measurements to estimate the
 * robot's position and heading in the map frame. Uses a nonlinear differential-drive
 * motion model for prediction and IMU yaw measurements for correction.
 *
 * Publishes the estimated pose and covariance, and broadcasts the
 * map-to-odom transform.
 */
class Localization : public rclcpp::Node {
public:

    /**
     * @brief Constructs the localization node and initializes the EKF.
     *
     * Configures the initial state, covariance matrices, sensor
     * subscriptions, pose publisher, and TF2 interfaces.
     *
     * @param options Configuration options for the ROS 2 node.
     */
    Localization(rclcpp::NodeOptions options = rclcpp::NodeOptions());

private:

    ExtendedKalmanFilter ekf_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_estimation_publisher_;
    rclcpp::Time last_filter_time_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    double current_linear_velocity_{0.0};
    double current_angular_velocity_{0.0};
    bool odom_received_{false};

    /**
     * @brief Performs the EKF prediction step.
     *
     * Propagates the estimated state using the nonlinear differential-drive motion
     * model and the most recently accepted odometry velocities.
     * Calculates the state transition Jacobian and process noise covariance
     * before propagating the state covariance.
     *
     * @param dt Elapsed time since the previous filter state in seconds.
     */
    void predict(const double dt);

    /**
     * @brief Processes an incoming IMU measurement.
     *
     * Validates the orientation quaternion, propagates the EKF to the
     * measurement timestamp, and extracts the measured yaw.
     * Performs the measurement correction using a normalized angular
     * innovation.
     *
     * @param msg Shared pointer to the received IMU message.
     */
    void imuTopicCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

    /**
     * @brief Processes an incoming wheel odometry measurement.
     *
     * Validates the measured velocities and propagates the EKF to the
     * measurement timestamp using the previously stored control inputs.
     * Stores the newly received linear and angular velocities for future
     * predictions.
     *
     * @param msg Shared pointer to the received odometry message.
     */
    void odomTopicCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

    /**
     * @brief Calculates and broadcasts the map-to-odom transform.
     *
     * Combines the EKF's estimated robot pose in the map frame with the
     * odom-to-base_footprint transform at the filter timestamp.
     *
     * The resulting transform incorporates localization corrections
     * without modifying the existing odometry transform.
     */
    void broadcastMapToOdomTransform();

    /**
     * @brief Publishes the current EKF pose estimate and covariance.
     *
     * Converts the estimated planar state into a ROS pose message and
     * maps the 3x3 EKF covariance matrix into the corresponding elements
     * of the 6x6 ROS pose covariance matrix.
     *
     * The published message is expressed in the map frame and stamped
     * with the current filter timestamp.
     */
    void publishEstimatedPose();

    /**
     * @brief Normalizes an angle to the range [-pi, pi].
     * 
     * @param angle Angle to normalize in radians
     * @return Normalized angle in radians
     */
    double normalizeAngle(double angle) const;
};

#endif