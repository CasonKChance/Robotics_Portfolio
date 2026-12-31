#include <project_8_localizing_treasure_hunting_robot/Localization.h>

#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <cmath>
#include <Eigen/Geometry>
#include <chrono>
#include <functional>

using namespace std::chrono_literals;
using namespace std::placeholders;

/* Public Member Functions */
Localization::Localization(rclcpp::NodeOptions options)
: Node("localization", options),
  ekf_(3, 1)  // Initialize EKF with state dimension 3 and measurement dimension 1
{
    // State: [x, y, theta (yaw)]
    ekf_.setState(Eigen::VectorXd::Zero(3));

    // Covariance matrix P
    Eigen::MatrixXd P = Eigen::MatrixXd::Zero(3, 3);

    P(0, 0) = std::pow(0.05, 2);
    P(1, 1) = std::pow(0.05, 2);
    P(2, 2) = std::pow(0.05, 2);

    ekf_.setStateCovariance(P);

    // Measurement noise covariance R
    Eigen::MatrixXd R(1, 1);

    R(0, 0) = std::pow(0.02, 2);

    ekf_.setMeasurementNoiseCovariance(R);

    rclcpp::SensorDataQoS sensor_qos;
    sensor_qos.keep_last(10);
    
    imu_subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", 
        sensor_qos, 
        std::bind(&Localization::imuTopicCallback, this, _1)
    );
    odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 
        sensor_qos, 
        std::bind(&Localization::odomTopicCallback, this, _1)
    );

    pose_estimation_publisher_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/localization/estimation",
        10
    );

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
}

/* Private Member Functions */
void Localization::predict(const double dt)
{
    if (!odom_received_) {
        return;
    }

    if (!std::isfinite(dt) || dt <= 0.0) {
        return;
    }

    // Current estimated state
    const Eigen::VectorXd state = ekf_.getState();

    const double x = state[0];
    const double y = state[1];
    const double theta = state[2];

    // Retrieve latest control inputs
    const double v = current_linear_velocity_;
    const double omega = current_angular_velocity_;

    // Evaluate nonlinear motion model
    Eigen::VectorXd predicted_state(3);

    predicted_state << 
        x + v * std::cos(theta) * dt,
        y + v * std::sin(theta) * dt,
        normalizeAngle(theta + omega * dt);

    // Construct state transition Jacobian.
    Eigen::MatrixXd F(3, 3);

    F <<    1.0, 0.0, -v * std::sin(theta) * dt,
            0.0, 1.0,  v * std::cos(theta) * dt,
            0.0, 0.0,  1.0;

    // Control input noise covariance.
    Eigen::MatrixXd M = Eigen::MatrixXd::Zero(2, 2);

    M(0, 0) = std::pow(0.05, 2);
    M(1, 1) = std::pow(0.05, 2);

    // Control input Jacobian.
    Eigen::MatrixXd G(3, 2);

    G <<    std::cos(theta) * dt, 0.0,
            std::sin(theta) * dt, 0.0,
            0.0,                 dt;

    // Additional model uncertainty per unit time.
    Eigen::MatrixXd W = Eigen::MatrixXd::Zero(3, 3);

    W(0, 0) = std::pow(0.0225, 2);
    W(1, 1) = std::pow(0.0225, 2);
    W(2, 2) = std::pow(0.03, 2);

    // Calculate the process noise covariance.
    const Eigen::MatrixXd Q = G * M * G.transpose() + W * dt;

    ekf_.setProcessNoiseCovariance(Q);

    // Perform the EKF prediction.
    ekf_.predict(predicted_state, F);
}

void Localization::imuTopicCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    if (!odom_received_) {
        return;
    }


    const rclcpp::Time msg_time(msg->header.stamp, this->get_clock()->get_clock_type());
    if (msg_time < last_filter_time_) {
        return;
    }

    // Check whether IMU orientation is available.
    if (msg->orientation_covariance[0] == -1.0) {
        return;
    }

    Eigen::Quaterniond orientation(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
    const double norm = orientation.norm();

    if (!orientation.coeffs().allFinite() ||
        !std::isfinite(norm) ||
        norm < 1e-12) {
        RCLCPP_WARN(this->get_logger(), "Received invalid IMU orientation.");
        return;
    }

    const double dt = (msg_time - last_filter_time_).seconds();
    predict(dt);
    last_filter_time_ = msg_time;

    orientation.normalize();

    // Extract the measured yaw.
    const double measured_yaw = std::atan2(
        2.0 * (orientation.w() * orientation.z() + orientation.x() * orientation.y()),
        1.0 - 2.0 * (orientation.y() * orientation.y() + orientation.z() * orientation.z())
    );

    // Retrieve the predicted yaw.
    const double predicted_yaw = ekf_.getState()[2];

    // Calculate and normalize the angular innovation.
    Eigen::VectorXd innovation(1);
    const double yaw_error = measured_yaw - predicted_yaw;

    innovation[0] = normalizeAngle(yaw_error);

    // Construct the measurement Jacobian.
    Eigen::MatrixXd H(1, 3);
    H << 0.0, 0.0, 1.0;

    // Perform the EKF measurement correction.
    ekf_.updateFromInnovation(innovation, H);

    // Normalize the corrected heading.
    Eigen::VectorXd corrected_state = ekf_.getState();
    corrected_state[2] = normalizeAngle(corrected_state[2]);
    ekf_.setState(corrected_state);

    // Publish pose estimate
    publishEstimatedPose();

    // Broadcast the updated map -> odom transform.
    broadcastMapToOdomTransform();
}

void Localization::odomTopicCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    const double linear_velocity = msg->twist.twist.linear.x;
    const double angular_velocity = msg->twist.twist.angular.z;

    if (!std::isfinite(linear_velocity) || !std::isfinite(angular_velocity)) {
        RCLCPP_WARN(this->get_logger(), "Received non-finite odometry velocities.");

        return;
    }

    const rclcpp::Time msg_time(msg->header.stamp, this->get_clock()->get_clock_type());

    if (!odom_received_) {
        current_linear_velocity_ = linear_velocity;
        current_angular_velocity_ = angular_velocity;
        last_filter_time_ = msg_time;
        odom_received_ = true;

        // Publish pose estimate
        publishEstimatedPose();
        
        return;
    }

    if (msg_time < last_filter_time_) {
        return;
    }

    const double dt = (msg_time - last_filter_time_).seconds();
    predict(dt);

    current_linear_velocity_ = linear_velocity;
    current_angular_velocity_ = angular_velocity;

    last_filter_time_ = msg_time;

    if (!odom_received_) {
        odom_received_ = true;
    }


    // Publish pose estimate
    publishEstimatedPose();

    // Broadcast transform
    broadcastMapToOdomTransform();
}

void Localization::broadcastMapToOdomTransform()
{
   if (!odom_received_) {
        return;
    }

    // Check if the transform is available at last_filter_time_ without blocking or throwing
    if (!tf_buffer_->canTransform("odom", "base_footprint", last_filter_time_, tf2::durationFromSec(0.0))) {
        return;
    }

    // Retrieve the latest odom -> base_footprint transform.
    geometry_msgs::msg::TransformStamped odom_base_msg;

    try {
        odom_base_msg = tf_buffer_->lookupTransform(
            "odom",
            "base_footprint",
            last_filter_time_,
            rclcpp::Duration::from_seconds(0.0)
        );
    }
    catch (const tf2::TransformException& exception) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "Failed to retrieve odom -> base_footprint: %s",
            exception.what()
        );

        return;
    }

    // Convert the odometry transform to a TF2 transform.
    tf2::Transform T_odom_base;
    tf2::fromMsg(odom_base_msg.transform, T_odom_base);

    // Retrieve the estimated EKF pose.
    const Eigen::VectorXd state = ekf_.getState();

    const double x = state[0];
    const double y = state[1];
    const double theta = state[2];

    // Construct the estimated orientation.
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, theta);

    // Construct the estimated map -> base_footprint transform.
    tf2::Transform T_map_base(orientation, tf2::Vector3(x, y, 0.0));

    // Calculate map -> odom.
    const tf2::Transform T_map_odom = T_map_base * T_odom_base.inverse();

    // Populate the transform message.
    geometry_msgs::msg::TransformStamped map_to_odom_msg;
    map_to_odom_msg.header.frame_id = "map";
    map_to_odom_msg.child_frame_id = "odom";
    map_to_odom_msg.header.stamp = last_filter_time_;

    map_to_odom_msg.transform = tf2::toMsg(T_map_odom);

    // Broadcast the calculated transform.
    tf_broadcaster_->sendTransform(map_to_odom_msg);
}

void Localization::publishEstimatedPose()
{
    const Eigen::VectorXd state = ekf_.getState();
    const Eigen::MatrixXd P = ekf_.getStateCovariance();

    geometry_msgs::msg::PoseWithCovarianceStamped msg;

    msg.header.stamp = last_filter_time_;
    msg.header.frame_id = "map";

    msg.pose.pose.position.x = state[0];
    msg.pose.pose.position.y = state[1];
    msg.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, state[2]);
    msg.pose.pose.orientation = tf2::toMsg(q);

    // Covariance (map 3x3 [x, y, theta (yaw)] into 6x6 [x, y, z, roll, pitch, yaw])
    msg.pose.covariance.fill(0.0);

    // X and Y variances & cross-covariances (indices 0, 1, 6, 7)
    msg.pose.covariance[0] = P(0, 0); // var(x)
    msg.pose.covariance[1] = P(0, 1); // cov(x, y)
    msg.pose.covariance[6] = P(1, 0); // cov(y, x)
    msg.pose.covariance[7] = P(1, 1); // var(y)

    // Yaw (theta) variance & cross-covariances (indices 5, 11, 30, 31, 35)
    msg.pose.covariance[5]  = P(0, 2); // cov(x, yaw)
    msg.pose.covariance[11] = P(1, 2); // cov(y, yaw)
    msg.pose.covariance[30] = P(2, 0); // cov(yaw, x)
    msg.pose.covariance[31] = P(2, 1); // cov(yaw, y)
    msg.pose.covariance[35] = P(2, 2); // var(yaw)

    pose_estimation_publisher_->publish(msg);
}

double Localization::normalizeAngle(double angle) const
{
    return std::atan2(std::sin(angle), std::cos(angle));
}