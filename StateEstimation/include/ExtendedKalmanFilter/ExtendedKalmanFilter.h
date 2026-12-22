#pragma once

#include <Eigen/Dense>

class ExtendedKalmanFilter
{
public:
    ExtendedKalmanFilter(int dimensions_x, int dimensions_z);

    void predict(const Eigen::VectorXd& predicted_state, const Eigen::MatrixXd& transition_jacobian);

    void update(const Eigen::VectorXd& measurement, const Eigen::VectorXd& predicted_measurement, const Eigen::MatrixXd& measurement_jacobian);

    void updateFromInnovation(const Eigen::VectorXd& innovation, const Eigen::MatrixXd& measurement_jacobian);

    const Eigen::VectorXd& getState() const { return x_; };
    const Eigen::MatrixXd& getStateCovariance() const { return P_; };
    const Eigen::MatrixXd& getProcessNoiseCovariance() const { return Q_; };
    const Eigen::MatrixXd& getMeasurementNoiseCovariance() const { return R_; };

    void setState(const Eigen::VectorXd& state);
    void setStateCovariance(const Eigen::MatrixXd& covariance);
    void setProcessNoiseCovariance(const Eigen::MatrixXd& process_noise_covariance);
    void setMeasurementNoiseCovariance(const Eigen::MatrixXd& measurement_noise_covariance);

private:

    Eigen::VectorXd x_; // State vector
    Eigen::MatrixXd P_; // State covariance matrix
    Eigen::MatrixXd Q_; // Process noise covariance matrix
    Eigen::MatrixXd R_; // Measurement noise covariance matrix

    int dimensions_x_;
    int dimensions_z_;

    static bool isPositiveSemidefinite(const Eigen::MatrixXd& matrix);
    static bool isPositiveDefinite(const Eigen::MatrixXd& matrix);
};