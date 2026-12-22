#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <Eigen/Dense>

class KalmanFilter {
public:

    KalmanFilter(int dimensions_x, int dimensions_z);

    void predict();

    void predict(const Eigen::VectorXd& control_input, const Eigen::MatrixXd& control_function);

    void update(const Eigen::VectorXd& measurement);

    const Eigen::VectorXd& getState() const { return x_; };
    const Eigen::MatrixXd& getStateCovariance() const { return P_; };
    const Eigen::MatrixXd& getStateTransitionFunction() const { return F_; };
    const Eigen::MatrixXd& getProcessNoiseCovariance() const { return Q_; };
    const Eigen::MatrixXd& getMeasurementFunction() const { return H_; };
    const Eigen::MatrixXd& getMeasurementNoiseCovariance() const { return R_; };

    void setState(const Eigen::VectorXd& state);
    void setStateCovariance(const Eigen::MatrixXd& covariance);
    void setStateTransitionFunction(const Eigen::MatrixXd& transition_function);
    void setProcessNoiseCovariance(const Eigen::MatrixXd& process_noise_covariance);
    void setMeasurementFunction(const Eigen::MatrixXd& measurement_function);
    void setMeasurementNoiseCovariance(const Eigen::MatrixXd& measurement_noise_covariance);

private:

    Eigen::VectorXd x_; // State vector
    Eigen::MatrixXd P_; // State covariance matrix
    Eigen::MatrixXd F_; // State transition function
    Eigen::MatrixXd Q_; // Process noise covariance matrix
    Eigen::MatrixXd H_; // Measurement function
    Eigen::MatrixXd R_; // Measurement noise covariance matrix
    
    int dimensions_x_; // Number of state dimensions
    int dimensions_z_; // Number of measurement dimensions
    bool measurement_function_configured_{false};

    static bool isPositiveSemidefinite(const Eigen::MatrixXd& matrix);
    static bool isPositiveDefinite(const Eigen::MatrixXd& matrix);
};

#endif