#include <KalmanFilter/KalmanFilter.h>

#include <stdexcept>

/* Public Member Functions */

KalmanFilter::KalmanFilter(int dimensions_x, int dimensions_z)
{
    if (dimensions_x <= 0 || dimensions_z <= 0) {
        throw std::invalid_argument("Dimensions must be positive integers.");
    }

    dimensions_x_ = dimensions_x;
    dimensions_z_ = dimensions_z;

    x_ = Eigen::VectorXd::Zero(dimensions_x_);
    P_ = Eigen::MatrixXd::Identity(dimensions_x_, dimensions_x_);
    F_ = Eigen::MatrixXd::Identity(dimensions_x_, dimensions_x_);
    Q_ = Eigen::MatrixXd::Zero(dimensions_x_, dimensions_x_);
    H_ = Eigen::MatrixXd::Zero(dimensions_z_, dimensions_x_);
    R_ = Eigen::MatrixXd::Identity(dimensions_z_, dimensions_z_);
}

void KalmanFilter::predict()
{
    x_ = F_ * x_;
    P_ = F_ * P_ * F_.transpose() + Q_;

    // Ensure symmetry of the covariance matrix after prediction
    P_ = ((P_ + P_.transpose()) / 2.0).eval();
}

void KalmanFilter::predict(const Eigen::VectorXd& control_input, const Eigen::MatrixXd& control_function)
{
    if (control_input.size() == 0) {
        throw std::invalid_argument("Control input must not be empty.");
    }
    if (!control_input.allFinite()) {
        throw std::invalid_argument("Control input contains non-finite values.");
    }
    if (control_function.rows() != dimensions_x_ || control_function.cols() != control_input.size()) {
        throw std::invalid_argument("Invalid control function dimensions.");
    }
    if (!control_function.allFinite()) {
        throw std::invalid_argument("Control function contains non-finite values.");
    }


    x_ = F_ * x_ + control_function * control_input;
    P_ = F_ * P_ * F_.transpose() + Q_;

    // Ensure symmetry of the covariance matrix after prediction
    P_ = ((P_ + P_.transpose()) / 2.0).eval();
}

void KalmanFilter::update(const Eigen::VectorXd& measurement)
{
    if (measurement.size() != dimensions_z_) {
        throw std::invalid_argument("Invalid measurement dimensions.");
    }
    if (!measurement.allFinite()) {
        throw std::invalid_argument("Measurement contains non-finite values.");
    }
    if (!measurement_function_configured_) {
        throw std::logic_error("Measurement function is not configured.");
    }

    const Eigen::VectorXd y = measurement - H_ * x_;

    const Eigen::MatrixXd S = H_ * P_ * H_.transpose() + R_;
    const Eigen::MatrixXd PHt = P_ * H_.transpose();
    const Eigen::LDLT<Eigen::MatrixXd> decomposition(S);

    if (decomposition.info() != Eigen::Success ||
        !decomposition.isPositive() ||
        !(decomposition.vectorD().array() > 0.0).all()) {
        throw std::runtime_error("Innovation covariance is not positive definite.");
    }

    const Eigen::MatrixXd K = decomposition.solve(PHt.transpose()).transpose();

    const Eigen::MatrixXd I = Eigen::MatrixXd::Identity(dimensions_x_, dimensions_x_);
    const Eigen::MatrixXd A = I - K * H_;

    x_ = x_ + K * y;
    P_ = A * P_ * A.transpose() + K * R_ * K.transpose();

    // Ensure symmetry of the covariance matrix after measurement update
    P_ = ((P_ + P_.transpose()) / 2.0).eval();
}

void KalmanFilter::setState(const Eigen::VectorXd& state)
{
    if (state.size() != dimensions_x_) {
        throw std::invalid_argument("State vector size does not match the expected dimensions.");
    }
    if (!state.allFinite()) {
        throw std::invalid_argument("State vector contains non-finite values.");
    }

    x_ = state;
}

void KalmanFilter::setStateCovariance(const Eigen::MatrixXd& covariance)
{
    if (covariance.rows() != dimensions_x_ || covariance.cols() != dimensions_x_) {
        throw std::invalid_argument("Covariance matrix size does not match the expected dimensions.");
    }
    if (!isPositiveSemidefinite(covariance)) {
        throw std::invalid_argument("Covariance matrix must be positive semidefinite.");
    }

    P_ = ((covariance + covariance.transpose()) / 2.0).eval();
}

void KalmanFilter::setStateTransitionFunction(const Eigen::MatrixXd& transition_function)
{
    if (transition_function.rows() != dimensions_x_ || transition_function.cols() != dimensions_x_) {
        throw std::invalid_argument("State transition function size does not match the expected dimensions.");
    }
    if (!transition_function.allFinite()) {
        throw std::invalid_argument("State transition function contains non-finite values.");
    }

    F_ = transition_function;
}

void KalmanFilter::setProcessNoiseCovariance(const Eigen::MatrixXd& process_noise_covariance)
{
    if (process_noise_covariance.rows() != dimensions_x_ || process_noise_covariance.cols() != dimensions_x_) {
        throw std::invalid_argument("Process noise covariance matrix size does not match the expected dimensions.");
    }
    if (!isPositiveSemidefinite(process_noise_covariance)) {
        throw std::invalid_argument("Process noise covariance matrix must be positive semidefinite.");
    }

    Q_ = ((process_noise_covariance + process_noise_covariance.transpose()) / 2.0).eval();
}

void KalmanFilter::setMeasurementFunction(const Eigen::MatrixXd& measurement_function)
{
    if (measurement_function.rows() != dimensions_z_ || measurement_function.cols() != dimensions_x_) {
        throw std::invalid_argument("Measurement function size does not match the expected dimensions.");
    }
    if (!measurement_function.allFinite()) {
        throw std::invalid_argument("Measurement function contains non-finite values.");
    }

    H_ = measurement_function;
    measurement_function_configured_ = true;
}

void KalmanFilter::setMeasurementNoiseCovariance(const Eigen::MatrixXd& measurement_noise_covariance)
{
    if (measurement_noise_covariance.rows() != dimensions_z_ || measurement_noise_covariance.cols() != dimensions_z_) {
        throw std::invalid_argument("Measurement noise covariance matrix size does not match the expected dimensions.");
    }
    if (!isPositiveDefinite(measurement_noise_covariance)) {
        throw std::invalid_argument("Measurement noise covariance matrix must be positive definite.");
    }

    R_ = ((measurement_noise_covariance + measurement_noise_covariance.transpose()) / 2.0).eval();
}

/* Private Member Functions */

bool KalmanFilter::isPositiveSemidefinite(const Eigen::MatrixXd& matrix)
{
    if (matrix.rows() != matrix.cols() ||
        matrix.size() == 0 ||
        !matrix.allFinite() ||
        !matrix.isApprox(matrix.transpose())) {
        return false;
    }

    const Eigen::MatrixXd symmetric_matrix = ((matrix + matrix.transpose()) / 2.0).eval();

    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(symmetric_matrix, Eigen::EigenvaluesOnly);

    if (solver.info() != Eigen::Success) {
        return false;
    }

    constexpr double tolerance = 1e-10;

    const double scale = solver.eigenvalues().cwiseAbs().maxCoeff();

    return solver.eigenvalues().minCoeff() >= -tolerance * scale;
}

bool KalmanFilter::isPositiveDefinite(const Eigen::MatrixXd& matrix)
{
    if (matrix.rows() != matrix.cols() ||
        matrix.size() == 0 ||
        !matrix.allFinite() ||
        !matrix.isApprox(matrix.transpose())) {
        return false;
    }

    const Eigen::MatrixXd symmetric_matrix = ((matrix + matrix.transpose()) / 2.0).eval();

    const Eigen::LLT<Eigen::MatrixXd> decomposition(symmetric_matrix);

    return decomposition.info() == Eigen::Success;
}
