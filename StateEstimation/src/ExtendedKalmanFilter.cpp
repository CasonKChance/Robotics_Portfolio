#include <ExtendedKalmanFilter/ExtendedKalmanFilter.h>

#include <stdexcept>

/* Public Member Functions */

ExtendedKalmanFilter::ExtendedKalmanFilter(
    int dimensions_x, int dimensions_z)
{
    if (dimensions_x <= 0 || dimensions_z <= 0) {
        throw std::invalid_argument("Dimensions must be positive integers.");
    }

    dimensions_x_ = dimensions_x;
    dimensions_z_ = dimensions_z;

    x_ = Eigen::VectorXd::Zero(dimensions_x_);
    P_ = Eigen::MatrixXd::Identity(dimensions_x_, dimensions_x_);
    Q_ = Eigen::MatrixXd::Zero(dimensions_x_, dimensions_x_);
    R_ = Eigen::MatrixXd::Identity(dimensions_z_, dimensions_z_);
}

void ExtendedKalmanFilter::predict(const Eigen::VectorXd& predicted_state, const Eigen::MatrixXd& transition_jacobian)
{
    if (predicted_state.size() != dimensions_x_) {
        throw std::invalid_argument("Invalid predicted state dimensions.");
    }
    if (!predicted_state.allFinite()) {
        throw std::invalid_argument("Predicted state contains non-finite values.");
    }
    if (transition_jacobian.rows() != dimensions_x_ || transition_jacobian.cols() != dimensions_x_) {
        throw std::invalid_argument("Invalid transition Jacobian dimensions.");
    }
    if (!transition_jacobian.allFinite()) {
        throw std::invalid_argument("Transition Jacobian contains non-finite values.");
    }

    Eigen::MatrixXd predicted_covariance = transition_jacobian * P_ * transition_jacobian.transpose() + Q_;

    predicted_covariance = ((predicted_covariance + predicted_covariance.transpose()) / 2.0).eval();

    if (!predicted_covariance.allFinite()) {
        throw std::runtime_error("Predicted covariance contains non-finite values.");
    }

    x_ = predicted_state;
    P_ = predicted_covariance;
}

void ExtendedKalmanFilter::update(const Eigen::VectorXd& measurement, const Eigen::VectorXd& predicted_measurement, const Eigen::MatrixXd& measurement_jacobian)
{
    if (measurement.size() != dimensions_z_ || predicted_measurement.size() != dimensions_z_) {
        throw std::invalid_argument("Invalid measurement dimensions.");
    }
    if (!measurement.allFinite() || !predicted_measurement.allFinite()) {
        throw std::invalid_argument("Measurement contains non-finite values.");
    }

    const Eigen::VectorXd y = measurement - predicted_measurement;

    updateFromInnovation(y, measurement_jacobian);
}

void ExtendedKalmanFilter::updateFromInnovation(const Eigen::VectorXd& innovation, const Eigen::MatrixXd& measurement_jacobian)
{
    if (innovation.size() != dimensions_z_) {
        throw std::invalid_argument("Invalid innovation dimensions.");
    }
    if (!innovation.allFinite()) {
        throw std::invalid_argument("Innovation contains non-finite values.");
    }
    if (measurement_jacobian.rows() != dimensions_z_ || measurement_jacobian.cols() != dimensions_x_) {
        throw std::invalid_argument("Invalid measurement Jacobian dimensions.");
    }
    if (!measurement_jacobian.allFinite()) {
        throw std::invalid_argument("Measurement Jacobian contains non-finite values.");
    }

    const Eigen::MatrixXd PHt = P_ * measurement_jacobian.transpose();

    Eigen::MatrixXd S = measurement_jacobian * PHt + R_;
    S = ((S + S.transpose()) / 2.0).eval();

    if (!S.allFinite()) {
        throw std::runtime_error("Innovation covariance contains non-finite values.");
    }

    const Eigen::LDLT<Eigen::MatrixXd> decomposition(S);

    if (decomposition.info() != Eigen::Success ||
        !decomposition.isPositive() ||
        !(decomposition.vectorD().array() > 0.0).all()) {
        throw std::runtime_error("Innovation covariance is not positive definite.");
    }

    // Solve S * K^T = (P * H^T)^T without explicitly inverting S.
    const Eigen::MatrixXd K = decomposition.solve(PHt.transpose()).transpose();

    const Eigen::MatrixXd I = Eigen::MatrixXd::Identity(dimensions_x_, dimensions_x_);

    const Eigen::MatrixXd A = I - K * measurement_jacobian;

    const Eigen::VectorXd updated_state = x_ + K * innovation;

    // Joseph form of the covariance update.
    Eigen::MatrixXd updated_covariance = A * P_ * A.transpose() + K * R_ * K.transpose();

    // Ensure symmetry of the covariance matrix after measurement update.
    updated_covariance = ((updated_covariance + updated_covariance.transpose()) / 2.0).eval();

    if (!updated_state.allFinite() || !updated_covariance.allFinite()) {
        throw std::runtime_error("Measurement update produced non-finite values.");
    }

    x_ = updated_state;
    P_ = updated_covariance;
}

void ExtendedKalmanFilter::setState(const Eigen::VectorXd& state)
{
    if (state.size() != dimensions_x_) {
        throw std::invalid_argument("State vector size does not match the expected dimensions.");
    }
    if (!state.allFinite()) {
        throw std::invalid_argument("State vector contains non-finite values.");
    }

    x_ = state;
}

void ExtendedKalmanFilter::setStateCovariance(
    const Eigen::MatrixXd& covariance)
{
    if (covariance.rows() != dimensions_x_ || covariance.cols() != dimensions_x_) {
        throw std::invalid_argument("Covariance matrix size does not match the expected dimensions.");
    }
    if (!isPositiveSemidefinite(covariance)) {
        throw std::invalid_argument("Covariance matrix must be positive semidefinite.");
    }

    P_ = ((covariance + covariance.transpose()) / 2.0).eval();
}

void ExtendedKalmanFilter::setProcessNoiseCovariance(
    const Eigen::MatrixXd& process_noise_covariance)
{
    if (process_noise_covariance.rows() != dimensions_x_ ||
        process_noise_covariance.cols() != dimensions_x_) {
        throw std::invalid_argument("Process noise covariance matrix size does not match the expected dimensions.");
    }
    if (!isPositiveSemidefinite(process_noise_covariance)) {
        throw std::invalid_argument("Process noise covariance matrix must be positive semidefinite.");
    }

    Q_ = ((process_noise_covariance + process_noise_covariance.transpose()) / 2.0).eval();
}

void ExtendedKalmanFilter::setMeasurementNoiseCovariance(
    const Eigen::MatrixXd& measurement_noise_covariance)
{
    if (measurement_noise_covariance.rows() != dimensions_z_ ||
        measurement_noise_covariance.cols() != dimensions_z_) {
        throw std::invalid_argument("Measurement noise covariance matrix size does not match the expected dimensions.");
    }
    if (!isPositiveDefinite(measurement_noise_covariance)) {
        throw std::invalid_argument("Measurement noise covariance matrix must be positive definite.");
    }

    R_ = ((measurement_noise_covariance + measurement_noise_covariance.transpose()) / 2.0).eval();
}

/* Private Member Functions */

bool ExtendedKalmanFilter::isPositiveSemidefinite(const Eigen::MatrixXd& matrix)
{
    if (matrix.rows() != matrix.cols() ||
        matrix.size() == 0 ||
        !matrix.allFinite() ||
        !matrix.isApprox(matrix.transpose())) {
        return false;
    }

    const Eigen::MatrixXd symmetric_matrix = ((matrix + matrix.transpose()) / 2.0).eval();

    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(symmetric_matrix, Eigen::EigenvaluesOnly);

    if (solver.info() != Eigen::Success) {
        return false;
    }

    constexpr double tolerance = 1e-10;

    const double scale = solver.eigenvalues().cwiseAbs().maxCoeff();

    return solver.eigenvalues().minCoeff() >= -tolerance * scale;
}

bool ExtendedKalmanFilter::isPositiveDefinite(const Eigen::MatrixXd& matrix)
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
