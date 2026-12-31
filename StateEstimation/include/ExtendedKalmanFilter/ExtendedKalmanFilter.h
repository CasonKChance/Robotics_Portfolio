#ifndef EXTENDED_KALMAN_FILTER
#define EXTENDED_KALMAN_FILTER

#include <Eigen/Dense>

/**
 * @brief Implements an Extended Kalman Filter for nonlinear state estimation.
 *
 * Performs state prediction and measurement correction using externally
 * evaluated nonlinear models and their corresponding Jacobians.
 *
 * Uses LDLT decomposition to calculate the Kalman gain without explicitly
 * inverting the innovation covariance matrix. The state covariance is
 * updated using the Joseph form to improve numerical stability.
 *
 * Supports configurable state dimensions, measurement dimensions,
 * initial state estimates, and covariance matrices.
 *
 * @note Nonlinear motion and measurement models must be evaluated externally
 * by the caller.
 */
class ExtendedKalmanFilter
{
public:

    /**
     * @brief Constructs an Extended Kalman Filter.
     *
     * Initializes the state vector and process noise covariance matrix
     * to zero. Initializes the state covariance and measurement noise
     * covariance matrices to identity matrices.
     *
     * @param dimensions_x Number of state variables.
     * @param dimensions_z Number of measurement variables.
     *
     * @throws std::invalid_argument If either dimension is non-positive.
     */
    ExtendedKalmanFilter(int dimensions_x, int dimensions_z);

    /**
     * @brief Performs the EKF prediction step.
     *
     * Updates the state estimate using the externally predicted state
     * and propagates the state covariance using the state transition
     * Jacobian and process noise covariance.
     *
     * P = FPF^T + Q
     *
     * @param predicted_state State vector evaluated using the nonlinear
     * state transition function.
     * @param transition_jacobian Jacobian of the nonlinear state transition
     * function with respect to the previous state.
     *
     * @throws std::invalid_argument If either argument has invalid
     * dimensions or contains non-finite values.
     * @throws std::runtime_error If the predicted covariance contains
     * non-finite values.
     */
    void predict(const Eigen::VectorXd& predicted_state, const Eigen::MatrixXd& transition_jacobian);

    /**
     * @brief Performs the EKF measurement correction step.
     *
     * Calculates the measurement innovation as the difference between
     * the actual measurement and the predicted measurement, then delegates
     * the correction to updateFromInnovation().
     *
     * y = z - h(x)
     *
     * @param measurement Actual measurement vector.
     * @param predicted_measurement Measurement vector evaluated using
     * the nonlinear measurement function.
     * @param measurement_jacobian Jacobian of the nonlinear measurement
     * function with respect to the predicted state.
     *
     * @throws std::invalid_argument If any argument has invalid dimensions,
     * contains non-finite values, or produces a non-finite innovation.
     * @throws std::runtime_error If the innovation covariance is non-finite,
     * cannot be successfully decomposed as positive definite, or the
     * correction produces non-finite values.
     *
     * @note For measurements requiring specialized innovation handling,
     * such as angular normalization, use updateFromInnovation() instead.
     */
    void update(const Eigen::VectorXd& measurement, const Eigen::VectorXd& predicted_measurement, const Eigen::MatrixXd& measurement_jacobian);

    /**
     * @brief Performs the EKF correction step using a precomputed innovation.
     *
     * Calculates the innovation covariance and Kalman gain, corrects
     * the state estimate, and updates the state covariance using the
     * Joseph form.
     *
     * The innovation covariance is calculated as:
     *
     * S = HPH^T + R
     *
     * The Kalman gain is calculated as:
     *
     * K = PH^TS^{-1}
     *
     * The corrected state is calculated as:
     *
     * x = x + Ky
     *
     * The corrected covariance is calculated as:
     *
     * P = (I-KH)P(I-KH)^T + KRK^T
     *
     * @param innovation Precomputed measurement residual.
     * @param measurement_jacobian Jacobian of the nonlinear measurement
     * function with respect to the predicted state.
     *
     * @throws std::invalid_argument If either argument has invalid
     * dimensions or contains non-finite values.
     * @throws std::runtime_error If the innovation covariance is non-finite,
     * cannot be successfully decomposed as positive definite, or the
     * correction produces non-finite values.
     *
     * @note The caller is responsible for any required innovation
     * normalization or preprocessing.
     */
    void updateFromInnovation(const Eigen::VectorXd& innovation, const Eigen::MatrixXd& measurement_jacobian);

    /**
     * @brief Retrieves the current estimated state vector.
     * @return Constant reference to the state vector.
     */
    const Eigen::VectorXd& getState() const { return x_; };

    /**
     * @brief Retrieves the current state covariance matrix.
     * @return Constant reference to the state covariance matrix.
     */
    const Eigen::MatrixXd& getStateCovariance() const { return P_; };

    /**
     * @brief Retrieves the process noise covariance matrix.
     * @return Constant reference to the process noise covariance matrix.
     */
    const Eigen::MatrixXd& getProcessNoiseCovariance() const { return Q_; };

    /**
     * @brief Retrieves the measurement noise covariance matrix.
     * @return Constant reference to the measurement noise covariance matrix.
     */
    const Eigen::MatrixXd& getMeasurementNoiseCovariance() const { return R_; };

    /**
     * @brief Sets the estimated state vector.
     *
     * @param state New estimated state vector.
     *
     * @throws std::invalid_argument If the state vector has invalid
     * dimensions or contains non-finite values.
     */
    void setState(const Eigen::VectorXd& state);

    /**
     * @brief Sets the state covariance matrix.
     *
     * Validates the supplied covariance matrix and enforces symmetry
     * before storing it.
     *
     * @param covariance New symmetric positive semidefinite state
     * covariance matrix.
     *
     * @throws std::invalid_argument If the covariance matrix has invalid
     * dimensions or fails the positive semidefinite validation.
     */
    void setStateCovariance(const Eigen::MatrixXd& covariance);

    /**
     * @brief Sets the process noise covariance matrix.
     *
     * Configures the uncertainty associated with the state prediction
     * model. Validates the supplied matrix and enforces symmetry
     * before storing it.
     *
     * @param process_noise_covariance New symmetric positive semidefinite
     * process noise covariance matrix.
     *
     * @throws std::invalid_argument If the covariance matrix has invalid
     * dimensions or fails the positive semidefinite validation.
     */
    void setProcessNoiseCovariance(const Eigen::MatrixXd& process_noise_covariance);

    /**
     * @brief Sets the measurement noise covariance matrix.
     *
     * Configures the uncertainty associated with measurement noise.
     * Validates the supplied matrix and enforces symmetry before
     * storing it.
     *
     * @param measurement_noise_covariance New symmetric positive definite
     * measurement noise covariance matrix.
     *
     * @throws std::invalid_argument If the covariance matrix has invalid
     * dimensions or fails the positive definite validation.
     */
    void setMeasurementNoiseCovariance(const Eigen::MatrixXd& measurement_noise_covariance);

private:

    // Current estimated state vector with dimensions n x 1.
    Eigen::VectorXd x_;

    // State covariance matrix with dimensions n x n.
    Eigen::MatrixXd P_;

    // Process noise covariance matrix with dimensions n x n.
    Eigen::MatrixXd Q_;

    // Measurement noise covariance matrix with dimensions m x m.
    Eigen::MatrixXd R_;

    // Number of state variables (n).
    int dimensions_x_;

    // Number of measurement variables (m).
    int dimensions_z_;

    /**
     * @brief Determines whether a matrix is symmetric positive semidefinite.
     *
     * Verifies that the matrix is non-empty, square, finite, and
     * approximately symmetric. Uses a self-adjoint eigensolver to
     * determine whether all eigenvalues are non-negative within a
     * scale-relative numerical tolerance.
     *
     * @param matrix Matrix to validate.
     * @return True if the matrix satisfies the positive semidefinite
     * validation; otherwise, false.
     */
    static bool isPositiveSemidefinite(const Eigen::MatrixXd& matrix);

    /**
     * @brief Determines whether a matrix is symmetric positive definite.
     *
     * Verifies that the matrix is non-empty, square, finite, and
     * approximately symmetric. Uses LLT Cholesky decomposition to
     * determine positive definiteness.
     *
     * @param matrix Matrix to validate.
     * @return True if the matrix satisfies the positive definite
     * validation; otherwise, false.
     */
    static bool isPositiveDefinite(const Eigen::MatrixXd& matrix);
};

#endif