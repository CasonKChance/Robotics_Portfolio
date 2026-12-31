#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <Eigen/Dense>

/**
 * @brief Implements a discrete-time Kalman Filter for linear state estimation.
 *
 * Performs state prediction and measurement correction using linear state
 * transition and measurement models. Supports prediction with or without
 * external control inputs.
 *
 * Uses LDLT decomposition to calculate the Kalman gain without explicitly
 * inverting the innovation covariance matrix. The state covariance is
 * updated using the Joseph form to improve numerical stability.
 *
 * Supports configurable state dimensions, measurement dimensions,
 * system model matrices, and noise covariance matrices.
 */
class KalmanFilter {
public:

    /**
     * @brief Constructs a Kalman Filter.
     *
     * Initializes the state vector, process noise covariance matrix, and
     * measurement function to zero. Initializes the state covariance,
     * state transition function, and measurement noise covariance
     * matrices to identity matrices.
     *
     * @param dimensions_x Number of state variables.
     * @param dimensions_z Number of measurement variables.
     *
     * @throws std::invalid_argument If either dimension is non-positive.
     *
     * @note The measurement function must be explicitly configured using
     * setMeasurementFunction() before performing a measurement correction.
     */
    KalmanFilter(int dimensions_x, int dimensions_z);

    /**
     * @brief Performs the Kalman Filter prediction step without control input.
     *
     * Propagates the state estimate using the linear state transition
     * function and propagates the state covariance using the process
     * noise covariance.
     *
     * The predicted state is calculated as:
     *
     * x = Fx
     *
     * The predicted covariance is calculated as:
     *
     * P = FPF^T + Q
     *
     * Symmetry of the state covariance matrix is enforced after prediction.
     */
    void predict();

    /**
     * @brief Performs the Kalman Filter prediction step with control input.
     *
     * Propagates the state estimate using the linear state transition
     * function and the supplied control input. Propagates the state
     * covariance using the process noise covariance.
     *
     * The predicted state is calculated as:
     *
     * x = Fx + Bu
     *
     * The predicted covariance is calculated as:
     *
     * P = FPF^T + Q
     *
     * @param control_input Control input vector.
     * @param control_function Control input matrix mapping the control
     * input into the state space.
     *
     * @throws std::invalid_argument If the control input is empty,
     * either argument contains non-finite values, or the control
     * function has invalid dimensions.
     *
     * @note Control input uncertainty is not propagated separately.
     * Any associated uncertainty should be incorporated into the
     * process noise covariance matrix.
     */
    void predict(const Eigen::VectorXd& control_input, const Eigen::MatrixXd& control_function);

    /**
     * @brief Performs the Kalman Filter measurement correction step.
     *
     * Calculates the measurement innovation, innovation covariance,
     * and Kalman gain. Corrects the state estimate and updates the
     * state covariance using the Joseph form.
     *
     * The measurement innovation is calculated as:
     *
     * y = z - Hx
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
     * @param measurement Actual measurement vector.
     *
     * @throws std::invalid_argument If the measurement vector has
     * invalid dimensions or contains non-finite values.
     * @throws std::logic_error If the measurement function has not
     * been explicitly configured.
     * @throws std::runtime_error If the innovation covariance cannot
     * be successfully decomposed as positive definite.
     */
    void update(const Eigen::VectorXd& measurement);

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
     * @brief Retrieves the state transition function.
     * @return Constant reference to the state transition matrix.
     */
    const Eigen::MatrixXd& getStateTransitionFunction() const { return F_; };

    /**
     * @brief Retrieves the process noise covariance matrix.
     * @return Constant reference to the process noise covariance matrix.
     */
    const Eigen::MatrixXd& getProcessNoiseCovariance() const { return Q_; };

    /**
     * @brief Retrieves the measurement function.
     * @return Constant reference to the measurement matrix.
     */
    const Eigen::MatrixXd& getMeasurementFunction() const { return H_; };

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
     * @brief Sets the linear state transition function.
     *
     * Configures the matrix that describes how the state evolves
     * between consecutive prediction steps.
     *
     * @param transition_function New state transition matrix.
     *
     * @throws std::invalid_argument If the state transition matrix has
     * invalid dimensions or contains non-finite values.
     */
    void setStateTransitionFunction(const Eigen::MatrixXd& transition_function);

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
     * @brief Sets the linear measurement function.
     *
     * Configures the matrix that maps the estimated state vector into
     * the measurement space. Marks the measurement function as configured,
     * enabling subsequent measurement corrections.
     *
     * @param measurement_function New measurement matrix.
     *
     * @throws std::invalid_argument If the measurement matrix has
     * invalid dimensions or contains non-finite values.
     */
    void setMeasurementFunction(const Eigen::MatrixXd& measurement_function);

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

    // Linear state transition matrix with dimensions n x n.
    Eigen::MatrixXd F_;

    // Process noise covariance matrix with dimensions n x n.
    Eigen::MatrixXd Q_;

    // Linear measurement matrix with dimensions m x n.
    Eigen::MatrixXd H_;

    // Measurement noise covariance matrix with dimensions m x m.
    Eigen::MatrixXd R_;

    // Number of state variables (n).
    int dimensions_x_;

    // Number of measurement variables (m).
    int dimensions_z_;

    // Indicates whether the measurement function has been explicitly configured.
    bool measurement_function_configured_{false};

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