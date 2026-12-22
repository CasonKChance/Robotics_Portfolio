#include <ExtendedKalmanFilter/ExtendedKalmanFilter.h>

#include <gtest/gtest.h>
#include <Eigen/Eigenvalues>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

constexpr double kTolerance = 1e-10;
constexpr double kPi = 3.14159265358979323846;

// Compare absolute error entry by entry, including expected zero entries.
void expectMatrixNear(const Eigen::MatrixXd& actual,
                      const Eigen::MatrixXd& expected,
                      double tolerance = kTolerance)
{
    ASSERT_EQ(actual.rows(), expected.rows());
    ASSERT_EQ(actual.cols(), expected.cols());
    for (Eigen::Index row = 0; row < expected.rows(); ++row) {
        for (Eigen::Index col = 0; col < expected.cols(); ++col) {
            EXPECT_NEAR(actual(row, col), expected(row, col), tolerance)
                << "Entry (" << row << ", " << col << ")";
        }
    }
}

void expectCovarianceValid(const Eigen::MatrixXd& covariance)
{
    ASSERT_EQ(covariance.rows(), covariance.cols());
    ASSERT_GT(covariance.rows(), 0);
    ASSERT_TRUE(covariance.allFinite());
    expectMatrixNear(covariance, covariance.transpose());

    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(
        covariance, Eigen::EigenvaluesOnly);
    ASSERT_EQ(solver.info(), Eigen::Success);
    EXPECT_GE(solver.eigenvalues().minCoeff(), -kTolerance);
}

Eigen::VectorXd scalarVector(double value)
{
    return Eigen::VectorXd::Constant(1, value);
}

Eigen::MatrixXd scalarMatrix(double value)
{
    return Eigen::MatrixXd::Constant(1, 1, value);
}

Eigen::RowVector2d positionJacobian()
{
    return Eigen::RowVector2d(1.0, 0.0);
}

class ExtendedKalmanFilterTest : public ::testing::Test {
protected:
    ExtendedKalmanFilter filter{2, 1};

    void configurePrediction()
    {
        filter.setState(Eigen::Vector2d(2.0, 0.0));
        Eigen::Matrix2d P;
        P << 2.0, 0.5,
             0.5, 1.0;
        Eigen::Matrix2d Q;
        Q << 0.1, 0.02,
             0.02, 0.2;
        filter.setStateCovariance(P);
        filter.setProcessNoiseCovariance(Q);
    }
};

// -----------------------------------------------------------------------------
// Construction and initialization
// -----------------------------------------------------------------------------

TEST(ExtendedKalmanFilterConstructorTest, InitializesWithExpectedDefaults)
{
    ExtendedKalmanFilter filter(3, 2);
    expectMatrixNear(filter.getState(), Eigen::Vector3d::Zero());
    expectMatrixNear(filter.getStateCovariance(), Eigen::Matrix3d::Identity());

    // Q defaults to zero; R defaults to identity.
    // Test their effects through the public API rather than private members.
    filter.predict(Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
    expectMatrixNear(filter.getStateCovariance(), Eigen::Matrix3d::Identity());

    Eigen::Matrix<double, 2, 3> H;
    H << 1.0, 0.0, 0.0,
         0.0, 1.0, 0.0;
    filter.update(Eigen::Vector2d(2.0, 4.0), Eigen::Vector2d::Zero(), H);

    expectMatrixNear(filter.getState(), Eigen::Vector3d(1.0, 2.0, 0.0));
    Eigen::Matrix3d expectedP = Eigen::Matrix3d::Identity();
    expectedP(0, 0) = 0.5;
    expectedP(1, 1) = 0.5;
    expectMatrixNear(filter.getStateCovariance(), expectedP);
}

TEST(ExtendedKalmanFilterConstructorTest, RejectsNonPositiveDimensions)
{
    EXPECT_THROW((ExtendedKalmanFilter{0, 1}), std::invalid_argument);
    EXPECT_THROW((ExtendedKalmanFilter{1, 0}), std::invalid_argument);
    EXPECT_THROW((ExtendedKalmanFilter{-1, 1}), std::invalid_argument);
    EXPECT_THROW((ExtendedKalmanFilter{1, -1}), std::invalid_argument);
}

// -----------------------------------------------------------------------------
// Setters and input validation
// -----------------------------------------------------------------------------

TEST_F(ExtendedKalmanFilterTest, SettersStoreConfiguredValues)
{
    const Eigen::Vector2d x(2.0, -1.0);
    Eigen::Matrix2d P, Q;
    P << 3.0, -0.5, -0.5, 2.0;
    Q << 0.4, 0.1, 0.1, 0.2;

    filter.setState(x);
    filter.setStateCovariance(P);
    filter.setProcessNoiseCovariance(Q);
    filter.setMeasurementNoiseCovariance(scalarMatrix(0.25));

    expectMatrixNear(filter.getState(), x);
    expectMatrixNear(filter.getStateCovariance(), P);

    filter.predict(x, Eigen::Matrix2d::Identity());
    Eigen::Matrix2d expectedP;
    expectedP << 3.4, -0.4, -0.4, 2.2;
    expectMatrixNear(filter.getStateCovariance(), expectedP);

    // K = [3.4, -0.4]^T / (3.4 + 0.25), y = 1.
    filter.update(scalarVector(3.0), scalarVector(2.0), positionJacobian());
    expectMatrixNear(filter.getState(),
                     Eigen::Vector2d(2.0 + 68.0 / 73.0, -1.0 - 8.0 / 73.0));
}

TEST_F(ExtendedKalmanFilterTest, SettersRejectIncorrectDimensions)
{
    EXPECT_THROW(filter.setState(Eigen::VectorXd::Zero(1)), std::invalid_argument);
    EXPECT_THROW(filter.setState(Eigen::VectorXd::Zero(3)), std::invalid_argument);

    for (const Eigen::MatrixXd& bad : {Eigen::MatrixXd::Zero(1, 2).eval(),
                                      Eigen::MatrixXd::Zero(2, 1).eval(),
                                      Eigen::MatrixXd::Zero(3, 3).eval()}) {
        EXPECT_THROW(filter.setStateCovariance(bad), std::invalid_argument);
        EXPECT_THROW(filter.setProcessNoiseCovariance(bad), std::invalid_argument);
    }
    EXPECT_THROW(filter.setMeasurementNoiseCovariance(Eigen::Matrix2d::Identity()), std::invalid_argument);
    EXPECT_THROW(filter.setMeasurementNoiseCovariance(Eigen::MatrixXd::Zero(1, 2)), std::invalid_argument);
}

TEST_F(ExtendedKalmanFilterTest, SettersRejectNonFiniteValues)
{
    for (double value : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
        const Eigen::Vector2d x(value, 0.0);
        Eigen::Matrix2d matrix = Eigen::Matrix2d::Identity();
        matrix(0, 0) = value;

        EXPECT_THROW(filter.setState(x), std::invalid_argument);
        EXPECT_THROW(filter.setStateCovariance(matrix), std::invalid_argument);
        EXPECT_THROW(filter.setProcessNoiseCovariance(matrix), std::invalid_argument);
        EXPECT_THROW(filter.setMeasurementNoiseCovariance(scalarMatrix(value)), std::invalid_argument);
    }
}

TEST_F(ExtendedKalmanFilterTest, StateAndProcessCovariancesAcceptSingularPositiveSemidefiniteMatrices)
{
    Eigen::Matrix2d rankOne;
    rankOne << 1.0, 1.0,
               1.0, 1.0;
    EXPECT_NO_THROW(filter.setStateCovariance(rankOne));
    EXPECT_NO_THROW(filter.setProcessNoiseCovariance(rankOne));
    expectMatrixNear(filter.getStateCovariance(), rankOne);

    filter.predict(Eigen::Vector2d::Zero(), Eigen::Matrix2d::Identity());
    expectMatrixNear(filter.getStateCovariance(), 2.0 * rankOne);
    expectCovarianceValid(filter.getStateCovariance());

    EXPECT_NO_THROW(filter.setStateCovariance(Eigen::Matrix2d::Zero()));
    EXPECT_NO_THROW(filter.setProcessNoiseCovariance(Eigen::Matrix2d::Zero()));
    filter.predict(Eigen::Vector2d::Zero(), Eigen::Matrix2d::Identity());
    expectMatrixNear(filter.getStateCovariance(), Eigen::Matrix2d::Zero());
}

TEST_F(ExtendedKalmanFilterTest, StateAndProcessCovariancesRejectIndefiniteAndAsymmetricMatrices)
{
    Eigen::Matrix2d indefinite, asymmetric, negative;
    indefinite << 1.0, 2.0, 2.0, 1.0; // eigenvalues 3 and -1
    asymmetric << 1.0, 0.5, 0.0, 1.0;
    negative << -1.0, 0.0, 0.0, 1.0;
    for (const Eigen::Matrix2d& bad : {indefinite, asymmetric, negative}) {
        EXPECT_THROW(filter.setStateCovariance(bad), std::invalid_argument);
        EXPECT_THROW(filter.setProcessNoiseCovariance(bad), std::invalid_argument);
    }
}

TEST(ExtendedKalmanFilterCovarianceTest, MeasurementCovarianceRequiresPositiveDefiniteMatrix)
{
    ExtendedKalmanFilter filter(2, 2);
    Eigen::Matrix2d valid, singular, indefinite, asymmetric;
    valid << 2.0, -0.5, -0.5, 1.0;
    singular << 1.0, 1.0, 1.0, 1.0;
    indefinite << 1.0, 2.0, 2.0, 1.0;
    asymmetric << 1.0, 0.2, 0.0, 1.0;

    EXPECT_NO_THROW(filter.setMeasurementNoiseCovariance(valid));
    EXPECT_THROW(filter.setMeasurementNoiseCovariance(singular), std::invalid_argument);
    EXPECT_THROW(filter.setMeasurementNoiseCovariance(indefinite), std::invalid_argument);
    EXPECT_THROW(filter.setMeasurementNoiseCovariance(asymmetric), std::invalid_argument);
    EXPECT_THROW(filter.setMeasurementNoiseCovariance(Eigen::Matrix2d::Zero()), std::invalid_argument);
    EXPECT_THROW(filter.setMeasurementNoiseCovariance(-Eigen::Matrix2d::Identity()), std::invalid_argument);

    // The original R is preserved: S = [[3, -0.5], [-0.5, 2]].
    filter.update(Eigen::Vector2d(1.0, 2.0),
                  Eigen::Vector2d::Zero(), Eigen::Matrix2d::Identity());
    expectMatrixNear(filter.getState(), Eigen::Vector2d(12.0 / 23.0, 26.0 / 23.0));
}

TEST_F(ExtendedKalmanFilterTest, RejectedSettersPreserveExistingValues)
{
    configurePrediction();
    filter.setMeasurementNoiseCovariance(scalarMatrix(0.25));
    ExtendedKalmanFilter reference = filter;
    const Eigen::VectorXd x = filter.getState();
    const Eigen::MatrixXd P = filter.getStateCovariance();

    EXPECT_THROW(filter.setState(Eigen::VectorXd::Zero(3)), std::invalid_argument);
    EXPECT_THROW(filter.setStateCovariance(-Eigen::Matrix2d::Identity()), std::invalid_argument);
    EXPECT_THROW(filter.setProcessNoiseCovariance(-Eigen::Matrix2d::Identity()), std::invalid_argument);
    EXPECT_THROW(filter.setMeasurementNoiseCovariance(scalarMatrix(0.0)), std::invalid_argument);

    expectMatrixNear(filter.getState(), x);
    expectMatrixNear(filter.getStateCovariance(), P);

    // Verify that the previous Q and R also remain effective.
    filter.predict(x, Eigen::Matrix2d::Identity());
    reference.predict(x, Eigen::Matrix2d::Identity());
    filter.update(scalarVector(3.0), scalarVector(x(0)), positionJacobian());
    reference.update(scalarVector(3.0), scalarVector(x(0)), positionJacobian());
    expectMatrixNear(filter.getState(), reference.getState());
    expectMatrixNear(filter.getStateCovariance(), reference.getStateCovariance());
}

// -----------------------------------------------------------------------------
// Prediction
// -----------------------------------------------------------------------------

TEST_F(ExtendedKalmanFilterTest, IdentityPredictionLeavesStateAndCovarianceUnchanged)
{
    filter.setState(Eigen::Vector2d(3.0, -2.0));
    filter.predict(filter.getState(), Eigen::Matrix2d::Identity());
    expectMatrixNear(filter.getState(), Eigen::Vector2d(3.0, -2.0));
    expectMatrixNear(filter.getStateCovariance(), Eigen::Matrix2d::Identity());
}

TEST_F(ExtendedKalmanFilterTest, PredictsNonlinearStateAndPropagatesCovarianceWithJacobian)
{
    configurePrediction();

    // f(x) = [x0^2 + x1, sin(x1)]^T, evaluated at x = [2, 0]^T.
    const Eigen::VectorXd x = filter.getState();
    const Eigen::Vector2d predictedState(x(0) * x(0) + x(1), std::sin(x(1)));
    Eigen::Matrix2d F;
    F << 2.0 * x(0), 1.0,
         0.0, std::cos(x(1));

    filter.predict(predictedState, F);

    // f(x) = [4, 0]^T, whereas F*x = [8, 0]^T.
    Eigen::Matrix2d expectedP;
    expectedP << 37.1, 3.02,
                 3.02, 1.2;
    expectMatrixNear(filter.getState(), Eigen::Vector2d(4.0, 0.0));
    expectMatrixNear(filter.getStateCovariance(), expectedP);
    expectCovarianceValid(filter.getStateCovariance());
}

TEST(ExtendedKalmanFilterPredictionTest, UsesNewTransitionJacobianAtEachPrediction)
{
    ExtendedKalmanFilter filter(1, 1);
    filter.setState(scalarVector(2.0));

    // f(x) = x^2, F = 2*x; Q = 0, P0 = 1.
    for (int k = 0; k < 2; ++k) {
        const double x = filter.getState()(0);
        filter.predict(scalarVector(x * x), scalarMatrix(2.0 * x));
        if (k == 0) {
            EXPECT_NEAR(filter.getState()(0), 4.0, kTolerance);
            EXPECT_NEAR(filter.getStateCovariance()(0, 0), 16.0, kTolerance);
        } else {
            EXPECT_NEAR(filter.getState()(0), 16.0, kTolerance);
            EXPECT_NEAR(filter.getStateCovariance()(0, 0), 1024.0, kTolerance);
        }
    }
}

TEST_F(ExtendedKalmanFilterTest, RejectsInvalidPredictionDimensionsWithoutChangingFilter)
{
    configurePrediction();
    const Eigen::VectorXd x = filter.getState();
    const Eigen::MatrixXd P = filter.getStateCovariance();

    EXPECT_THROW(filter.predict(Eigen::VectorXd(0), Eigen::Matrix2d::Identity()), std::invalid_argument);
    EXPECT_THROW(filter.predict(Eigen::Vector3d::Zero(), Eigen::Matrix2d::Identity()), std::invalid_argument);
    EXPECT_THROW(filter.predict(Eigen::Vector2d::Zero(), Eigen::MatrixXd::Zero(1, 2)), std::invalid_argument);
    EXPECT_THROW(filter.predict(Eigen::Vector2d::Zero(), Eigen::MatrixXd::Zero(2, 3)), std::invalid_argument);

    expectMatrixNear(filter.getState(), x);
    expectMatrixNear(filter.getStateCovariance(), P);
}

TEST_F(ExtendedKalmanFilterTest, RejectsNonFinitePredictedStateAndTransitionJacobian)
{
    configurePrediction();
    const Eigen::VectorXd x = filter.getState();
    const Eigen::MatrixXd P = filter.getStateCovariance();

    for (double value : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
        const Eigen::Vector2d badState(value, 1.0);
        Eigen::Matrix2d badF = Eigen::Matrix2d::Identity();
        badF(0, 1) = value;

        EXPECT_THROW(filter.predict(badState, Eigen::Matrix2d::Identity()), std::invalid_argument);
        EXPECT_THROW(filter.predict(Eigen::Vector2d::Zero(), badF), std::invalid_argument);
    }
    expectMatrixNear(filter.getState(), x);
    expectMatrixNear(filter.getStateCovariance(), P);
}

TEST_F(ExtendedKalmanFilterTest, RepeatedPredictionsAccumulateProcessUncertainty)
{
    const Eigen::Vector2d x(1.0, 2.0);
    filter.setState(x);
    Eigen::Matrix2d Q;
    Q << 0.2, 0.05, 0.05, 0.1;
    filter.setProcessNoiseCovariance(Q);

    // F = I, so P_k = P_0 + kQ.
    for (int i = 0; i < 10; ++i) {
        filter.predict(x, Eigen::Matrix2d::Identity());
    }

    Eigen::Matrix2d expectedP;
    expectedP << 3.0, 0.5, 0.5, 2.0;
    expectMatrixNear(filter.getState(), x);
    expectMatrixNear(filter.getStateCovariance(), expectedP);
}

// -----------------------------------------------------------------------------
// Measurement updates
// -----------------------------------------------------------------------------

TEST(ExtendedKalmanFilterScalarTest, MatchesHandCalculatedNonlinearExtendedKalmanFilter)
{
    ExtendedKalmanFilter filter(1, 1);
    filter.setState(scalarVector(2.0));
    filter.setStateCovariance(scalarMatrix(0.25));
    filter.setProcessNoiseCovariance(scalarMatrix(0.5));
    filter.setMeasurementNoiseCovariance(scalarMatrix(2.0));

    // f(x, u) = x^2 + u; u = 1, F = 2*x = 4.
    filter.predict(scalarVector(5.0), scalarMatrix(4.0));
    EXPECT_NEAR(filter.getState()(0), 5.0, kTolerance);
    EXPECT_NEAR(filter.getStateCovariance()(0, 0), 4.5, kTolerance);

    // h(x) = x^2; h(5) = 25, H = 10, z = 28.
    // y = 3, S = 452, K = 45/452.
    // H*x = 50 is deliberately different from h(x).
    filter.update(scalarVector(28.0), scalarVector(25.0), scalarMatrix(10.0));

    EXPECT_NEAR(filter.getState()(0), 5.0 + 135.0 / 452.0, kTolerance);
    EXPECT_NEAR(filter.getStateCovariance()(0, 0), 9.0 / 452.0, kTolerance);
    expectCovarianceValid(filter.getStateCovariance());
}

TEST(ExtendedKalmanFilterScalarTest, UsesNewMeasurementJacobianAtEachUpdate)
{
    ExtendedKalmanFilter filter(1, 1);
    filter.setState(scalarVector(1.0));

    // h(x) = x^2; initially H = 2, P = R = 1.
    filter.update(scalarVector(3.5), scalarVector(1.0), scalarMatrix(2.0));
    EXPECT_NEAR(filter.getState()(0), 2.0, kTolerance);
    EXPECT_NEAR(filter.getStateCovariance()(0, 0), 0.2, kTolerance);

    // At x = 2, h(x) = 4 and H = 4. S = 4.2; K = 4/21.
    filter.update(scalarVector(5.0), scalarVector(4.0), scalarMatrix(4.0));
    EXPECT_NEAR(filter.getState()(0), 2.0 + 4.0 / 21.0, kTolerance);
    EXPECT_NEAR(filter.getStateCovariance()(0, 0), 1.0 / 21.0, kTolerance);
}

TEST_F(ExtendedKalmanFilterTest, PositionMeasurementAlsoCorrectsVelocityAfterPrediction)
{
    filter.setState(Eigen::Vector2d(0.0, 1.0));
    Eigen::Matrix2d F;
    F << 1.0, 1.0, 0.0, 1.0;
    filter.predict(Eigen::Vector2d(1.0, 1.0), F);

    Eigen::Matrix2d predictedP;
    predictedP << 2.0, 1.0, 1.0, 1.0;
    expectMatrixNear(filter.getStateCovariance(), predictedP);

    filter.update(scalarVector(2.0), scalarVector(1.0), positionJacobian());
    Eigen::Matrix2d expectedP;
    expectedP << 2.0 / 3.0, 1.0 / 3.0,
                 1.0 / 3.0, 2.0 / 3.0;
    expectMatrixNear(filter.getState(), Eigen::Vector2d(5.0 / 3.0, 4.0 / 3.0));
    expectMatrixNear(filter.getStateCovariance(), expectedP);
    expectCovarianceValid(filter.getStateCovariance());
}

TEST_F(ExtendedKalmanFilterTest, PositionMeasurementDoesNotCorrectUncorrelatedVelocity)
{
    filter.setState(Eigen::Vector2d(1.0, 3.0));
    filter.update(scalarVector(5.0), scalarVector(1.0), positionJacobian());

    expectMatrixNear(filter.getState(), Eigen::Vector2d(3.0, 3.0));
    Eigen::Matrix2d expectedP;
    expectedP << 0.5, 0.0, 0.0, 1.0;
    expectMatrixNear(filter.getStateCovariance(), expectedP);
}

TEST_F(ExtendedKalmanFilterTest, ZeroNonlinearInnovationLeavesStateUnchangedButReducesCovariance)
{
    filter.setState(Eigen::Vector2d(2.0, 3.0));
    // h(x) = x0^2; z = h(x) = 4, H = [4, 0].
    filter.update(scalarVector(4.0), scalarVector(4.0), Eigen::RowVector2d(4.0, 0.0));

    expectMatrixNear(filter.getState(), Eigen::Vector2d(2.0, 3.0));
    Eigen::Matrix2d expectedP = Eigen::Matrix2d::Identity();
    expectedP(0, 0) = 1.0 / 17.0;
    expectMatrixNear(filter.getStateCovariance(), expectedP);
}

TEST(ExtendedKalmanFilterMeasurementTest, HandlesMultipleCorrelatedMeasurements)
{
    ExtendedKalmanFilter filter(3, 2);
    Eigen::Matrix3d P;
    P << 2.0, 0.0, 1.0,
         0.0, 3.0, 1.0,
         1.0, 1.0, 2.0;
    Eigen::Matrix<double, 2, 3> H;
    H << 1.0, 0.0, 0.0,
         0.0, 1.0, 0.0;
    Eigen::Matrix2d R;
    R << 1.0, 0.5, 0.5, 1.0;

    filter.setStateCovariance(P);
    filter.setMeasurementNoiseCovariance(R);
    filter.update(Eigen::Vector2d(1.0, 2.0), Eigen::Vector2d::Zero(), H);

    const Eigen::Vector3d expectedX(24.0 / 47.0, 66.0 / 47.0, 34.0 / 47.0);
    Eigen::Matrix3d expectedP;
    expectedP << 30.0, 12.0, 19.0,
                 12.0, 33.0, 17.0,
                 19.0, 17.0, 70.0;
    expectedP /= 47.0;
    expectMatrixNear(filter.getState(), expectedX);
    expectMatrixNear(filter.getStateCovariance(), expectedP);
    expectCovarianceValid(filter.getStateCovariance());
}

TEST(ExtendedKalmanFilterMeasurementTest, SupportsMoreMeasurementsThanStateVariables)
{
    ExtendedKalmanFilter filter(1, 2);
    const Eigen::Vector2d H(1.0, 1.0);
    filter.update(Eigen::Vector2d(2.0, 4.0), Eigen::Vector2d::Zero(), H);

    EXPECT_NEAR(filter.getState()(0), 2.0, kTolerance);
    EXPECT_NEAR(filter.getStateCovariance()(0, 0), 1.0 / 3.0, kTolerance);
}

TEST_F(ExtendedKalmanFilterTest, ZeroMeasurementJacobianIsValid)
{
    // A nonlinear sensor may have a zero derivative at the current estimate.
    filter.setState(Eigen::Vector2d(0.0, -1.0));
    EXPECT_NO_THROW(filter.update(scalarVector(100.0), scalarVector(0.0),
                                  Eigen::RowVector2d::Zero()));
    expectMatrixNear(filter.getState(), Eigen::Vector2d(0.0, -1.0));
    expectMatrixNear(filter.getStateCovariance(), Eigen::Matrix2d::Identity());
}

TEST_F(ExtendedKalmanFilterTest, RejectsInvalidUpdateDimensionsWithoutChangingFilter)
{
    configurePrediction();
    const Eigen::VectorXd x = filter.getState();
    const Eigen::MatrixXd P = filter.getStateCovariance();
    const Eigen::RowVector2d H = positionJacobian();

    EXPECT_THROW(filter.update(Eigen::VectorXd(0), scalarVector(0.0), H), std::invalid_argument);
    EXPECT_THROW(filter.update(Eigen::Vector2d::Zero(), scalarVector(0.0), H), std::invalid_argument);
    EXPECT_THROW(filter.update(scalarVector(0.0), Eigen::VectorXd(0), H), std::invalid_argument);
    EXPECT_THROW(filter.update(scalarVector(0.0), Eigen::Vector2d::Zero(), H), std::invalid_argument);
    EXPECT_THROW(filter.update(scalarVector(0.0), scalarVector(0.0), Eigen::Matrix2d::Identity()), std::invalid_argument);
    EXPECT_THROW(filter.update(scalarVector(0.0), scalarVector(0.0), Eigen::MatrixXd::Zero(1, 3)), std::invalid_argument);

    expectMatrixNear(filter.getState(), x);
    expectMatrixNear(filter.getStateCovariance(), P);
}

TEST_F(ExtendedKalmanFilterTest, RejectsNonFiniteMeasurementPredictionAndJacobian)
{
    const Eigen::VectorXd x = filter.getState();
    const Eigen::MatrixXd P = filter.getStateCovariance();
    const Eigen::RowVector2d H = positionJacobian();

    for (double value : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
        const Eigen::RowVector2d badH(value, 0.0);
        EXPECT_THROW(filter.update(scalarVector(value), scalarVector(0.0), H), std::invalid_argument);
        EXPECT_THROW(filter.update(scalarVector(0.0), scalarVector(value), H), std::invalid_argument);
        EXPECT_THROW(filter.update(scalarVector(0.0), scalarVector(0.0), badH), std::invalid_argument);
    }
    expectMatrixNear(filter.getState(), x);
    expectMatrixNear(filter.getStateCovariance(), P);
}

TEST_F(ExtendedKalmanFilterTest, LargerMeasurementNoiseReducesCorrection)
{
    ExtendedKalmanFilter lowNoise(2, 1), highNoise(2, 1);
    const Eigen::RowVector2d H = positionJacobian();
    lowNoise.setMeasurementNoiseCovariance(scalarMatrix(0.1));
    highNoise.setMeasurementNoiseCovariance(scalarMatrix(10.0));

    lowNoise.update(scalarVector(5.0), scalarVector(0.0), H);
    highNoise.update(scalarVector(5.0), scalarVector(0.0), H);

    EXPECT_GT(lowNoise.getState()(0), highNoise.getState()(0));
    EXPECT_LT(lowNoise.getStateCovariance()(0, 0), highNoise.getStateCovariance()(0, 0));
    EXPECT_NEAR(lowNoise.getState()(0), 5.0 / 1.1, kTolerance);
    EXPECT_NEAR(highNoise.getState()(0), 5.0 / 11.0, kTolerance);
}

TEST_F(ExtendedKalmanFilterTest, LargerProcessNoiseIncreasesSubsequentMeasurementCorrection)
{
    ExtendedKalmanFilter lowNoise(2, 1), highNoise(2, 1);
    const Eigen::RowVector2d H = positionJacobian();
    highNoise.setProcessNoiseCovariance(3.0 * Eigen::Matrix2d::Identity());

    lowNoise.predict(Eigen::Vector2d::Zero(), Eigen::Matrix2d::Identity());
    highNoise.predict(Eigen::Vector2d::Zero(), Eigen::Matrix2d::Identity());
    lowNoise.update(scalarVector(5.0), scalarVector(0.0), H);
    highNoise.update(scalarVector(5.0), scalarVector(0.0), H);

    EXPECT_NEAR(lowNoise.getState()(0), 2.5, kTolerance);
    EXPECT_NEAR(highNoise.getState()(0), 4.0, kTolerance);
    EXPECT_GT(highNoise.getStateCovariance()(0, 0), lowNoise.getStateCovariance()(0, 0));
}

// -----------------------------------------------------------------------------
// Custom innovations
// -----------------------------------------------------------------------------

TEST_F(ExtendedKalmanFilterTest, ExplicitInnovationMatchesStandardUpdate)
{
    configurePrediction();
    ExtendedKalmanFilter reference = filter;
    const Eigen::VectorXd z = scalarVector(6.0);
    const Eigen::VectorXd predictedMeasurement = scalarVector(4.0);
    const Eigen::RowVector2d H(4.0, 0.0);

    reference.update(z, predictedMeasurement, H);
    filter.updateFromInnovation(z - predictedMeasurement, H);

    expectMatrixNear(filter.getState(), reference.getState());
    expectMatrixNear(filter.getStateCovariance(), reference.getStateCovariance());
}

TEST(ExtendedKalmanFilterInnovationTest, SupportsWrappedAngularInnovation)
{
    ExtendedKalmanFilter filter(1, 1);
    const double predictedHeading = 179.0 * kPi / 180.0;
    const double measuredHeading = -179.0 * kPi / 180.0;
    filter.setState(scalarVector(predictedHeading));

    // Normalize the residual outside the generic EKF.
    const double innovation = std::remainder(measuredHeading - predictedHeading, 2.0 * kPi);
    EXPECT_NEAR(innovation, 2.0 * kPi / 180.0, kTolerance);
    filter.updateFromInnovation(scalarVector(innovation), scalarMatrix(1.0));

    // K = 0.5, so heading moves by +1 degree. The EKF does not wrap its state.
    EXPECT_NEAR(filter.getState()(0), kPi, kTolerance);
    EXPECT_NEAR(filter.getStateCovariance()(0, 0), 0.5, kTolerance);
}

TEST_F(ExtendedKalmanFilterTest, RejectsInvalidCustomInnovationsWithoutChangingFilter)
{
    configurePrediction();
    const Eigen::VectorXd x = filter.getState();
    const Eigen::MatrixXd P = filter.getStateCovariance();
    const Eigen::RowVector2d H = positionJacobian();

    EXPECT_THROW(filter.updateFromInnovation(Eigen::VectorXd(0), H), std::invalid_argument);
    EXPECT_THROW(filter.updateFromInnovation(Eigen::Vector2d::Zero(), H), std::invalid_argument);
    EXPECT_THROW(filter.updateFromInnovation(scalarVector(0.0), Eigen::Matrix2d::Identity()), std::invalid_argument);

    for (double value : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(filter.updateFromInnovation(scalarVector(value), H), std::invalid_argument);
        EXPECT_THROW(filter.updateFromInnovation(scalarVector(0.0), Eigen::RowVector2d(value, 0.0)), std::invalid_argument);
    }
    expectMatrixNear(filter.getState(), x);
    expectMatrixNear(filter.getStateCovariance(), P);
}

// -----------------------------------------------------------------------------
// Repeated predict/update cycles and sensor fusion
// -----------------------------------------------------------------------------

TEST_F(ExtendedKalmanFilterTest, SequentialIndependentLinearMeasurementsMatchCombinedUpdate)
{
    // Equivalent for independent linear measurements with no intervening prediction.
    // Nonlinear updates that relinearize between observations need not be equivalent.
    ExtendedKalmanFilter combined(2, 2);
    const Eigen::Vector2d x(1.0, 2.0);
    Eigen::Matrix2d P;
    P << 2.0, 0.5, 0.5, 1.0;
    filter.setState(x);
    filter.setStateCovariance(P);
    combined.setState(x);
    combined.setStateCovariance(P);

    filter.setMeasurementNoiseCovariance(scalarMatrix(0.25));
    filter.update(scalarVector(1.5), scalarVector(filter.getState()(0)), positionJacobian());

    const Eigen::RowVector2d Hv(0.0, 1.0);
    filter.setMeasurementNoiseCovariance(scalarMatrix(0.04));
    filter.update(scalarVector(1.8), scalarVector(filter.getState()(1)), Hv);

    Eigen::Matrix2d R = Eigen::Matrix2d::Zero();
    R(0, 0) = 0.25;
    R(1, 1) = 0.04;
    combined.setMeasurementNoiseCovariance(R);
    combined.update(Eigen::Vector2d(1.5, 1.8), x, Eigen::Matrix2d::Identity());

    expectMatrixNear(filter.getState(), combined.getState());
    expectMatrixNear(filter.getStateCovariance(), combined.getStateCovariance());
}

TEST(ExtendedKalmanFilterSimulationTest, RepeatedNonlinearPredictionsAndUpdatesEstimateRobotPose)
{
    constexpr double dt = 0.1;
    constexpr double velocity = 1.0;
    constexpr double angularVelocity = 0.15;

    // State = [x, y, theta], measurement = [x, y].
    ExtendedKalmanFilter filter(3, 2);
    Eigen::Vector3d trueState(0.0, 0.0, 0.7);
    filter.setState(Eigen::Vector3d(0.3, -0.2, 0.4));
    filter.setStateCovariance(0.5 * Eigen::Matrix3d::Identity());

    Eigen::Matrix3d Q = Eigen::Matrix3d::Zero();
    Q.diagonal() << 1e-4, 1e-4, 1e-5;
    filter.setProcessNoiseCovariance(Q);
    filter.setMeasurementNoiseCovariance(0.04 * Eigen::Matrix2d::Identity());

    Eigen::Matrix<double, 2, 3> H;
    H << 1.0, 0.0, 0.0,
         0.0, 1.0, 0.0;

    // Deterministic, bounded position disturbance; not a statistical test.
    for (int k = 1; k <= 200; ++k) {
        SCOPED_TRACE(k);
        trueState(0) += dt * velocity * std::cos(trueState(2));
        trueState(1) += dt * velocity * std::sin(trueState(2));
        trueState(2) += dt * angularVelocity;

        const Eigen::Vector3d x = filter.getState();
        const Eigen::Vector3d predictedState(
            x(0) + dt * velocity * std::cos(x(2)),
            x(1) + dt * velocity * std::sin(x(2)),
            x(2) + dt * angularVelocity);

        Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
        F(0, 2) = -dt * velocity * std::sin(x(2));
        F(1, 2) = dt * velocity * std::cos(x(2));
        filter.predict(predictedState, F);

        EXPECT_TRUE(filter.getState().allFinite());
        expectCovarianceValid(filter.getStateCovariance());
        const double priorPositionVariance = filter.getStateCovariance()(0, 0);

        const Eigen::Vector2d z(
            trueState(0) + 0.15 * std::sin(1.7 * k),
            trueState(1) + 0.15 * std::cos(1.3 * k));
        const Eigen::Vector2d predictedMeasurement = filter.getState().head<2>();
        filter.update(z, predictedMeasurement, H);

        EXPECT_TRUE(filter.getState().allFinite());
        expectCovarianceValid(filter.getStateCovariance());
        EXPECT_LE(filter.getStateCovariance()(0, 0), priorPositionVariance + kTolerance);
    }

    EXPECT_NEAR(filter.getState()(0), trueState(0), 0.15);
    EXPECT_NEAR(filter.getState()(1), trueState(1), 0.15);
    EXPECT_NEAR(std::remainder(filter.getState()(2) - trueState(2), 2.0 * kPi), 0.0, 0.10);
}

} // namespace
