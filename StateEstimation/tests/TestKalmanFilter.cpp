#include <KalmanFilter/KalmanFilter.h>

#include <gtest/gtest.h>
#include <Eigen/Eigenvalues>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

constexpr double kTolerance = 1e-10;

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

class KalmanFilterTest : public ::testing::Test {
protected:
    KalmanFilter filter{2, 1};

    // Constant-velocity model with dt = 0.5 and nonzero process noise.
    void configurePrediction()
    {
        filter.setState(Eigen::Vector2d(1.0, 2.0));
        Eigen::Matrix2d P;
        P << 2.0, 0.5,
             0.5, 1.0;
        Eigen::Matrix2d F;
        F << 1.0, 0.5,
             0.0, 1.0;
        Eigen::Matrix2d Q;
        Q << 0.1, 0.02,
             0.02, 0.2;
        filter.setStateCovariance(P);
        filter.setStateTransitionFunction(F);
        filter.setProcessNoiseCovariance(Q);
    }

    void configurePositionMeasurement()
    {
        Eigen::RowVector2d H;
        H << 1.0, 0.0;
        filter.setMeasurementFunction(H);
    }
};

// -----------------------------------------------------------------------------
// Construction and initialization
// -----------------------------------------------------------------------------

TEST(KalmanFilterConstructorTest, InitializesAllMembersWithExpectedDefaults)
{
    KalmanFilter filter(3, 2);
    expectMatrixNear(filter.getState(), Eigen::VectorXd::Zero(3));
    expectMatrixNear(filter.getStateCovariance(), Eigen::MatrixXd::Identity(3, 3));
    expectMatrixNear(filter.getStateTransitionFunction(), Eigen::MatrixXd::Identity(3, 3));
    expectMatrixNear(filter.getProcessNoiseCovariance(), Eigen::MatrixXd::Zero(3, 3));
    expectMatrixNear(filter.getMeasurementFunction(), Eigen::MatrixXd::Zero(2, 3));
    expectMatrixNear(filter.getMeasurementNoiseCovariance(), Eigen::MatrixXd::Identity(2, 2));
}

TEST(KalmanFilterConstructorTest, RejectsNonPositiveDimensions)
{
    EXPECT_THROW((KalmanFilter{0, 1}), std::invalid_argument);
    EXPECT_THROW((KalmanFilter{1, 0}), std::invalid_argument);
    EXPECT_THROW((KalmanFilter{-1, 1}), std::invalid_argument);
    EXPECT_THROW((KalmanFilter{1, -1}), std::invalid_argument);
}

// -----------------------------------------------------------------------------
// Setters and input validation
// -----------------------------------------------------------------------------

TEST_F(KalmanFilterTest, SettersStoreConfiguredValues)
{
    const Eigen::Vector2d x(2.0, -1.0);
    Eigen::Matrix2d P, F, Q;
    P << 3.0, -0.5, -0.5, 2.0;
    F << 1.0, 0.2, 0.0, 1.0;
    Q << 0.4, 0.1, 0.1, 0.2;
    Eigen::RowVector2d H;
    H << 0.5, -2.0;
    const Eigen::MatrixXd R = Eigen::MatrixXd::Constant(1, 1, 0.25);

    filter.setState(x);
    filter.setStateCovariance(P);
    filter.setStateTransitionFunction(F);
    filter.setProcessNoiseCovariance(Q);
    filter.setMeasurementFunction(H);
    filter.setMeasurementNoiseCovariance(R);

    expectMatrixNear(filter.getState(), x);
    expectMatrixNear(filter.getStateCovariance(), P);
    expectMatrixNear(filter.getStateTransitionFunction(), F);
    expectMatrixNear(filter.getProcessNoiseCovariance(), Q);
    expectMatrixNear(filter.getMeasurementFunction(), H);
    expectMatrixNear(filter.getMeasurementNoiseCovariance(), R);
}

TEST_F(KalmanFilterTest, SettersRejectIncorrectDimensions)
{
    EXPECT_THROW(filter.setState(Eigen::VectorXd::Zero(1)), std::invalid_argument);
    EXPECT_THROW(filter.setState(Eigen::VectorXd::Zero(3)), std::invalid_argument);

    for (const Eigen::MatrixXd& bad : {Eigen::MatrixXd::Zero(1, 2).eval(),
                                      Eigen::MatrixXd::Zero(2, 1).eval(),
                                      Eigen::MatrixXd::Zero(3, 3).eval()}) {
        EXPECT_THROW(filter.setStateCovariance(bad), std::invalid_argument);
        EXPECT_THROW(filter.setStateTransitionFunction(bad), std::invalid_argument);
        EXPECT_THROW(filter.setProcessNoiseCovariance(bad), std::invalid_argument);
    }
    EXPECT_THROW(filter.setMeasurementFunction(Eigen::MatrixXd::Zero(2, 2)), std::invalid_argument);
    EXPECT_THROW(filter.setMeasurementFunction(Eigen::MatrixXd::Zero(1, 3)), std::invalid_argument);
    EXPECT_THROW(filter.setMeasurementNoiseCovariance(Eigen::MatrixXd::Identity(2, 2)), std::invalid_argument);
    EXPECT_THROW(filter.setMeasurementNoiseCovariance(Eigen::MatrixXd::Zero(1, 2)), std::invalid_argument);
}

TEST_F(KalmanFilterTest, SettersRejectNonFiniteValues)
{
    for (double value : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
        Eigen::Vector2d x(value, 0.0);
        Eigen::Matrix2d matrix = Eigen::Matrix2d::Identity();
        matrix(0, 0) = value;
        Eigen::RowVector2d H;
        H << value, 0.0;
        const Eigen::MatrixXd R = Eigen::MatrixXd::Constant(1, 1, value);

        EXPECT_THROW(filter.setState(x), std::invalid_argument);
        EXPECT_THROW(filter.setStateCovariance(matrix), std::invalid_argument);
        EXPECT_THROW(filter.setStateTransitionFunction(matrix), std::invalid_argument);
        EXPECT_THROW(filter.setProcessNoiseCovariance(matrix), std::invalid_argument);
        EXPECT_THROW(filter.setMeasurementFunction(H), std::invalid_argument);
        EXPECT_THROW(filter.setMeasurementNoiseCovariance(R), std::invalid_argument);
    }
}

TEST_F(KalmanFilterTest, StateAndProcessCovariancesAcceptSingularPositiveSemidefiniteMatrices)
{
    Eigen::Matrix2d rankOne;
    rankOne << 1.0, 1.0,
               1.0, 1.0;
    EXPECT_NO_THROW(filter.setStateCovariance(rankOne));
    EXPECT_NO_THROW(filter.setProcessNoiseCovariance(rankOne));
    expectMatrixNear(filter.getStateCovariance(), rankOne);
    expectMatrixNear(filter.getProcessNoiseCovariance(), rankOne);

    EXPECT_NO_THROW(filter.setStateCovariance(Eigen::Matrix2d::Zero()));
    EXPECT_NO_THROW(filter.setProcessNoiseCovariance(Eigen::Matrix2d::Zero()));
    expectMatrixNear(filter.getStateCovariance(), Eigen::Matrix2d::Zero());
    expectMatrixNear(filter.getProcessNoiseCovariance(), Eigen::Matrix2d::Zero());
}

TEST_F(KalmanFilterTest, StateAndProcessCovariancesRejectIndefiniteAndAsymmetricMatrices)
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

TEST(KalmanFilterCovarianceTest, MeasurementCovarianceRequiresPositiveDefiniteMatrix)
{
    KalmanFilter filter(2, 2);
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
    expectMatrixNear(filter.getMeasurementNoiseCovariance(), valid);
}

TEST_F(KalmanFilterTest, RejectedSettersPreserveExistingValues)
{
    configurePrediction();
    configurePositionMeasurement();
    const Eigen::VectorXd x = filter.getState();
    const Eigen::MatrixXd P = filter.getStateCovariance();
    const Eigen::MatrixXd F = filter.getStateTransitionFunction();
    const Eigen::MatrixXd Q = filter.getProcessNoiseCovariance();
    const Eigen::MatrixXd H = filter.getMeasurementFunction();
    const Eigen::MatrixXd R = filter.getMeasurementNoiseCovariance();

    EXPECT_THROW(filter.setState(Eigen::VectorXd::Zero(3)), std::invalid_argument);
    EXPECT_THROW(filter.setStateCovariance(-Eigen::Matrix2d::Identity()), std::invalid_argument);
    EXPECT_THROW(filter.setStateTransitionFunction(Eigen::MatrixXd::Zero(3, 3)), std::invalid_argument);
    EXPECT_THROW(filter.setProcessNoiseCovariance(-Eigen::Matrix2d::Identity()), std::invalid_argument);
    EXPECT_THROW(filter.setMeasurementFunction(Eigen::MatrixXd::Zero(2, 2)), std::invalid_argument);
    EXPECT_THROW(filter.setMeasurementNoiseCovariance(Eigen::MatrixXd::Zero(1, 1)), std::invalid_argument);

    expectMatrixNear(filter.getState(), x);
    expectMatrixNear(filter.getStateCovariance(), P);
    expectMatrixNear(filter.getStateTransitionFunction(), F);
    expectMatrixNear(filter.getProcessNoiseCovariance(), Q);
    expectMatrixNear(filter.getMeasurementFunction(), H);
    expectMatrixNear(filter.getMeasurementNoiseCovariance(), R);
}

// -----------------------------------------------------------------------------
// Prediction
// -----------------------------------------------------------------------------

TEST_F(KalmanFilterTest, DefaultPredictionLeavesStateAndCovarianceUnchanged)
{
    filter.setState(Eigen::Vector2d(3.0, -2.0));
    filter.predict();
    expectMatrixNear(filter.getState(), Eigen::Vector2d(3.0, -2.0));
    expectMatrixNear(filter.getStateCovariance(), Eigen::Matrix2d::Identity());
}

TEST_F(KalmanFilterTest, PredictsStateAndCovarianceWithoutControl)
{
    configurePrediction();
    filter.predict();

    Eigen::Matrix2d expectedP;
    expectedP << 2.85, 1.02,
                 1.02, 1.20;
    expectMatrixNear(filter.getState(), Eigen::Vector2d(2.0, 2.0));
    expectMatrixNear(filter.getStateCovariance(), expectedP);
    expectCovarianceValid(filter.getStateCovariance());
}

TEST_F(KalmanFilterTest, PredictsStateWithScalarControlInput)
{
    configurePrediction();
    const Eigen::VectorXd u = Eigen::VectorXd::Constant(1, 4.0);
    const Eigen::Vector2d B(0.125, 0.5);
    filter.predict(u, B);

    Eigen::Matrix2d expectedP;
    expectedP << 2.85, 1.02,
                 1.02, 1.20;
    expectMatrixNear(filter.getState(), Eigen::Vector2d(2.5, 4.0));
    expectMatrixNear(filter.getStateCovariance(), expectedP);
}

TEST_F(KalmanFilterTest, SupportsMultipleControlInputs)
{
    configurePrediction();
    const Eigen::Vector2d u(2.0, 3.0);
    Eigen::Matrix2d B;
    B << 0.125, 1.0,
         0.5, -1.0;
    filter.predict(u, B);

    expectMatrixNear(filter.getState(), Eigen::Vector2d(5.25, 0.0));
    Eigen::Matrix2d expectedP;
    expectedP << 2.85, 1.02, 1.02, 1.20;
    expectMatrixNear(filter.getStateCovariance(), expectedP);
}

TEST_F(KalmanFilterTest, RejectsEmptyAndIncompatibleControlInputs)
{
    configurePrediction();
    const Eigen::VectorXd x = filter.getState();
    const Eigen::MatrixXd P = filter.getStateCovariance();
    EXPECT_THROW(filter.predict(Eigen::VectorXd(0), Eigen::MatrixXd(2, 0)), std::invalid_argument);
    EXPECT_THROW(filter.predict(Eigen::Vector2d::Ones(), Eigen::MatrixXd::Zero(3, 2)), std::invalid_argument);
    EXPECT_THROW(filter.predict(Eigen::Vector2d::Ones(), Eigen::MatrixXd::Zero(2, 1)), std::invalid_argument);
    expectMatrixNear(filter.getState(), x);
    expectMatrixNear(filter.getStateCovariance(), P);
}

TEST_F(KalmanFilterTest, RejectsNonFiniteControlInputAndFunction)
{
    for (double value : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
        const Eigen::Vector2d badInput(value, 1.0);
        Eigen::Matrix2d badFunction = Eigen::Matrix2d::Identity();
        badFunction(0, 1) = value;
        EXPECT_THROW(filter.predict(badInput, Eigen::Matrix2d::Identity()), std::invalid_argument);
        EXPECT_THROW(filter.predict(Eigen::Vector2d::Ones(), badFunction), std::invalid_argument);
    }
    expectMatrixNear(filter.getState(), Eigen::Vector2d::Zero());
    expectMatrixNear(filter.getStateCovariance(), Eigen::Matrix2d::Identity());
}

TEST_F(KalmanFilterTest, RepeatedPredictionsAccumulateProcessUncertainty)
{
    filter.setState(Eigen::Vector2d(1.0, 2.0));
    Eigen::Matrix2d Q;
    Q << 0.2, 0.05, 0.05, 0.1;
    filter.setProcessNoiseCovariance(Q); // F = I, so P_k = P_0 + kQ.
    for (int i = 0; i < 10; ++i) {
        filter.predict();
    }
    Eigen::Matrix2d expectedP;
    expectedP << 3.0, 0.5, 0.5, 2.0;
    expectMatrixNear(filter.getState(), Eigen::Vector2d(1.0, 2.0));
    expectMatrixNear(filter.getStateCovariance(), expectedP);
}

// -----------------------------------------------------------------------------
// Measurement updates
// -----------------------------------------------------------------------------

TEST(KalmanFilterScalarTest, MatchesHandCalculatedScalarKalmanFilter)
{
    KalmanFilter filter(1, 1);
    filter.setState(Eigen::VectorXd::Constant(1, 4.0));
    filter.setStateCovariance(Eigen::MatrixXd::Constant(1, 1, 2.0));
    filter.setProcessNoiseCovariance(Eigen::MatrixXd::Constant(1, 1, 1.0));
    filter.setMeasurementFunction(Eigen::MatrixXd::Ones(1, 1));
    filter.setMeasurementNoiseCovariance(Eigen::MatrixXd::Constant(1, 1, 3.0));

    filter.predict(Eigen::VectorXd::Constant(1, 1.0), Eigen::MatrixXd::Ones(1, 1));
    EXPECT_NEAR(filter.getState()(0), 5.0, kTolerance);
    EXPECT_NEAR(filter.getStateCovariance()(0, 0), 3.0, kTolerance);
    filter.update(Eigen::VectorXd::Constant(1, 9.0)); // K = 0.5
    EXPECT_NEAR(filter.getState()(0), 7.0, kTolerance);
    EXPECT_NEAR(filter.getStateCovariance()(0, 0), 1.5, kTolerance);
}

TEST_F(KalmanFilterTest, PositionMeasurementAlsoCorrectsVelocityAfterPrediction)
{
    // Wednesday's hand-calculation exercise: P0 = I, Q = 0, R = 1.
    filter.setState(Eigen::Vector2d(0.0, 1.0));
    Eigen::Matrix2d F;
    F << 1.0, 1.0, 0.0, 1.0;
    filter.setStateTransitionFunction(F);
    configurePositionMeasurement();
    filter.predict();

    Eigen::Matrix2d predictedP;
    predictedP << 2.0, 1.0, 1.0, 1.0;
    expectMatrixNear(filter.getState(), Eigen::Vector2d(1.0, 1.0));
    expectMatrixNear(filter.getStateCovariance(), predictedP);

    filter.update(Eigen::VectorXd::Constant(1, 2.0));
    Eigen::Matrix2d expectedP;
    expectedP << 2.0 / 3.0, 1.0 / 3.0,
                 1.0 / 3.0, 2.0 / 3.0;
    expectMatrixNear(filter.getState(), Eigen::Vector2d(5.0 / 3.0, 4.0 / 3.0));
    expectMatrixNear(filter.getStateCovariance(), expectedP);
    expectCovarianceValid(filter.getStateCovariance());
}

TEST_F(KalmanFilterTest, PositionMeasurementDoesNotCorrectUncorrelatedVelocity)
{
    filter.setState(Eigen::Vector2d(1.0, 3.0));
    configurePositionMeasurement();
    filter.update(Eigen::VectorXd::Constant(1, 5.0));
    expectMatrixNear(filter.getState(), Eigen::Vector2d(3.0, 3.0));
    Eigen::Matrix2d expectedP;
    expectedP << 0.5, 0.0, 0.0, 1.0;
    expectMatrixNear(filter.getStateCovariance(), expectedP);
}

TEST_F(KalmanFilterTest, ZeroInnovationLeavesStateUnchangedButReducesCovariance)
{
    filter.setState(Eigen::Vector2d(2.0, 3.0));
    configurePositionMeasurement();
    filter.update(Eigen::VectorXd::Constant(1, 2.0));
    expectMatrixNear(filter.getState(), Eigen::Vector2d(2.0, 3.0));
    Eigen::Matrix2d expectedP;
    expectedP << 0.5, 0.0, 0.0, 1.0;
    expectMatrixNear(filter.getStateCovariance(), expectedP);
}

TEST(KalmanFilterMeasurementTest, HandlesMultipleCorrelatedMeasurements)
{
    // Three state dimensions, two measurements, correlated measurement noise.
    KalmanFilter filter(3, 2);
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
    filter.setMeasurementFunction(H);
    filter.setMeasurementNoiseCovariance(R);
    filter.update(Eigen::Vector2d(1.0, 2.0));

    // Independently calculated: S = [[3, 0.5], [0.5, 4]].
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

TEST(KalmanFilterMeasurementTest, SupportsMoreMeasurementsThanStateVariables)
{
    KalmanFilter filter(1, 2);
    Eigen::Vector2d H(1.0, 1.0);
    filter.setMeasurementFunction(H);
    filter.update(Eigen::Vector2d(2.0, 4.0));
    // Two independent measurements with unit variance, prior N(0, 1).
    EXPECT_NEAR(filter.getState()(0), 2.0, kTolerance);
    EXPECT_NEAR(filter.getStateCovariance()(0, 0), 1.0 / 3.0, kTolerance);
}

TEST_F(KalmanFilterTest, ExplicitlyConfiguredZeroMeasurementFunctionIsValid)
{
    filter.setState(Eigen::Vector2d(2.0, -1.0));
    filter.setMeasurementFunction(Eigen::RowVector2d::Zero());
    EXPECT_NO_THROW(filter.update(Eigen::VectorXd::Constant(1, 100.0)));
    expectMatrixNear(filter.getState(), Eigen::Vector2d(2.0, -1.0));
    expectMatrixNear(filter.getStateCovariance(), Eigen::Matrix2d::Identity());
}

TEST_F(KalmanFilterTest, RejectsUpdateBeforeMeasurementFunctionIsConfigured)
{
    EXPECT_THROW(filter.update(Eigen::VectorXd::Zero(1)), std::logic_error);
    // A rejected H configuration must not enable updates.
    EXPECT_THROW(filter.setMeasurementFunction(Eigen::Matrix2d::Identity()), std::invalid_argument);
    EXPECT_THROW(filter.update(Eigen::VectorXd::Zero(1)), std::logic_error);
}

TEST_F(KalmanFilterTest, RejectsInvalidMeasurementsWithoutChangingFilter)
{
    configurePositionMeasurement();
    EXPECT_THROW(filter.update(Eigen::VectorXd(0)), std::invalid_argument);
    EXPECT_THROW(filter.update(Eigen::Vector2d::Zero()), std::invalid_argument);
    for (double value : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(filter.update(Eigen::VectorXd::Constant(1, value)), std::invalid_argument);
    }
    expectMatrixNear(filter.getState(), Eigen::Vector2d::Zero());
    expectMatrixNear(filter.getStateCovariance(), Eigen::Matrix2d::Identity());
}

TEST_F(KalmanFilterTest, LargerMeasurementNoiseReducesCorrection)
{
    KalmanFilter lowNoise(2, 1), highNoise(2, 1);
    Eigen::RowVector2d H;
    H << 1.0, 0.0;
    lowNoise.setMeasurementFunction(H);
    highNoise.setMeasurementFunction(H);
    lowNoise.setMeasurementNoiseCovariance(Eigen::MatrixXd::Constant(1, 1, 0.1));
    highNoise.setMeasurementNoiseCovariance(Eigen::MatrixXd::Constant(1, 1, 10.0));
    const Eigen::VectorXd z = Eigen::VectorXd::Constant(1, 5.0);
    lowNoise.update(z);
    highNoise.update(z);
    EXPECT_GT(lowNoise.getState()(0), highNoise.getState()(0));
    EXPECT_LT(lowNoise.getStateCovariance()(0, 0), highNoise.getStateCovariance()(0, 0));
    EXPECT_NEAR(lowNoise.getState()(0), 5.0 / 1.1, kTolerance);
    EXPECT_NEAR(highNoise.getState()(0), 5.0 / 11.0, kTolerance);
}

TEST_F(KalmanFilterTest, LargerProcessNoiseIncreasesSubsequentMeasurementCorrection)
{
    KalmanFilter lowNoise(2, 1), highNoise(2, 1);
    Eigen::RowVector2d H;
    H << 1.0, 0.0;
    lowNoise.setMeasurementFunction(H);
    highNoise.setMeasurementFunction(H);
    highNoise.setProcessNoiseCovariance(3.0 * Eigen::Matrix2d::Identity());
    lowNoise.predict();
    highNoise.predict();
    const Eigen::VectorXd z = Eigen::VectorXd::Constant(1, 5.0);
    lowNoise.update(z);
    highNoise.update(z);
    EXPECT_NEAR(lowNoise.getState()(0), 2.5, kTolerance);
    EXPECT_NEAR(highNoise.getState()(0), 4.0, kTolerance);
    EXPECT_GT(highNoise.getStateCovariance()(0, 0), lowNoise.getStateCovariance()(0, 0));
}

// -----------------------------------------------------------------------------
// Repeated predict/update cycles and sensor fusion
// -----------------------------------------------------------------------------

TEST_F(KalmanFilterTest, SequentialIndependentMeasurementsMatchCombinedUpdate)
{
    KalmanFilter combined(2, 2);
    const Eigen::Vector2d x(1.0, 2.0);
    Eigen::Matrix2d P;
    P << 2.0, 0.5, 0.5, 1.0;
    filter.setState(x);
    filter.setStateCovariance(P);
    combined.setState(x);
    combined.setStateCovariance(P);

    configurePositionMeasurement();
    filter.setMeasurementNoiseCovariance(Eigen::MatrixXd::Constant(1, 1, 0.25));
    filter.update(Eigen::VectorXd::Constant(1, 1.5));
    Eigen::RowVector2d Hv;
    Hv << 0.0, 1.0;
    filter.setMeasurementFunction(Hv);
    filter.setMeasurementNoiseCovariance(Eigen::MatrixXd::Constant(1, 1, 0.04));
    filter.update(Eigen::VectorXd::Constant(1, 1.8));

    combined.setMeasurementFunction(Eigen::Matrix2d::Identity());
    Eigen::Matrix2d R = Eigen::Matrix2d::Zero();
    R(0, 0) = 0.25;
    R(1, 1) = 0.04;
    combined.setMeasurementNoiseCovariance(R);
    combined.update(Eigen::Vector2d(1.5, 1.8));

    expectMatrixNear(filter.getState(), combined.getState());
    expectMatrixNear(filter.getStateCovariance(), combined.getStateCovariance());
}

TEST_F(KalmanFilterTest, RepeatedUpdatesPreserveCovarianceAndEstimateVelocity)
{
    constexpr double dt = 0.1;
    constexpr double trueVelocity = 1.0;
    constexpr double sigmaAcceleration = 0.1;
    Eigen::Matrix2d F;
    F << 1.0, dt, 0.0, 1.0;
    const Eigen::Vector2d G(0.5 * dt * dt, dt);
    filter.setStateTransitionFunction(F);
    filter.setProcessNoiseCovariance(sigmaAcceleration * sigmaAcceleration * G * G.transpose());
    filter.setMeasurementNoiseCovariance(Eigen::MatrixXd::Constant(1, 1, 0.25));
    configurePositionMeasurement();

    // Deterministic, bounded measurement disturbance; not a statistical test.
    for (int k = 1; k <= 200; ++k) {
        SCOPED_TRACE(k);
        const double truePosition = k * dt * trueVelocity;
        const double measurement = truePosition + 0.2 * std::sin(1.7 * k);
        filter.predict();
        EXPECT_TRUE(filter.getState().allFinite());
        expectCovarianceValid(filter.getStateCovariance());
        const double priorPositionVariance = filter.getStateCovariance()(0, 0);
        filter.update(Eigen::VectorXd::Constant(1, measurement));
        EXPECT_TRUE(filter.getState().allFinite());
        expectCovarianceValid(filter.getStateCovariance());
        EXPECT_LE(filter.getStateCovariance()(0, 0), priorPositionVariance + kTolerance);
    }
    EXPECT_NEAR(filter.getState()(0), 200 * dt * trueVelocity, 0.15);
    EXPECT_NEAR(filter.getState()(1), trueVelocity, 0.10);
}

} // namespace
