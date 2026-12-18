#pragma once

#include <cstdint>
#include <optional>
#include <random>
#include <vector>

#include "config/constants/ekfConstants.hpp"
#include "localization/ekf/ekfInterface.hpp"
#include "localization/ekf/fullEkf.hpp"
#include "localization/ekf/se2.hpp"
#include "localization/odometry.hpp"

/**
 * @brief Stand-in for odom_ekf_ driven by ground truth, with a real FullEkf as main_ekf_, for LiDAR tests and the
 * simulator.
 *
 * odom_ekf_ is truth plus drift. main_ekf_ is a FullEkf fed the same drifted motion as increments, so
 * LiDAR measurements are queued, NIS-gated and covariance-weighted exactly as on the robot (DualEkf).
 * step() and firePoseReset() run on one thread, the EkfInterface calls are thread-safe through FullEkf.
 */
class MockEkf : public EkfInterface {
public:
    /**
     * @brief How odom_ekf_ drifts from ground truth.
     */
    struct DriftConfig {
        double scaleError = 0.0; ///< fractional distance error, 0.02 is 2%
        double headingBiasRadPerS = 0.0; ///< constant heading drift (rad/s)
        double randomWalkIn = 0.0; ///< position noise std dev added per step (in)
    };

    /**
     * @brief Constructs the mock. Nothing is published until the first step().
     *
     * @param drift How odom_ekf_ drifts from truth.
     * @param odomRateHz odom_ekf_ publish rate (A2).
     * @param noise main_ekf_'s noise and gate settings, the robot's by default.
     * @param seed Random walk seed, fixed so tests repeat.
     */
    MockEkf(const DriftConfig& drift, double odomRateHz = MOCK_EKF_ODOM_RATE_HZ,
            const FullEkfNoise& noise = FullEkfNoise{}, uint32_t seed = 0);

    /**
     * @brief Feeds the next ground-truth pose, from the simulator (#152) or a log.
     *
     * Moves odom_ekf_ by the drifted motion and predicts main_ekf_ by the same increment, which then applies
     * the queued measurements stamped at or before truth.tUs (newer ones wait for a later step()). The first call seeds main_ekf_ at truth with the
     * robot's start covariance (FULL_EKF_INIT_*), which fires the reset callbacks like EkfLoop::start().
     *
     * @param truth Ground-truth field pose and its time. Times must increase.
     */
    void step(const StampedPose& truth);

    // EkfInterface
    void onOdomPose(PoseCallback cb) override;
    std::optional<StampedPose> mainPoseAt(int64_t tUs) const override;
    StampedPose mainPoseLatest() const override;

    /**
     * @brief Records the measurement and queues it on main_ekf_ (FullEkf::submit()), applied by the first step() that reaches its stamp.
     *
     * @param m LiDAR pose at its sweep-end time.
     */
    void submitLidarMeasurement(const LidarMeasurement& m) override;

    void onPoseReset(PoseCallback cb) override;

    /**
     * @brief Every measurement received, oldest first, applied or not.
     *
     * @return const std::vector<LidarMeasurement>& The submitted measurements.
     */
    const std::vector<LidarMeasurement>& submitted() const;

    /**
     * @brief The FullEkf behind main_ekf_, for its sourceStats(), lastUpdate() and onUpdate().
     *
     * @return FullEkf& main_ekf_.
     */
    FullEkf& full();

    /**
     * @brief Simulates auton start or setPose(): FullEkf::setPose(p), which calls the reset callbacks.
     *
     * odom_ekf_ continues unchanged, its frame is arbitrary (A10). The next step() predicts main_ekf_ by only
     * the motion after p.tUs, since FullEkf drops increments that start before a reset.
     *
     * @param p Pose main_ekf_ is reset to and its time, it doesn't have to be truth. p.tUs should be
     * between the last and the next step() times. Before the first step(), p is also the starting truth.
     * A covariance that isn't positive definite (e.g. zero) is replaced by the start covariance.
     */
    void firePoseReset(const StampedPose& p);

private:
    /**
     * @brief The fixed covariance put on every odom_ekf_ pose.
     *
     * @return Eigen::Matrix3d Diagonal from MOCK_EKF_POSE_SIGMA_IN and MOCK_EKF_POSE_SIGMA_RAD.
     */
    static Eigen::Matrix3d poseCov();

    /**
     * @brief main_ekf_'s start covariance, the same as EkfLoop::reset().
     *
     * @return Eigen::Matrix3d Diagonal from FULL_EKF_INIT_XY_SIGMA and FULL_EKF_INIT_THETA_SIGMA.
     */
    static Eigen::Matrix3d startCov();

    /**
     * @brief Covariance of one step's drifted motion, from the drift settings.
     *
     * @param delta The drifted motion in the old pose's frame.
     * @param dt Step length (s).
     * @return Eigen::Matrix3d Diagonal, the scale error and random walk on x and y, the heading bias on theta.
     */
    Eigen::Matrix3d incrementCov(const Pose& delta, double dt) const;

    DriftConfig m_drift; ///< odom drift settings
    double m_odomPeriodUs; ///< time between odom publishes (us)
    FullEkf m_full; ///< main_ekf_

    bool m_started = false; ///< false until the first step()
    StampedPose m_lastTruth; ///< truth from the previous step()
    std::optional<int64_t> m_resetUs; ///< time of a reset since the last step(), empty if there wasn't one (us)
    Pose m_odom{0.0, 0.0, 0.0}; ///< odom_ekf_ pose, truth plus drift
    int64_t m_nextPublishUs = 0; ///< time of the next odom publish (us)

    std::vector<PoseCallback> m_odomCallbacks; ///< onOdomPose() subscribers
    std::vector<LidarMeasurement> m_submitted; ///< every submitted measurement

    std::mt19937 m_rng; ///< random walk generator
    std::normal_distribution<double> m_noise{0.0, 1.0}; ///< standard normal for the random walk
};
