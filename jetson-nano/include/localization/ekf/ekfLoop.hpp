#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <optional>
#include <thread>

#include "localization/ekf/dualEkf.hpp"
#include "localization/ekf/fullEkf.hpp"
#include "localization/ekf/log/ekfLog.hpp"
#include "localization/ekf/odomEkf.hpp"
#include "localization/ekf/odomInputs.hpp"
#include "localization/imu/bno085.hpp"
#include "protocol/serial.hpp"

/**
 * @brief Runs odom_ekf_ and main_ekf_ on the Nano and hands main_ekf_'s pose to the MPC
 *
 * A thread at EKF_LOOP_RATE_HZ takes the newest link sample, converts it with
 * OdomInputAdapter, steps odom_ekf_, and feeds its increments to main_ekf_'s predict().
 * mainPose() may be called from any thread. dualEkf() gives the LiDAR pipeline both filters.
 */
class EkfLoop {
public:
    /**
     * @brief Wires the filters to the brain link and the IMU. Nothing runs until start().
     *
     * @param link Brain link, for odometry samples and link health.
     * @param imu BNO085 driver, for heading increments.
     * @param log Phase E logger for every sample, input, state and measurement, nullptr logs nothing. Must outlive this EkfLoop.
     */
    EkfLoop(SerialLink& link, const BNO085& imu, EkfLogger* log = nullptr);

    /**
     * @brief Stops the thread if it is running.
     */
    ~EkfLoop();

    /**
     * @brief Seeds main_ekf_ with the start pose and starts the EKF thread.
     *
     * @param startPose Field pose of the robot at the start, from the auton's first path point.
     * @return bool False if the thread is already running.
     */
    bool start(const Pose& startPose);

    /**
     * @brief Stops the EKF thread and waits for it.
     */
    void stop();

    /**
     * @brief main_ekf_'s newest pose for the MPC.
     *
     * @param nowUs Current Nano steady_clock time (us).
     * @return std::optional<StampedPose> Nothing while unhealthy (not started, link down, no sample for EKF_STALE_US, or main_ekf_'s pose older than EKF_STALE_US).
     */
    std::optional<StampedPose> mainPose(int64_t nowUs) const;

    /**
     * @brief odom_ekf_'s filtered velocity, for comparing against the wheel speeds the MPC uses.
     *
     * @return Twist Forward speed and turn rate.
     */
    Twist odomTwist() const;

    /**
     * @brief Puts main_ekf_ back at the start pose from start(), with the start covariance.
     */
    void reset();

    /**
     * @brief main_ekf_'s pose in the field frame for the MPC, warns when older than EKF_POSE_MAX_AGE_US, at most once per EKF_POSE_AGE_WARN_US.
     *
     * @return std::optional<Pose> Nothing while unhealthy, which makes PathFollower stop the drive.
     */
    std::optional<Pose> latestPose() const;

    /**
     * @brief Pose source for PathFollower. Must not outlive this EkfLoop.
     *
     * @return std::function<std::optional<Pose>()> Calls latestPose().
     */
    std::function<std::optional<Pose>()> poseSource();

    /**
     * @brief Callback for Autonomous that reseeds main_ekf_ when an auton starts. Must not outlive this EkfLoop.
     *
     * @return std::function<void()> Calls reset().
     */
    std::function<void()> resetCallback();

    /**
     * @brief Both filters behind the LiDAR pipeline's EkfInterface. Must not outlive this EkfLoop.
     *
     * Subscribe the PoseBuffer and build the LidarPipeline on it before start(), so the buffer gets
     * every odom_ekf_ pose from the first cycle and the pipeline sees the start pose's reset.
     *
     * @return EkfInterface& A DualEkf over odom_ekf_ and main_ekf_.
     */
    EkfInterface& dualEkf();

private:
    /**
     * @brief The EKF thread: one cycle every 1 / EKF_LOOP_RATE_HZ until stop().
     */
    void run();

    /**
     * @brief One EKF cycle: newest sample, convert, step odom_ekf_.
     */
    void cycle();

    SerialLink& m_link; ///< brain link
    const BNO085& m_imu; ///< heading increments
    EkfLogger* m_log; ///< Phase E logger, nullptr logs nothing
    LoggingHeadingSource m_heading; ///< m_imu, with every increment the adapter uses logged
    OdomInputAdapter m_adapter; ///< link samples to OdomInputs
    OdomEkf m_odom; ///< odom_ekf_
    FullEkf m_main; ///< main_ekf_
    DualEkf m_dual{m_odom, m_main}; ///< both filters for the LiDAR pipeline, declared after them so they exist first
    Pose m_startPose{0.0, 0.0, 0.0}; ///< pose from start(), reset() goes back to it
    std::thread m_thread; ///< runs run()
    std::atomic<bool> m_running{false}; ///< true while the thread should keep going
    std::atomic<bool> m_seeded{false}; ///< main_ekf_ has a start pose
    std::atomic<int64_t> m_lastSampleUs{0}; ///< time of the newest sample used (us), 0 before the first
    mutable std::atomic<int64_t> m_lastAgeWarnUs{0}; ///< time of the last pose-age warning, 0 before the first (us)
    mutable std::atomic<int> m_ageWarnsSinceLog{0}; ///< pose-age warnings since the last one printed
};
