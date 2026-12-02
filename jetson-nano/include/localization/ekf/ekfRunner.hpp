#pragma once

#include <atomic>
#include <cstdint>
#include <optional>
#include <thread>

#include "localization/ekf/fullEkf.hpp"
#include "localization/ekf/odomEkf.hpp"
#include "localization/ekf/odomInputs.hpp"
#include "localization/imu/bno085.hpp"
#include "protocol/serial.hpp"

/**
 * @brief Runs odom_ekf_ and main_ekf_ on the Nano and hands main_ekf_'s pose to the MPC
 *
 * A thread at EKF_RUNNER_RATE_HZ takes the newest link sample, converts it with
 * OdomInputAdapter, steps odom_ekf_, and feeds its increments to main_ekf_'s predict().
 * mainPose() may be called from any thread.
 */
class EkfRunner {
public:
    /**
     * @brief Wires the filters to the brain link and the IMU. Nothing runs until start().
     *
     * @param link Brain link, for odometry samples and link health.
     * @param imu BNO085 driver, for heading increments.
     */
    EkfRunner(SerialLink& link, const BNO085& imu);

    /**
     * @brief Stops the thread if it is running.
     */
    ~EkfRunner();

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
     * @return std::optional<StampedPose> Nothing while unhealthy (not started, link down, or no sample for EKF_STALE_US).
     */
    std::optional<StampedPose> mainPose(int64_t nowUs) const;

    /**
     * @brief odom_ekf_'s filtered velocity, for comparing against the wheel speeds the MPC uses.
     *
     * @return Twist Forward speed and turn rate.
     */
    Twist odomTwist() const;

private:
    /**
     * @brief The EKF thread: one cycle every 1 / EKF_RUNNER_RATE_HZ until stop().
     */
    void run();

    /**
     * @brief One EKF cycle: newest sample, convert, step odom_ekf_.
     */
    void cycle();

    SerialLink& m_link; ///< brain link
    const BNO085& m_imu; ///< heading increments
    OdomInputAdapter m_adapter; ///< link samples to OdomInputs
    OdomEkf m_odom; ///< odom_ekf_
    FullEkf m_main; ///< main_ekf_
    std::thread m_thread; ///< runs run()
    std::atomic<bool> m_running{false}; ///< true while the thread should keep going
    std::atomic<bool> m_seeded{false}; ///< main_ekf_ has a start pose
    std::atomic<int64_t> m_lastSampleUs{0}; ///< time of the newest sample used (us), 0 before the first
};
