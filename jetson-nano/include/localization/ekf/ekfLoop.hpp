#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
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
 * The EKF thread wakes for each link sample (SerialLink::onSample()), converts it with
 * OdomInputAdapter, steps odom_ekf_, and feeds its increments to main_ekf_'s predict(). Every sample
 * is stepped once, in order, as soon as it arrives.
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
     * @return std::optional<StampedPose> Nothing while unhealthy (not started, link down, no sample for EKF_STALE_US,
     *         main_ekf_'s pose older than EKF_STALE_US, or odom_ekf_ applied no measurement for more than
     *         EKF_PREDICT_ONLY_MAX_CYCLES cycles in a row, so main_ekf_ is only coasting on its last velocity).
     */
    std::optional<StampedPose> mainPose(int64_t nowUs) const;

    /**
     * @brief Status the brain shows on its screen: whether the IMU started and is trusted, whether main_ekf_ has
     * a pose, the LiDAR's state and pose, and how far that pose is from the start pose.
     *
     * @param imuTriesDone true once the IMU's start tries are over, so an IMU that isn't reporting shows as failed.
     * @param lidarFlags The LiDAR's nanoStatus bits, from LidarLocalization::statusFlags().
     * @param lidarPose The LiDAR's pose, from LidarLocalization::activePose(), nothing if it isn't active.
     * @param startPose The auton's first pose, the one start() seeds main_ekf_ at.
     * @return packets::NanoStatus The status, ON_START set if lidarPose is within NANO_STATUS_START_TOLERANCE_IN
     * and _RAD of startPose.
     */
    packets::NanoStatus brainStatus(bool imuTriesDone, uint8_t lidarFlags, const std::optional<Pose>& lidarPose,
                                    const Pose& startPose) const;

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
     * @brief Makes a start pose the one reset() goes back to, then calls reset().
     *
     * @param startPose The auton's start pose, rotated for blue already if the alliance is blue.
     */
    void reset(const Pose& startPose);

    /**
     * @brief main_ekf_'s pose in the field frame for the MPC, warns when older than EKF_POSE_MAX_AGE_US, at most once per EKF_POSE_AGE_WARN_US.
     *
     * @return std::optional<StampedPose> The pose with its time, so the MPC can move it forward over its age. Nothing
     *         while unhealthy, which makes PathFollower stop the drive.
     */
    std::optional<StampedPose> latestPose() const;

    /**
     * @brief Pose source for PathFollower. Must not outlive this EkfLoop.
     *
     * @return std::function<std::optional<StampedPose>()> Calls latestPose().
     */
    std::function<std::optional<StampedPose>()> poseSource();

    /**
     * @brief Callback for Autonomous that reseeds main_ekf_ when an auton starts. Must not outlive this EkfLoop.
     *
     * @return std::function<void(const Pose&)> Calls reset(startPose).
     */
    std::function<void(const Pose&)> resetCallback();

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
     * @brief Link samples waiting for the EKF thread. Shared with the onSample() callback, so the link's reader
     * thread never touches a destroyed EkfLoop (SerialLink has no way to unsubscribe).
     */
    struct SampleQueue {
        std::mutex mutex; ///< guards samples
        std::condition_variable ready; ///< notified when a sample is queued, and by stop()
        std::deque<SerialLink::Sample> samples; ///< oldest first, at most EKF_SAMPLE_QUEUE_MAX
    };

    /**
     * @brief The EKF thread: steps every queued sample in order, waiting up to EKF_SAMPLE_WAIT_MS for the next,
     * until stop().
     */
    void run();

    /**
     * @brief One EKF cycle: convert one sample, step odom_ekf_.
     *
     * @param sample The link sample, in arrival order.
     */
    void cycle(const SerialLink::Sample& sample);

    SerialLink& m_link; ///< brain link
    const BNO085& m_imu; ///< heading increments
    EkfLogger* m_log; ///< Phase E logger, nullptr logs nothing
    LoggingHeadingSource m_heading; ///< m_imu, with every increment the adapter uses logged
    OdomInputAdapter m_adapter; ///< link samples to OdomInputs
    OdomEkf m_odom; ///< odom_ekf_
    FullEkf m_main; ///< main_ekf_
    DualEkf m_dual{m_odom, m_main}; ///< both filters for the LiDAR pipeline, declared after them so they exist first
    Pose m_startPose{0.0, 0.0, 0.0}; ///< pose from start() or reset(startPose), reset() goes back to it
    std::thread m_thread; ///< runs run()
    std::atomic<bool> m_running{false}; ///< true while the thread should keep going
    std::atomic<bool> m_seeded{false}; ///< main_ekf_ has a start pose
    std::atomic<int64_t> m_lastSampleUs{0}; ///< time of the newest sample used (us), 0 before the first
    std::atomic<int> m_predictOnlyCycles{0}; ///< odom_ekf_ steps in a row that applied no measurement
    std::shared_ptr<SampleQueue> m_queue = std::make_shared<SampleQueue>(); ///< filled by the link's onSample() callback
    mutable std::atomic<int64_t> m_lastAgeWarnUs{0}; ///< time of the last pose-age warning, 0 before the first (us)
    mutable std::atomic<int> m_ageWarnsSinceLog{0}; ///< pose-age warnings since the last one printed
};
