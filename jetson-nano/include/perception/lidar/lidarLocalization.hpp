#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "localization/ekf/ekfInterface.hpp"
#include "mapping/dynamicLayer.hpp"
#include "mapping/staticLayer.hpp"
#include "perception/lidar/lidarExtrinsics.hpp"
#include "perception/lidar/lidarPipeline.hpp"
#include "perception/lidar/poseBuffer.hpp"

/**
 * @brief LiDAR localization on the robot: the static and local maps, the odom_ekf_ pose buffer, one transform per
 * sensor, the pipeline, the C1 drivers and the 10 Hz registration thread.
 *
 * Use in this order: construct before the EkfLoop (so the pose buffer outlives the EKF's callbacks), attach() before
 * EkfLoop::start(), start() after it, stop() before EkfLoop::stop(). Anything that keeps it from running (disabled,
 * no map, driver not built, bad mount, no sensor started) turns it off with a reason and the robot runs on odometry.
 * The Slamtec driver is only referenced in the .cpp, behind ROBOTCORE_HAVE_LIDAR_DRIVER.
 */
class LidarLocalization {
public:
    /**
     * @brief Checks LIDAR_ENABLED and the driver build, loads the static map slice at the LiDAR height, and builds
     * the per-sensor transforms from lidarMounts(). Nothing runs until start().
     */
    LidarLocalization();

    /**
     * @brief Stops the drivers and the thread if they are running.
     */
    ~LidarLocalization();

    LidarLocalization(const LidarLocalization&) = delete;
    LidarLocalization& operator=(const LidarLocalization&) = delete;

    /**
     * @brief Subscribes the pose buffer and builds the pipeline on the EKFs. Call once, before the EKF starts, so the
     * buffer gets every odom_ekf_ pose and the pipeline sees the start pose's reset. Does nothing while off.
     *
     * @param ekf Both filters, from EkfLoop::dualEkf(). Must outlive this object's running threads (stop() first).
     */
    void attach(EkfInterface& ekf);

    /**
     * @brief Starts a driver for every sensor with a port in lidarConstants.hpp, then the registration thread, and prints
     * whether LiDAR localization is on or why it's off.
     *
     * @return bool True if it's on. A started driver keeps reconnecting, so on doesn't mean a sensor is connected yet.
     */
    bool start();

    /**
     * @brief Stops the drivers, then the registration thread, and waits for it. Safe to call more than once.
     */
    void stop();

    /**
     * @brief Why LiDAR localization is off.
     *
     * @return const std::string& Empty while it's on.
     */
    const std::string& offReason() const;

    /**
     * @brief The LiDAR's state for the brain's screen, safe to call from any thread.
     *
     * @return uint8_t packets::nanoStatus::LIDAR_OFF if it was turned off (start() failed or LiDAR is disabled),
     * LIDAR_ACTIVE if a frame passed every gate within NANO_STATUS_LIDAR_ACTIVE_MS, 0 otherwise, including before
     * start() and after stop().
     */
    uint8_t statusFlags() const;

    /**
     * @brief The fitted pose of the last frame that passed every gate, safe to call from any thread.
     *
     * @return std::optional<Pose> Field frame pose, nothing unless that frame came within NANO_STATUS_LIDAR_ACTIVE_MS.
     */
    std::optional<Pose> activePose() const;

private:
    struct Drivers; ///< the C1 drivers, defined in the .cpp so the SDK header stays out of this one

    /**
     * @brief Turns LiDAR localization off, keeping the first reason given.
     *
     * @param reason Why, for the startup line.
     */
    void turnOff(const std::string& reason);

    /**
     * @brief The registration thread: one pipeline frame every LIDAR_SWEEP_US until stop().
     */
    void run();

    StaticLayer m_staticMap; ///< static field map, the slice at the LiDAR height
    DynamicLayer m_localMap{&m_staticMap}; ///< what the static map doesn't have (robots, game pieces)
    PoseBuffer m_poseBuffer; ///< odom_ekf_ poses for deskew and the guess
    std::vector<LidarTransform> m_transforms; ///< one per sensor, A then B
    std::optional<LidarPipeline> m_pipeline; ///< built by attach()
    std::unique_ptr<Drivers> m_drivers; ///< the drivers that started
    std::string m_offReason; ///< why it's off, empty while on
    std::thread m_thread; ///< runs run()
    std::atomic<bool> m_running{false}; ///< true while the thread should keep going
    std::atomic<bool> m_off{false}; ///< turnOff() ran, m_offReason is set
    mutable std::mutex m_passMutex; ///< guards m_lastPassUs and m_lastPassPose, the registration thread writes, the link writer reads
    int64_t m_lastPassUs = 0; ///< steady clock time of the last frame that passed every gate (us), 0 if none
    Pose m_lastPassPose{0.0, 0.0, 0.0}; ///< that frame's fitted pose, field frame
};
