#include <chrono>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "autonomous/autonomous.hpp"
#include "config/constants.h"
#include "localization/ekf/ekfLoop.hpp"
#include "localization/imu/bno085.hpp"
#include "localization/odometry.hpp"
#include "mapping/dynamicLayer.hpp"
#include "mapping/staticLayer.hpp"
#include "motion/control/mpc.hpp"
#include "motion/pathFollower.hpp"
#include "motion/pathing/paths.hpp"
#include "perception/lidar/lidarExtrinsics.hpp"
#include "perception/lidar/lidarPipeline.hpp"
#include "perception/lidar/poseBuffer.hpp"
#include "protocol/serial.hpp"
#include "utils/helpers.hpp"

#ifdef ROBOTCORE_HAVE_LIDAR_DRIVER
#include <atomic>
#include <filesystem>
#include <memory>

#include "perception/lidar/lidarDriver.hpp"
#endif

// The Nano runs everything: it reads the brain's STATE through SerialLink, runs the path
// following controller and sends drive commands back in COMMAND. the brain only does I/O.

#ifdef ROBOTCORE_HAVE_LIDAR_DRIVER
/**
 * @brief The C1 drivers and the registration thread that feed a LidarPipeline.
 *
 * Each driver's sweeps go through its sensor's LidarTransform into the pipeline, and the thread runs
 * one registration frame per LIDAR_SWEEP_US. Either sensor can fail to start, the pipeline runs on one.
 */
class LidarRunner {
public:
    /**
     * @brief Nothing runs until start().
     *
     * @param pipeline Pipeline to feed. Must outlive this runner.
     * @param transforms One transform per sensor, from lidarMounts(). Must outlive this runner.
     */
    LidarRunner(LidarPipeline& pipeline, const std::vector<LidarTransform>& transforms)
        : m_pipeline(pipeline), m_transforms(transforms) {}

    /**
     * @brief Stops the drivers and the thread if they are running.
     */
    ~LidarRunner() {
        stop();
    }

    LidarRunner(const LidarRunner&) = delete;
    LidarRunner& operator=(const LidarRunner&) = delete;

    /**
     * @brief Starts a driver for every sensor with a port in constants.h, then the registration thread if any started.
     *
     * @return std::size_t Drivers started. A started driver keeps reconnecting until stop(), so this doesn't mean the
     *                     sensor is connected yet.
     */
    std::size_t start() {
        for (const LidarTransform& transform : m_transforms) {
            const LidarSensor sensor = transform.sensorId();
            const bool isA = sensor == LidarSensor::A;
            const char* name = lidarSensorName(sensor);

            LidarConfig cfg;
            cfg.device = isA ? LIDAR_0_DEVICE : LIDAR_1_DEVICE;
            cfg.baud = LIDAR_BAUD;
            cfg.sensorId = sensor;
            cfg.latencyUs = isA ? LIDAR_0_LATENCY_US : LIDAR_1_LATENCY_US;
            cfg.expectedSerial = isA ? LIDAR_0_SERIAL : LIDAR_1_SERIAL;

            // no port set, skip this sensor
            if (cfg.device.empty()) {
                std::cerr << "LiDAR " << name << " has no port (LIDAR_" << (isA ? 0 : 1) << "_DEVICE), skipping it\n";
                continue;
            }

            // started anyway, the driver keeps retrying until it's plugged in
            if (!std::filesystem::exists(cfg.device)) {
                std::cerr << "LiDAR " << name << " port " << cfg.device << " doesn't exist yet, check ls -l /dev/serial/by-path/\n";
            }

            auto driver = std::make_unique<LidarDriver>(cfg);
            const bool started = driver->start([this, &transform](const Scan& scan) {
                m_pipeline.addScan(transform.toRobotFrame(scan));
            });
            if (!started) {
                std::cerr << "Could not start LiDAR " << name << " on " << cfg.device << ", running without it\n";
                continue;
            }
            m_drivers.push_back(std::move(driver));
        }

        // nothing to register without a driver
        if (!m_drivers.empty()) {
            m_running = true;
            m_thread = std::thread(&LidarRunner::run, this);
        }
        return m_drivers.size();
    }

    /**
     * @brief Stops the drivers, then the registration thread, and waits for it.
     */
    void stop() {
        // no new sweeps once the drivers stop
        for (const std::unique_ptr<LidarDriver>& driver : m_drivers) {
            driver->stop();
        }
        m_drivers.clear();

        // run() exits after its current frame
        m_running = false;
        if (m_thread.joinable()) {
            m_thread.join();
        }
    }

private:
    /**
     * @brief The registration thread: one pipeline frame every LIDAR_SWEEP_US until stop().
     */
    void run() {
        Ticker ticker(static_cast<double>(LIDAR_SWEEP_US) / 1e6);
        while (m_running) {
            m_pipeline.step(std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
            ticker.wait();
        }
    }

    LidarPipeline& m_pipeline; ///< gets every sweep and runs the frames
    const std::vector<LidarTransform>& m_transforms; ///< one per sensor, A then B
    std::vector<std::unique_ptr<LidarDriver>> m_drivers; ///< the drivers that started
    std::thread m_thread; ///< runs run()
    std::atomic<bool> m_running{false}; ///< true while the thread should keep going
};
#endif

int main() {
    // static field map, the slice at the LiDARs' scan height (settings in config/constants.h [LIDAR])
    // if it doesn't load, warn and keep running without LiDAR localization
    StaticLayer staticMap;
    const bool mapLoaded = staticMap.load(LIDAR_0_HEIGHT_IN);
    if (!mapLoaded) {
        std::cerr << "Could not load the static field map from " << LIDAR_STATIC_MAP_FILE << " (run from jetson-nano/), LiDAR localization is off\n";
    }

    // local map of what the static map doesn't have (robots, game pieces), skips points the static map already explains
    DynamicLayer localMap(&staticMap);

    // odom_ekf_ poses for the LiDAR pipeline's deskew and guess, declared before ekfLoop so it outlives the callback
    PoseBuffer poseBuffer;

    // link and path file settings are in config/constants.h ([NANO])
    Pose startPose{0.0, 0.0, 0.0};
    std::vector<PathFlag> pathFlags;
    const std::vector<ALS_Path> paths = Path::buildAllPathsFromJerryIO(NANO_PATH_FILE, startPose, pathFlags);
    if (paths.empty()) {
        std::cerr << "No paths loaded from " << NANO_PATH_FILE << "\n";
        return 1;
    }

    const SerialProtocol::Transport transport = NANO_LINK_USE_USB ? SerialProtocol::Transport::USB : SerialProtocol::Transport::RS485;
    SerialLink link(NANO_LINK_DEVICE, NANO_LINK_BAUD, NANO_DE_GPIO, packets::buildLinkConfig(), transport);

    BNO085 imu(BNO085::Config{});

    // a folder for this run's EKF log, if it can't be opened warn and run without logging
    EkfLogger ekfLog;
    if (!ekfLog.open(EkfLogger::runDir(EKF_LOG_ROOT))) {
        std::cerr << "Could not open the EKF log under " << EKF_LOG_ROOT << ", running without logging\n";
    }
    EkfLoop ekfLoop(link, imu, &ekfLog);

    // LiDAR localization, only with the static map and the driver. the pose buffer and pipeline subscribe before
    // ekfLoop.start(), so the buffer gets every odom_ekf_ pose and the pipeline sees the start pose's reset
    std::string lidarOff; // why LiDAR localization is off, empty while it's on
    std::vector<LidarTransform> lidarTransforms;
    std::optional<LidarPipeline> pipeline;
#ifndef ROBOTCORE_HAVE_LIDAR_DRIVER
    lidarOff = "the LiDAR driver wasn't built (no Slamtec SDK)";
#endif
    if (!LIDAR_ENABLED) {
        lidarOff = "LIDAR_ENABLED is false";
    }
    else if (!mapLoaded) {
        lidarOff = "the static map didn't load";
    }
    if (lidarOff.empty()) {
        try {
            for (const LidarMount& mount : lidarMounts()) {
                lidarTransforms.emplace_back(mount);
            }
            poseBuffer.subscribe(ekfLoop.dualEkf());
            pipeline.emplace(ekfLoop.dualEkf(), poseBuffer, &staticMap, &localMap);
        } catch (const std::invalid_argument& e) {
            lidarOff = std::string("a LiDAR mount in constants.h is invalid: ") + e.what();
        }
    }

    // motion controllers (tuning in config/constants.h).
    MPC mpc;

    // main_ekf_'s pose in the field frame for the MPC
    PathFollower pathFollower(mpc, link, ekfLoop.poseSource());

    // reseeds main_ekf_ at the start pose when each auton starts
    Autonomous autonomous(pathFollower, link, paths, pathFlags, ekfLoop.resetCallback());

    installShutdownHandlers();

    // keep trying until the brain link opens
    while (!link.start()) {
        if (shutdownRequested()) {
            return 0;
        }
        std::cerr << "Could not start the brain link, retrying\n";
        std::this_thread::sleep_for(std::chrono::milliseconds(NANO_START_RETRY_MS));
    }

    // heading for odom_ekf_, tried NANO_IMU_START_TRIES times. if it never starts, run without it, odom_ekf_ marks
    // the IMU invalid every cycle and uses the wheels, so a loose IMU cable doesn't stop the auton
    bool imuStarted = false;
    for (int attempt = 1; attempt <= NANO_IMU_START_TRIES && !imuStarted; ++attempt) {
        if (shutdownRequested()) {
            return 0;
        }
        imuStarted = imu.start();
        if (!imuStarted && attempt < NANO_IMU_START_TRIES) {
            std::cerr << "Could not start the BNO085 (try " << attempt << " of " << NANO_IMU_START_TRIES << "), retrying\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(NANO_START_RETRY_MS));
        }
    }
    if (!imuStarted) {
        std::cerr << "WARNING: the BNO085 didn't start after " << NANO_IMU_START_TRIES
                  << " tries, running without the IMU (odometry heading from the wheels only)\n";
    }

    // start main_ekf_ at the auton's first pose
    ekfLoop.start(startPose);

    // the LiDARs and registration thread, after the start pose is set
#ifdef ROBOTCORE_HAVE_LIDAR_DRIVER
    std::optional<LidarRunner> lidar;
    if (pipeline) {
        lidar.emplace(*pipeline, lidarTransforms);
        if (lidar->start() == 0) {
            lidarOff = "no LiDAR driver started";
        }
    }
#endif
    if (lidarOff.empty()) {
        std::cout << "LiDAR localization is on\n";
    }
    else {
        std::cerr << "WARNING: LiDAR localization is off, " << lidarOff << ", main_ekf_ runs on odometry only\n";
    }

    autonomous.run();

    // stop the LiDARs before the filters they feed
#ifdef ROBOTCORE_HAVE_LIDAR_DRIVER
    if (lidar) {
        lidar->stop();
    }
#endif

    // stop the loop before the IMU it reads
    ekfLoop.stop();
    imu.stop();

    // write what's still queued now that the loop has stopped
    ekfLog.close();

    // give the link a few ticks to send the final stop
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    return 0;
}
