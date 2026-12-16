#include "perception/lidar/lidarLocalization.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

#include "config/constants/lidarConstants.hpp"
#include "utils/helpers.hpp"
#include "config/constants/mathConstants.hpp"
#include "protocol/packets.hpp"

namespace {

/**
 * @brief Frames that passed every gate so far, published or not.
 *
 * @param stats The pipeline's counts.
 * @return uint32_t PUBLISHED, NOT_PUBLISHING, RECOVERED and RELOCALIZED frames.
 */
uint32_t passedFrames(const PipelineStats& stats) {
    uint32_t passed = 0;
    for (FrameOutcome outcome : {FrameOutcome::PUBLISHED, FrameOutcome::NOT_PUBLISHING, FrameOutcome::RECOVERED,
                                 FrameOutcome::RELOCALIZED}) {
        passed += stats.outcomes[static_cast<std::size_t>(outcome)];
    }
    return passed;
}

}

#ifdef ROBOTCORE_HAVE_LIDAR_DRIVER
#include <filesystem>

#include "perception/lidar/lidarDriver.hpp"

/**
 * @brief The C1 drivers. Each sweep goes through its sensor's transform into the pipeline.
 */
struct LidarLocalization::Drivers {
    static constexpr bool BUILT = true; ///< the Slamtec driver is linked

    /**
     * @brief Starts a driver for every sensor with a port in constants/. Either can fail, the pipeline runs on one.
     *
     * @param pipeline Gets every sweep. Must outlive the drivers.
     * @param transforms One per sensor. Must outlive the drivers.
     * @return std::size_t Drivers started.
     */
    std::size_t start(LidarPipeline& pipeline, const std::vector<LidarTransform>& transforms) {
        for (const LidarTransform& transform : transforms) {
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
            const bool started = driver->start([&pipeline, &transform](const Scan& scan) {
                pipeline.addScan(transform.toRobotFrame(scan));
            });
            if (!started) {
                std::cerr << "Could not start LiDAR " << name << " on " << cfg.device << ", running without it\n";
                continue;
            }
            m_started.push_back(std::move(driver));
        }
        return m_started.size();
    }

    /**
     * @brief Stops every started driver, no new sweeps after this.
     */
    void stop() {
        for (const std::unique_ptr<LidarDriver>& driver : m_started) {
            driver->stop();
        }
        m_started.clear();
    }

    std::vector<std::unique_ptr<LidarDriver>> m_started; ///< the drivers that started
};
#else
/**
 * @brief No Slamtec SDK in this build, so no drivers. The constructor turns LiDAR localization off.
 */
struct LidarLocalization::Drivers {
    static constexpr bool BUILT = false; ///< the Slamtec driver isn't linked

    std::size_t start(LidarPipeline&, const std::vector<LidarTransform>&) { return 0; }
    void stop() {}
};
#endif

LidarLocalization::LidarLocalization() : m_drivers(std::make_unique<Drivers>()) {
    if (!LIDAR_ENABLED) {
        turnOff("LIDAR_ENABLED is false");
        return;
    }
    // if ROBOTCORE_LIDAR_OFF is set leave the C1 ports free, so lidar_record can record them during the run
    if (std::getenv("ROBOTCORE_LIDAR_OFF") != nullptr) {
        turnOff("ROBOTCORE_LIDAR_OFF is set");
        return;
    }
    if (!Drivers::BUILT) {
        turnOff("the LiDAR driver wasn't built (no Slamtec SDK)");
        return;
    }

    // static field map, the slice at the LiDARs' scan height (settings in config/constants/ [LIDAR])
    if (!m_staticMap.load(LIDAR_0_HEIGHT_IN)) {
        turnOff(std::string("the static field map didn't load from ") + LIDAR_STATIC_MAP_FILE
                + " (reason above, looked for from where the program runs and from the program's folder up)");
        return;
    }

    // one transform per mount, a bad mount in constants/ throws
    try {
        for (const LidarMount& mount : lidarMounts()) {
            m_transforms.emplace_back(mount);
        }
    }
    catch (const std::invalid_argument& e) {
        m_transforms.clear();
        turnOff(std::string("a LiDAR mount in constants/ is invalid: ") + e.what());
    }
}

LidarLocalization::~LidarLocalization() {
    stop();
}

void LidarLocalization::attach(EkfInterface& ekf) {
    // off, or already attached
    if (!m_offReason.empty() || m_pipeline) {
        return;
    }

    // the pipeline subscribes to pose resets in its constructor
    m_poseBuffer.subscribe(ekf);
    m_pipeline.emplace(ekf, m_poseBuffer, &m_staticMap, &m_localMap);
}

bool LidarLocalization::start() {
    // already running
    if (m_running) {
        return true;
    }

    if (m_offReason.empty() && !m_pipeline) {
        turnOff("attach() wasn't called before start()");
    }
    if (m_offReason.empty() && m_drivers->start(*m_pipeline, m_transforms) == 0) {
        turnOff("no LiDAR driver started (check LIDAR_0_DEVICE and LIDAR_1_DEVICE)");
    }

    // one registration frame per sweep
    if (m_offReason.empty()) {
        m_running = true;
        m_thread = std::thread(&LidarLocalization::run, this);
        std::cout << "LiDAR localization is on\n";
        return true;
    }

    std::cerr << "WARNING: LiDAR localization is off, " << m_offReason << ", main_ekf_ runs on odometry only\n";
    return false;
}

void LidarLocalization::stop() {
    // no new sweeps once the drivers stop
    m_drivers->stop();

    // run() exits after its current frame
    m_running = false;
    if (m_thread.joinable()) {
        m_thread.join();
    }
}

const std::string& LidarLocalization::offReason() const {
    return m_offReason;
}

uint8_t LidarLocalization::statusFlags() const {
    if (!m_running) {
        return packets::nanoStatus::LIDAR_OFF;
    }
    const int64_t nowUs = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    const int64_t lastPassUs = m_lastPassUs;
    // if a frame passed every gate within LIDAR_READY_TIMEOUT_MS the LiDAR is ready
    if (lastPassUs > 0 && nowUs - lastPassUs <= static_cast<int64_t>(LIDAR_READY_TIMEOUT_MS) * 1000) {
        return packets::nanoStatus::LIDAR_READY;
    }
    return 0;
}

void LidarLocalization::turnOff(const std::string& reason) {
    if (m_offReason.empty()) {
        m_offReason = reason;
    }
}

void LidarLocalization::run() {
    Ticker ticker(static_cast<double>(LIDAR_SWEEP_US) / 1e6);
    PipelineStats printed;
    auto nextPrint = std::chrono::steady_clock::now() + std::chrono::duration<double>(LIDAR_STATS_PRINT_SEC);
    uint32_t passedSeen = 0;
    while (m_running) {
        // same clock as the scans and the EKF
        const int64_t nowUs = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        m_pipeline->step(nowUs);

        // if more frames passed every gate than last step mark the LiDAR ready now
        const uint32_t passed = passedFrames(m_pipeline->stats());
        if (passed != passedSeen) {
            passedSeen = passed;
            m_lastPassUs = nowUs;
        }

        // every LIDAR_STATS_PRINT_SEC print how the frames since the last print ended
        if (LIDAR_STATS_PRINT_SEC > 0.0 && std::chrono::steady_clock::now() >= nextPrint) {
            nextPrint += std::chrono::duration<double>(LIDAR_STATS_PRINT_SEC);
            const PipelineStats now = m_pipeline->stats();
            std::string line;
            for (std::size_t i = 0; i < FRAME_OUTCOME_COUNT; ++i) {
                const uint32_t count = now.outcomes[i] - printed.outcomes[i];
                if (count > 0) {
                    line += std::string(" ") + frameOutcomeName(static_cast<FrameOutcome>(i)) + " " + std::to_string(count);
                }
            }
            const FrameDiagnostics last = m_pipeline->lastFrame();
            std::cerr << "[LiDAR] frames:" << (line.empty() ? " none" : line) << ", last " << frameOutcomeName(last.outcome)
                      << " with " << last.icpPoints << " ICP points";
            // the guess is where main_ekf_ puts the robot, the fit is where the LiDAR puts it
            char poses[128];
            if (last.guess) {
                std::snprintf(poses, sizeof(poses), ", ekf (%.1f, %.1f) %.1f deg", last.guess->x, last.guess->y,
                              last.guess->theta * DEG_PER_RAD);
                std::cerr << poses;
            }
            if (last.result) {
                std::snprintf(poses, sizeof(poses), ", lidar (%.1f, %.1f) %.1f deg", last.result->pose.x, last.result->pose.y,
                              last.result->pose.theta * DEG_PER_RAD);
                std::cerr << poses;
            }
            std::cerr << "\n";
            printed = now;
        }
        ticker.wait();
    }
}
