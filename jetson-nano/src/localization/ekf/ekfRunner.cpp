#include "localization/ekf/ekfRunner.hpp"

#include <chrono>

#include "config/constants.h"

/**
 * @brief Current Nano steady_clock time, the same clock as the link samples.
 *
 * @return int64_t Time (us).
 */
static int64_t nowUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

EkfRunner::EkfRunner(SerialLink& link, const BNO085& imu)
    : m_link(link),
      m_imu(imu),
      m_main(FullEkfNoise{}) {
    // every odom_ekf_ step moves main_ekf_ forward by the same increment
    m_odom.onIncrement([this](const PoseIncrement& inc) {
        m_main.predict(inc);
    });
}

EkfRunner::~EkfRunner() {
    stop();
}

bool EkfRunner::start(const Pose& startPose) {
    if (m_running) {
        return false;
    }

    // seed main_ekf_ at the start pose with the known start uncertainty
    const Eigen::Matrix3d cov = Eigen::Vector3d(FULL_EKF_INIT_XY_SIGMA * FULL_EKF_INIT_XY_SIGMA,
                                                FULL_EKF_INIT_XY_SIGMA * FULL_EKF_INIT_XY_SIGMA,
                                                FULL_EKF_INIT_THETA_SIGMA * FULL_EKF_INIT_THETA_SIGMA).asDiagonal();
    const StampedPose pose = {nowUs(), startPose, cov};
    m_main.setPose(pose);

    // forget any sample from before the start
    m_adapter.reset();
    m_seeded = true;

    m_running = true;
    m_thread = std::thread(&EkfRunner::run, this);
    return true;
}

void EkfRunner::stop() {
    // run() exits after its current cycle
    m_running = false;

    // the destructor calls this even if start() never ran
    if (m_thread.joinable()) {
        m_thread.join();
    }

    // no pose for the MPC once stopped
    m_seeded = false;
}

std::optional<StampedPose> EkfRunner::mainPose(int64_t nowUs) const {
    // read once, cycle() can write it at any time
    const int64_t lastSampleUs = m_lastSampleUs;

    // unhealthy: not started, link down, no sample yet, or the EKF stopped getting samples
    if (!m_seeded || !m_link.linkUp() || lastSampleUs == 0 || nowUs - lastSampleUs > EKF_STALE_US) {
        return std::nullopt;
    }

    return m_main.latest();
}

Twist EkfRunner::odomTwist() const {
    return m_odom.twist();
}

void EkfRunner::run() {
    const std::chrono::microseconds period = std::chrono::microseconds(1000000 / EKF_RUNNER_RATE_HZ);
    std::chrono::steady_clock::time_point next = std::chrono::steady_clock::now();

    while (m_running) {
        cycle();

        // fixed ticks, so the time cycle() takes doesn't slow the rate
        next += period;

        // after a stall, restart the ticks from now
        if (std::chrono::steady_clock::now() > next) {
            next = std::chrono::steady_clock::now();
        }
        std::this_thread::sleep_until(next);
    }
}

void EkfRunner::cycle() {
    // nothing from the brain yet
    const std::optional<SerialLink::Sample> sample = m_link.latestSample();
    if (!sample) {
        return;
    }

    // newest sample time, for mainPose()'s stale check
    if (sample->tNanoUs > m_lastSampleUs) {
        m_lastSampleUs = sample->tNanoUs;
    }

    // the adapter skips repeats and restarts after a stall, onIncrement then feeds main_ekf_
    const std::optional<OdomInputs> inputs = m_adapter.convert(*sample, m_imu);
    if (inputs != std::nullopt) {
        m_odom.step(*inputs);
    }
}
