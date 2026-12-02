#include "localization/ekf/ekfRunner.hpp"

#include "config/constants.h"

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
    // TODO: false if already running
    // TODO: m_main.setPose with startPose, the current time, and the FULL_EKF_INIT_* covariance (#189)
    // TODO: m_adapter.reset(), m_seeded = true, m_running = true, start m_thread on run()
    (void)startPose;
    return false;
}

void EkfRunner::stop() {
    // TODO: m_running = false, join m_thread if joinable
}

std::optional<StampedPose> EkfRunner::mainPose(int64_t nowUs) const {
    // TODO: nothing if not seeded, the link is down, or nowUs - m_lastSampleUs > EKF_STALE_US
    // TODO: otherwise m_main.latest()
    (void)nowUs;
    return std::nullopt;
}

Twist EkfRunner::odomTwist() const {
    return m_odom.twist();
}

void EkfRunner::run() {
    // TODO: while m_running, cycle() then sleep until the next 1 / EKF_RUNNER_RATE_HZ tick
}

void EkfRunner::cycle() {
    // TODO: newest link sample, skip if it is the same one as last cycle
    // TODO: m_adapter.reset() if the link dropped since the last sample
    // TODO: m_adapter.convert(sample, m_imu), m_odom.step(inputs) if it returned one
    // TODO: m_lastSampleUs = the sample's time
}
