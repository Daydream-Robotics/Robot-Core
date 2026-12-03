#include "localization/ekf/mockEkf.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "utils/mathHelpers.hpp"

MockEkf::MockEkf(const DriftConfig& drift, double odomRateHz, double fusionGain, uint32_t seed)
    : m_drift(drift), m_odomPeriodUs(1e6 / odomRateHz), m_fusionGain(fusionGain), m_rng(seed) {}

void MockEkf::step(const StampedPose& truth) {
    if (!m_started) {
        // first call, start both poses at truth
        m_odom = truth.pose;
        m_main = truth.pose;
        // publish the first sample
        m_nextPublishUs = truth.tUs;
        m_started = true;
    }
    else {
        // true motion since the last step, in the old pose's frame
        Pose delta = se2::between(m_lastTruth.pose, truth.pose);
        // time since the last step (s)
        const double dt = static_cast<double>(truth.tUs - m_lastTruth.tUs) / 1e6;

        // drift: scale error, random walk, heading bias
        delta.x *= (1.0 + m_drift.scaleError);
        delta.x += m_drift.randomWalkIn * m_noise(m_rng);
        delta.y *= (1.0 + m_drift.scaleError);
        delta.y += m_drift.randomWalkIn * m_noise(m_rng);
        delta.theta += m_drift.headingBiasRadPerS * dt;

        // move odom by the full drifted motion
        m_odom = se2::compose(m_odom, delta);

        // if there was a reset since the last step, move main by only the part of the motion after it
        if (m_resetUs.has_value()) {
            // fraction of this step after the reset, 0 to 1
            const double afterReset = std::clamp(static_cast<double>(truth.tUs - *m_resetUs) /
                                                 static_cast<double>(truth.tUs - m_lastTruth.tUs), 0.0, 1.0);

            // the drifted motion scaled to that fraction
            Pose mainDelta = delta;
            mainDelta.x *= afterReset;
            mainDelta.y *= afterReset;
            mainDelta.theta *= afterReset;

            m_main = se2::compose(m_main, mainDelta);

            // clear the reset so the next step moves main by the full motion
            m_resetUs.reset();
        }
        // otherwise move main by the full drifted motion
        else {
            m_main = se2::compose(m_main, delta);
        }
    }

    // save main and drop entries older than the history window
    m_history.push_back(StampedPose{truth.tUs, m_main, poseCov()});
    while (m_history.back().tUs - m_history.front().tUs > MOCK_EKF_HISTORY_US) {
        m_history.pop_front();
    }

    // publish odom when it is due
    if (truth.tUs >= m_nextPublishUs) {
        const StampedPose odom{truth.tUs, m_odom, poseCov()};
        for (const PoseCallback& cb : m_odomCallbacks) {
            cb(odom);
        }
        // next publish time after now, skips any missed while steps were slow
        while (m_nextPublishUs <= truth.tUs) {
            m_nextPublishUs += static_cast<int64_t>(m_odomPeriodUs);
        }
    }

    // truth for the next step
    m_lastTruth = truth;
}

void MockEkf::onOdomPose(PoseCallback cb) {
    m_odomCallbacks.push_back(std::move(cb));
}

std::optional<StampedPose> MockEkf::mainPoseAt(int64_t tUs) const {
    // empty, or outside the history
    if (m_history.empty() || tUs < m_history.front().tUs || tUs > m_history.back().tUs) {
        return std::nullopt;
    }

    // binary search for the first entry at or after tUs
    int lo = 0;
    int hi = static_cast<int>(m_history.size()) - 1;
    while (lo < hi) {
        const int mid = (lo + hi) / 2;
        if (m_history[mid].tUs < tUs) {
            lo = mid + 1;
        } 
        else {
            hi = mid;
        }
    }

    // exact hit
    const StampedPose& b = m_history[lo];
    if (b.tUs == tUs) {
        return b;
    }

    // entry just before tUs
    const StampedPose& a = m_history[lo - 1];
    // fraction of the way from a to b
    const double alpha = static_cast<double>(tUs - a.tUs) / static_cast<double>(b.tUs - a.tUs);

    // x and y linear, heading the short way around
    const Pose p{a.pose.x + alpha * (b.pose.x - a.pose.x),
                 a.pose.y + alpha * (b.pose.y - a.pose.y),
                 utils::wrapAngle(a.pose.theta + alpha * utils::wrapAngle(b.pose.theta - a.pose.theta))};

    // covariance from the nearer entry
    return StampedPose{tUs, p, alpha < 0.5 ? a.cov : b.cov};
}

StampedPose MockEkf::mainPoseLatest() const {
    // nothing stepped yet, no real time
    if (m_history.empty()) {
        return StampedPose{0, m_main, poseCov()};
    }
    // newest main pose
    return m_history.back();
}

void MockEkf::submitLidarMeasurement(const LidarMeasurement& m) {
    // record it for test checks
    m_submitted.push_back(m);

    // main's pose at the measurement's time, if it's outside the history return without correcting
    const std::optional<StampedPose> mainPose = mainPoseAt(m.tUs);
    if (mainPose == std::nullopt) {
        return;
    }

    // m_fusionGain of the error between the measurement and main at m.tUs, heading the short way around
    const double dx = m_fusionGain * (m.pose.x - mainPose->pose.x);
    const double dy = m_fusionGain * (m.pose.y - mainPose->pose.y);
    const double dTheta = m_fusionGain * utils::wrapAngle(m.pose.theta - mainPose->pose.theta);

    // shift main by the correction
    m_main.x += dx;
    m_main.y += dy;
    m_main.theta = utils::wrapAngle(m_main.theta + dTheta);

    // shift every history entry from m.tUs on by the same correction
    for (StampedPose& entry : m_history) {
        if (entry.tUs >= m.tUs) {
            entry.pose.x += dx;
            entry.pose.y += dy;
            entry.pose.theta = utils::wrapAngle(entry.pose.theta + dTheta);
        }
    }
}

void MockEkf::onPoseReset(PoseCallback cb) {
    m_resetCallbacks.push_back(std::move(cb));
}

const std::vector<LidarMeasurement>& MockEkf::submitted() const {
    return m_submitted;
}

void MockEkf::firePoseReset(const StampedPose& p) {
    // if this is before the first step(), start odom and truth at p and publish from p.tUs
    if (!m_started) {
        m_odom = p.pose;
        m_lastTruth = p;
        m_nextPublishUs = p.tUs;
        m_started = true;
    }
    // if already started, mark the reset time for the next step()
    else {
        m_resetUs = p.tUs;
    }

    // main starts over at the new pose, odom continues unchanged
    m_main = p.pose;

    // forget poses from before the reset
    m_history.clear();
    m_history.push_back(p);

    // tell subscribers after the pose is set
    for (const PoseCallback& reset : m_resetCallbacks) {
        reset(p);
    }
}

Eigen::Matrix3d MockEkf::poseCov() {
    // variances on the diagonal, x, y, θ order
    return Eigen::Vector3d(MOCK_EKF_POSE_SIGMA_IN * MOCK_EKF_POSE_SIGMA_IN,
                           MOCK_EKF_POSE_SIGMA_IN * MOCK_EKF_POSE_SIGMA_IN,
                           MOCK_EKF_POSE_SIGMA_RAD * MOCK_EKF_POSE_SIGMA_RAD).asDiagonal();
}
