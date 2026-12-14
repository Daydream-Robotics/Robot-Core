#include "localization/ekf/mockEkf.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "localization/ekf/dualEkf.hpp"

MockEkf::MockEkf(const DriftConfig& drift, double odomRateHz, const FullEkfNoise& noise, uint32_t seed)
    : m_drift(drift), m_odomPeriodUs(1e6 / odomRateHz), m_full(noise), m_rng(seed) {}

void MockEkf::step(const StampedPose& truth) {
    if (!m_started) {
        // first call, start odom at truth and seed main_ekf_ there with the start covariance, like EkfLoop::start()
        m_odom = truth.pose;
        m_full.setPose(StampedPose{truth.tUs, truth.pose, startCov()});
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

        // main_ekf_ gets the same drifted motion as an increment, like odom_ekf_'s onIncrement on the robot
        PoseIncrement inc{m_lastTruth.tUs, truth.tUs, delta, incrementCov(delta, dt)};

        // if there was a reset since the last step, FullEkf drops an increment that starts before it, so send only
        // the part of the motion after the reset
        if (m_resetUs.has_value()) {
            // fraction of this step after the reset, 0 to 1
            const double afterReset = std::clamp(static_cast<double>(truth.tUs - *m_resetUs) /
                                                 static_cast<double>(truth.tUs - m_lastTruth.tUs), 0.0, 1.0);

            // the drifted motion scaled to that fraction, starting at the reset
            inc.t0Us = std::clamp(*m_resetUs, m_lastTruth.tUs, truth.tUs);
            inc.delta.x *= afterReset;
            inc.delta.y *= afterReset;
            inc.delta.theta *= afterReset;
            inc.cov = incrementCov(inc.delta, dt * afterReset);

            // clear the reset so the next step sends the full motion
            m_resetUs.reset();
        }

        // then applies the queued measurements stamped up to truth.tUs
        m_full.predict(inc);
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
    return m_full.poseAt(tUs);
}

StampedPose MockEkf::mainPoseLatest() const {
    return m_full.latest();
}

void MockEkf::submitLidarMeasurement(const LidarMeasurement& m) {
    // record it for test checks
    m_submitted.push_back(m);

    // queued on main_ekf_ the same way DualEkf does it, gated and applied by the first step() that reaches its stamp
    m_full.submit(DualEkf::toPoseMeasurement(m));
}

void MockEkf::onPoseReset(PoseCallback cb) {
    m_full.onPoseReset(std::move(cb));
}

const std::vector<LidarMeasurement>& MockEkf::submitted() const {
    return m_submitted;
}

FullEkf& MockEkf::full() {
    return m_full;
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

    // main_ekf_ starts over at the new pose and tells the subscribers, odom continues unchanged.
    // FullEkf refuses a covariance that isn't positive definite, so a zero one gets the start covariance
    StampedPose reset = p;
    if (reset.cov.llt().info() != Eigen::Success) {
        reset.cov = startCov();
    }
    m_full.setPose(reset);
}

Eigen::Matrix3d MockEkf::poseCov() {
    // variances on the diagonal, x, y, θ order
    return Eigen::Vector3d(MOCK_EKF_POSE_SIGMA_IN * MOCK_EKF_POSE_SIGMA_IN,
                           MOCK_EKF_POSE_SIGMA_IN * MOCK_EKF_POSE_SIGMA_IN,
                           MOCK_EKF_POSE_SIGMA_RAD * MOCK_EKF_POSE_SIGMA_RAD).asDiagonal();
}

Eigen::Matrix3d MockEkf::startCov() {
    // variances on the diagonal, x, y, θ order
    return Eigen::Vector3d(FULL_EKF_INIT_XY_SIGMA * FULL_EKF_INIT_XY_SIGMA,
                           FULL_EKF_INIT_XY_SIGMA * FULL_EKF_INIT_XY_SIGMA,
                           FULL_EKF_INIT_THETA_SIGMA * FULL_EKF_INIT_THETA_SIGMA).asDiagonal();
}

Eigen::Matrix3d MockEkf::incrementCov(const Pose& delta, double dt) const {
    // std devs: the scale error on each axis's travel plus the random walk, the heading bias over dt, each floored
    const double sigmaX = std::max(std::abs(m_drift.scaleError * delta.x) + m_drift.randomWalkIn, MOCK_EKF_STEP_SIGMA_IN);
    const double sigmaY = std::max(std::abs(m_drift.scaleError * delta.y) + m_drift.randomWalkIn, MOCK_EKF_STEP_SIGMA_IN);
    const double sigmaTheta = std::max(std::abs(m_drift.headingBiasRadPerS * dt), MOCK_EKF_STEP_SIGMA_RAD);
    return Eigen::Vector3d(sigmaX * sigmaX, sigmaY * sigmaY, sigmaTheta * sigmaTheta).asDiagonal();
}
