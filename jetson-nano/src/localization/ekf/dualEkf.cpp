#include "localization/ekf/dualEkf.hpp"

#include <utility>

DualEkf::DualEkf(OdomEkf& odom, FullEkf& full) : m_odom(odom), m_full(full) {}

void DualEkf::onOdomPose(PoseCallback cb) {
    // every odom_ekf_ pose to the LiDAR side
    m_odom.onPose(std::move(cb));
}

std::optional<StampedPose> DualEkf::mainPoseAt(int64_t tUs) const {
    // main_ekf_ history lookup
    return m_full.poseAt(tUs);
}

StampedPose DualEkf::mainPoseLatest() const {
    // main_ekf_ newest pose
    return m_full.latest();
}

void DualEkf::submitLidarMeasurement(const LidarMeasurement& m) {
    // queue it as an ICP measurement, main_ekf_ applies it at its stamp on the first predict() that reaches it
    m_full.submit(toPoseMeasurement(m));
}

void DualEkf::onPoseReset(PoseCallback cb) {
    // main_ekf_ resets to the LiDAR side
    m_full.onPoseReset(std::move(cb));
}

PoseMeasurement DualEkf::toPoseMeasurement(const LidarMeasurement& m) {
    PoseMeasurement result;

    // same sweep-end time, field pose, covariance, and health flags (diagnostic only), the types already match
    result.tUs = m.tUs;
    result.pose = m.pose;
    result.cov = m.cov;
    result.healthFlags = m.healthFlags;
    // LiDAR measurements are ICP matches, picks ICP's gate, floor, and stats
    result.source = MeasurementSource::ICP;

    return result;
}
