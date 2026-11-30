#include "localization/ekf/realEkfAdapter.hpp"

#include <utility>

RealEkfAdapter::RealEkfAdapter(OdomEkf& odom, FullEkf& full) : m_odom(odom), m_full(full) {}

void RealEkfAdapter::onOdomPose(PoseCallback cb) {
    // TODO: hand cb to m_odom.onPose(), moved
    (void)cb;
}

std::optional<StampedPose> RealEkfAdapter::mainPoseAt(int64_t tUs) const {
    // TODO: return m_full.poseAt(tUs)
    (void)tUs;
    return std::nullopt;
}

StampedPose RealEkfAdapter::mainPoseLatest() const {
    // TODO: return m_full.latest()
    return StampedPose{};
}

void RealEkfAdapter::submitLidarMeasurement(const LidarMeasurement& m) {
    // TODO: m_full.submit(toPoseMeasurement(m))
    (void)m;
}

void RealEkfAdapter::onPoseReset(PoseCallback cb) {
    // TODO: hand cb to m_full.onPoseReset(), moved
    (void)cb;
}

PoseMeasurement RealEkfAdapter::toPoseMeasurement(const LidarMeasurement& m) {
    PoseMeasurement result;

    // same sweep-end time, field pose, covariance, and health, the types already match
    result.tUs = m.tUs;
    result.pose = m.pose;
    result.cov = m.cov;
    result.healthFlags = m.healthFlags;
    // LiDAR measurements are ICP matches, picks ICP's gate, floor, and stats
    result.source = MeasurementSource::ICP;

    return result;
}
