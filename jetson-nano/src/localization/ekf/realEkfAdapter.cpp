#include "localization/ekf/realEkfAdapter.hpp"

#include <utility>

RealEkfAdapter::RealEkfAdapter(OdomEkf& odom, FullEkf& full) : m_odom(odom), m_full(full) {}

void RealEkfAdapter::onOdomPose(PoseCallback cb) {
    // all odom_ekf_ pose to the LiDAR side
    m_odom.onPose(std::move(cb));
}

std::optional<StampedPose> RealEkfAdapter::mainPoseAt(int64_t tUs) const {
    // main_ekf_ history lookup
    return m_full.poseAt(tUs);
}

StampedPose RealEkfAdapter::mainPoseLatest() const {
    // main_ekf_ newest pose
    return m_full.latest();
}

void RealEkfAdapter::submitLidarMeasurement(const LidarMeasurement& m) {
    // queue it as an ICP measurement, main_ekf_ applies it at its stamp on the next predict()
    m_full.submit(toPoseMeasurement(m));
}

void RealEkfAdapter::onPoseReset(PoseCallback cb) {
    // main_ekf_ resets to the LiDAR side
    m_full.onPoseReset(std::move(cb));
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
