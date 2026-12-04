#include "perception/lidar/lidarPipeline.hpp"

#include <cmath>

#include "localization/ekf/se2.hpp"
#include "utils/mathHelpers.hpp"

LidarPipeline::LidarPipeline(EkfInterface& ekf, const PoseBuffer& odom, const MapLayer* staticMap, const MapLayer* localMap)
    : m_ekf(ekf),
      m_odom(odom),
      m_icp(staticMap, localMap, IcpMapMode::STATIC_PLUS_LOCAL) {
    // TODO(#151): m_ekf.onPoseReset() -> set m_resetPending, so step() resets on its own thread
}

void LidarPipeline::addScan(const RobotScan& scan) {
    m_merger.addScan(scan);
}

FrameOutcome LidarPipeline::step(int64_t nowUs) {
    // TODO(#151): applyPendingReset()
    // TODO(#151): 1. m_merger.build(m_odom), if nothing or no points return record(NO_CLOUD)
    // TODO(#151): 2. m_downsampler.doubleDownsample(cloud), convert P_hat to Eigen points
    // TODO(#151): 3. initialGuess(cloud.tRefUs), if nothing return record(NO_GUESS)
    // TODO(#151): 4. m_icp.align(points, tInit, m_threshold.tau(), m_threshold.sigma()),
    //             then m_threshold.update(tInit, result.pose), then the local map update (#145) with P_merge
    // TODO(#151): 5. gate(result, tInit), if it rejects return record(that outcome)
    //             covariance(result, flags), if nothing return record(SINGULAR)
    //             set SINGLE_SENSOR, NOT_CONVERGED and DROPPED_POINTS in flags from the cloud and the result
    // TODO(#151): if publishing, submitLidarMeasurement({t_ref, result.pose, cov, flags}),
    //             store nowUs - t_ref as the latency, return record(PUBLISHED), otherwise record(NOT_PUBLISHING)
    // TODO(#151): re-localization from nearby seeds after LIDAR_RELOC_REJECTS rejections, if LIDAR_RELOC_ENABLED
    (void)nowUs;
    return record(FrameOutcome::NO_CLOUD);
}

void LidarPipeline::setPublishing(bool enabled) {
    m_publishing = enabled;
}

bool LidarPipeline::publishing() const {
    return m_publishing;
}

PipelineStats LidarPipeline::stats() const {
    std::lock_guard<std::mutex> lock(m_statsMutex);
    return m_stats;
}

std::optional<Pose> LidarPipeline::initialGuess(int64_t tRefUs) const {
    // if main has a pose at t_ref, return it 
    const std::optional<StampedPose> mainPose = m_ekf.mainPoseAt(tRefUs);
    if (mainPose.has_value()) {
        return mainPose->pose;
    }

    // otherwise main's latest pose, and odom's pose at that time and at t_ref
    const StampedPose latest = m_ekf.mainPoseLatest();
    const std::optional<Pose> odomPoseLatest = m_odom.poseAt(latest.tUs);
    const std::optional<Pose> odomPoseRef = m_odom.poseAt(tRefUs);

    // if odom has nothing at either time, return nothing
    if (!odomPoseLatest || !odomPoseRef) {
        return std::nullopt;
    }

    // odom's motion from the latest time to t_ref, applied to main's latest pose
    const Pose odomMotion = se2::between(*odomPoseLatest, *odomPoseRef);
    return se2::compose(latest.pose, odomMotion);
}

FrameOutcome LidarPipeline::gate(const IcpResult& result, const Pose& tInit) {
    // if too few correspondences hit the static layer, reject
    if (result.staticCorrespondences < LIDAR_GATE_MIN_STATIC) {
        return FrameOutcome::TOO_FEW_STATIC;
    }

    // how far ICP moved (in) and turned (rad) the guess, heading the short way around
    const double moveIn = std::hypot(result.pose.x - tInit.x, result.pose.y - tInit.y);
    const double turnRad = std::abs(utils::wrapAngle(result.pose.theta - tInit.theta));

    // if ICP moved or turned the guess more than the max correction, reject
    if (moveIn > LIDAR_GATE_MAX_CORRECTION_IN || turnRad > LIDAR_GATE_MAX_CORRECTION_RAD) {
        return FrameOutcome::CORRECTION_TOO_LARGE;
    }

    return FrameOutcome::PUBLISHED;
}

std::optional<Eigen::Matrix3d> LidarPipeline::covariance(const IcpResult& result, uint32_t& healthFlags) {
    // TODO(#151): eigen-decompose result.hessian (SelfAdjointEigenSolver)
    // TODO(#151): if the smallest eigenvalue is below LIDAR_GATE_MIN_EIGEN_RATIO of the largest, return nothing
    // TODO(#151): Σ = s² · H⁻¹ with s² from result.meanResidual (A8 units: in², rad²)
    // TODO(#151): for each eigenvector weaker than LIDAR_DEGENERATE_EIGEN_RATIO of the largest, add
    //             LIDAR_DEGENERATE_SIGMA_IN² along it and set lidar_health::DEGENERATE
    (void)result;
    (void)healthFlags;
    return std::nullopt;
}

void LidarPipeline::applyPendingReset() {
    // TODO(#151): if m_resetPending is set, clear it, m_threshold.reset(), and reset the local map (#145)
}

FrameOutcome LidarPipeline::record(FrameOutcome outcome) {
    // TODO(#151): under m_statsMutex, count outcome, and update rejectStreak (gate rejections add 1,
    //             PUBLISHED and NOT_PUBLISHING reset it, NO_CLOUD and NO_GUESS leave it)
    return outcome;
}
