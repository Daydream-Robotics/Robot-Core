#include "perception/lidar/lidarPipeline.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "localization/ekf/se2.hpp"
#include "utils/mathHelpers.hpp"

namespace {

/**
 * @brief Time since a steady_clock time point, in whole microseconds.
 *
 * @param start Time point to measure from.
 * @return int64_t Microseconds since start.
 */
int64_t microsSince(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start).count();
}

}

LidarPipeline::LidarPipeline(EkfInterface& ekf, const PoseBuffer& odom, const MapLayer* staticMap, DynamicLayer* localMap)
    : m_ekf(ekf),
      m_odom(odom),
      m_localMap(localMap),
      m_icp(staticMap, localMap, IcpMapMode::STATIC_PLUS_LOCAL),
      m_relocIcp(staticMap, nullptr, IcpMapMode::STATIC_ONLY) {
    // on a pose reset, only set the flag, step() applies it on the registration thread. the callback copies the flag's
    // shared pointer instead of this, so it doesn't need to unsubscribe when the pipeline is destroyed
    m_ekf.onPoseReset([resetPending = m_resetPending](const StampedPose&) {
        *resetPending = true;
    });
}

void LidarPipeline::addScan(const RobotScan& scan) {
    m_merger.addScan(scan);
}

FrameOutcome LidarPipeline::step(int64_t nowUs) {
    // when this frame started, so the latency can include the time step() itself takes
    const auto stepStart = std::chrono::steady_clock::now();
    // start this frame's diagnostics, record() finishes them
    m_frame = FrameDiagnostics{};
    m_frameStart = stepStart;

    // apply a pose reset from the EKF thread before this frame
    applyPendingReset();

    // 1. deskew and merge the newest sweeps to t_ref, if there's nothing new return NO_CLOUD
    const std::optional<DeskewedCloud> cloud = m_merger.build(m_odom);
    if (!cloud) {
        return record(FrameOutcome::NO_CLOUD);
    }
    const int64_t tRef = static_cast<int64_t>(cloud->tRefUs);
    m_frame.tRefUs = tRef;
    m_frame.cloudPoints = cloud->points.size();
    m_frame.droppedPoints = cloud->dropped;
    m_frame.singleSensor = cloud->singleSensor;

    // drop local map voxels past their TTL before ICP uses the map, whatever this frame's outcome. the range prune
    // needs a trusted pose, so it stays after the checks below
    if (m_localMap) {
        m_localMap->expire(cloud->tRefUs);
    }

    // 2. downsample, then copy P_hat into ICP's point type, robot frame at t_ref
    const DownsampledCloud down = m_downsampler.doubleDownsample(*cloud);
    std::vector<Eigen::Vector2d> points;
    points.reserve(down.icp.size());
    for (const DeskewedPoint& p : down.icp) {
        points.emplace_back(p.xIn, p.yIn);
    }
    m_frame.mergePoints = down.merge.size();
    m_frame.icpPoints = points.size();

    // 3. the guess, the track moved forward by odom if tracking, otherwise main's pose at t_ref
    const std::optional<Pose> odomRef = m_odom.poseAt(tRef);

    // if tracking but odom has no pose at t_ref, or the track has run LIDAR_RELOC_TRACK_FRAMES frames, end it and use
    // main's guess. a rejected frame doesn't end the track, the next one guesses from the last passing pose again
    if (m_trackPose && (!odomRef || m_trackFrames >= LIDAR_RELOC_TRACK_FRAMES)) {
        m_trackPose.reset();
    }
    const bool tracking = m_trackPose.has_value();
    if (tracking) {
        ++m_trackFrames;
    }
    m_frame.tracking = tracking;
    m_frame.warmupFramesLeft = m_warmupFrames;

    // if tracking, the last tracked pose moved by odom's motion since then, otherwise main's pose at t_ref
    std::optional<Pose> tInit;
    if (tracking) {
        tInit = se2::compose(*m_trackPose, se2::between(m_trackOdom, *odomRef));
    }
    else {
        tInit = initialGuess(tRef);
    }
    if (!tInit) {
        return record(FrameOutcome::NO_GUESS);
    }
    m_frame.guess = tInit;

    // 4. ICP with this frame's sigma. if warming up, align wide first and use the static layer only, so a guess a few
    // inches off pulls in and the local map can't hold a wrong pose
    const double sigma = m_threshold.sigma();
    bool warmingUp = m_warmupFrames > 0;
    m_frame.sigmaIn = sigma;
    m_frame.tauIn = m_threshold.tau();
    const auto icpStart = std::chrono::steady_clock::now();
    Pose start = *tInit;
    if (warmingUp) {
        start = m_relocIcp.align(points, *tInit, LIDAR_RELOC_TAU_IN, LIDAR_RELOC_SIGMA_IN).pose;
    }
    IcpResult result = (warmingUp ? m_relocIcp : m_icp).align(points, start, m_threshold.tau(), sigma);

    // if not warming up and the static share is below LIDAR_WIDE_RETRY_STATIC_SHARE, check the fit on the static layer
    // only: align again wide then refined from the guess, and refine from the frame's pose. a static-only fit's static
    // share is always 1, so the two are compared by fit score and the result by how far the static layer moves it
    if (!warmingUp && staticShare(result) < LIDAR_WIDE_RETRY_STATIC_SHARE) {
        const Pose wide = m_relocIcp.align(points, *tInit, LIDAR_RELOC_TAU_IN, LIDAR_RELOC_SIGMA_IN).pose;
        const IcpResult retry = m_relocIcp.align(points, wide, m_threshold.tau(), sigma);
        const IcpResult anchored = m_relocIcp.align(points, result.pose, m_threshold.tau(), sigma);
        m_frame.wideRetry = true;

        // released before record() takes the same lock
        {
            std::lock_guard<std::mutex> lock(m_statsMutex);
            ++m_stats.wideRetries;
        }

        // the better static fit: the wide retry if it leads by more than LIDAR_AMBIGUITY_MARGIN, otherwise the refine
        // from the frame's pose
        const IcpResult& staticFit = fitScore(retry) > fitScore(anchored) + LIDAR_AMBIGUITY_MARGIN ? retry : anchored;

        // if the static layer alone puts the robot more than LIDAR_WIDE_RETRY_MOVE_IN or _RAD away from the frame's
        // pose, the local map was holding the fit off, so keep the static fit and restart the warm-up so the local map
        // stops adding points. the local map was built at the pose the static layer just rejected, so clear it too,
        // otherwise it pulls the fit back once the warm-up ends
        const double movedIn = std::hypot(staticFit.pose.x - result.pose.x, staticFit.pose.y - result.pose.y);
        const double turnedRad = std::abs(utils::wrapAngle(staticFit.pose.theta - result.pose.theta));
        if (movedIn > LIDAR_WIDE_RETRY_MOVE_IN || turnedRad > LIDAR_WIDE_RETRY_MOVE_RAD) {
            result = staticFit;
            if (m_localMap) {
                m_localMap->reset();
            }
            m_warmupFrames = LIDAR_WARMUP_FRAMES;
            warmingUp = true;
            m_frame.wideRetryKept = true;
        }
    }
    m_frame.icpUs = microsSince(icpStart);
    m_frame.warmingUp = warmingUp;
    m_frame.result = result;
    m_frame.staticShare = staticShare(result);
    m_frame.fitScore = fitScore(result);

    // 5. if a gate rejects it, try re-localization if it's due, otherwise return that outcome
    const FrameOutcome gated = gate(result, *tInit);
    if (gated != FrameOutcome::PUBLISHED) {
        // if the guess is off, count it toward a seed search, and widen the threshold so ICP can reach a guess error
        // larger than the current tau. passing frames narrow it again
        const bool guessOff = gated == FrameOutcome::TOO_FEW_STATIC || gated == FrameOutcome::CORRECTION_TOO_LARGE
            || gated == FrameOutcome::POOR_FIT;
        if (guessOff) {
            ++m_rejectsSinceSearch;
            m_threshold.widen();
        }

        // if ICP found a pose too far from the guess to publish, count it toward recovery. once enough frames in a row
        // agree on it, track from it. any other rejection breaks the run. not while the heading is latched wrong,
        // since that publishes nothing until the next pose reset
        if (gated == FrameOutcome::CORRECTION_TOO_LARGE && odomRef && !m_headingWrong) {
            if (countTowardRecovery(result, *odomRef)) {
                return record(FrameOutcome::RECOVERED);
            }
        }
        else {
            m_recoveryPose.reset();
            m_recoveryFrames = 0;
        }

        // due once LIDAR_RELOC_REJECTS guess-off rejections have built up since the last search or passing frame,
        // and not while the heading is latched wrong, since that publishes nothing until the next pose reset
        const bool due = LIDAR_RELOC_ENABLED && guessOff && !m_headingWrong && m_rejectsSinceSearch >= LIDAR_RELOC_REJECTS;
        if (due) {
            // restart the count, so a search that finds nothing waits another LIDAR_RELOC_REJECTS rejections
            m_rejectsSinceSearch = 0;

            // if odom has a pose at t_ref, search, since the track needs it and the buffer won't hold t_ref after the search
            if (odomRef) {
                // time the search for the stats and this frame's diagnostics
                const auto searchStart = std::chrono::steady_clock::now();
                const std::optional<IcpResult> found = relocalize(points, *tInit, sigma);
                const int64_t searchUs = microsSince(searchStart);
                m_frame.relocSearched = true;
                m_frame.searchUs = searchUs;
                // released before relocalized() or record() takes the same lock
                {
                    std::lock_guard<std::mutex> lock(m_statsMutex);
                    m_stats.lastSearchUs = searchUs;
                    m_stats.maxSearchUs = std::max(m_stats.maxSearchUs, searchUs);
                }
                // if the search found the pose, start a track from it
                if (found) {
                    m_frame.result = *found;
                    m_frame.staticShare = staticShare(*found);
                    m_frame.fitScore = fitScore(*found);
                    return relocalized(*found, *odomRef);
                }
            }
        }
        return record(gated);
    }

    // the guess passed the gates, so a run of too-large frames is over
    m_recoveryPose.reset();
    m_recoveryFrames = 0;

    // if the heading was found wrong since the last pose reset, publish nothing until the next one
    if (m_headingWrong) {
        return record(FrameOutcome::HEADING_WRONG);
    }

    // if the heading check is due, compare the fitted pose with its 90 deg rotations
    ++m_framesSinceCheck;
    if (m_checkPending || m_framesSinceCheck >= LIDAR_AMBIGUITY_EVERY_FRAMES) {
        const auto checkStart = std::chrono::steady_clock::now();
        const HeadingCheck heading = checkHeading(points, *tInit, result.pose, sigma);
        m_frame.headingChecked = true;
        m_frame.heading = heading;
        m_frame.headingCheckUs = microsSince(checkStart);

        // if another rotation clearly fits better LIDAR_HEADING_WRONG_CHECKS times in a row, latch the heading as wrong
        // until the next pose reset. one WRONG alone can be noise or the field's symmetry, so until then it's handled
        // like AMBIGUOUS: nothing is published and the next passing frame checks again
        if (heading == HeadingCheck::WRONG) {
            ++m_wrongChecks;
            if (m_wrongChecks >= LIDAR_HEADING_WRONG_CHECKS) {
                m_headingWrong = true;
                return record(FrameOutcome::HEADING_WRONG);
            }
            m_checkPending = true;
            return record(FrameOutcome::AMBIGUOUS);
        }
        m_wrongChecks = 0;

        // if another rotation fits about as well, check again next frame
        if (heading == HeadingCheck::AMBIGUOUS) {
            m_checkPending = true;
            return record(FrameOutcome::AMBIGUOUS);
        }

        // otherwise the check passed
        m_checkPending = false;
        m_framesSinceCheck = 0;
    }

    // health bits from the cloud and the ICP result
    uint32_t flags = 0;
    if (cloud->singleSensor) {
        flags |= lidar_health::SINGLE_SENSOR;
    }
    if (cloud->dropped > 0) {
        flags |= lidar_health::DROPPED_POINTS;
    }
    if (!result.converged) {
        flags |= lidar_health::NOT_CONVERGED;
    }
    if (tracking) {
        flags |= lidar_health::RELOCALIZED;
    }

    // covariance, if H constrains nothing return SINGULAR before the threshold or local map see this frame
    const std::optional<Eigen::Matrix3d> cov = covariance(result, sigma, flags);
    if (!cov) {
        return record(FrameOutcome::SINGULAR);
    }

    // the guess isn't off, so restart the count toward a seed search
    m_rejectsSinceSearch = 0;

    // if warming up, count this passing frame toward the end of the warm-up
    if (warmingUp) {
        --m_warmupFrames;
    }

    // feed the correction into the threshold only for a frame that passed every check and has a covariance
    m_threshold.update(*tInit, result.pose);
    // if there's a local map and the warm-up is over, add this frame's points at the ICP pose and drop voxels out of
    // range (too old ones were already dropped before ICP)
    if (m_localMap && !warmingUp) {
        m_localMap->update(down.merge, result.pose, cloud->tRefUs);
        m_localMap->pruneOutside(result.pose, LIDAR_DYN_RANGE_MAX_IN);
    }

    // publish time is nowUs plus how long this frame has run so far (deskew, ICP, heading check)
    const int64_t elapsedUs = microsSince(stepStart);
    const FrameOutcome outcome = publish(result, *cov, flags, tRef, nowUs + elapsedUs);

    // if this frame was tracked, end the track if main's guess now passes the correction gate against it, otherwise
    // track on from its pose
    if (tracking) {
        const std::optional<Pose> mainGuess = initialGuess(tRef);
        const bool caughtUp = mainGuess && gate(result, *mainGuess) == FrameOutcome::PUBLISHED;
        if (caughtUp) {
            m_trackPose.reset();
        }
        else {
            m_trackPose = result.pose;
            m_trackOdom = *odomRef;
        }
    }

    return outcome;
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

FrameDiagnostics LidarPipeline::lastFrame() const {
    std::lock_guard<std::mutex> lock(m_statsMutex);
    return m_lastFrame;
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

    // if too few of the points matched anything, the fit isn't trustworthy even with enough static matches
    if (result.inlierRatio < LIDAR_GATE_MIN_INLIER_RATIO) {
        return FrameOutcome::POOR_FIT;
    }

    // if ICP stopped before taking a single step (the solve failed or went non-finite), its pose is just the guess,
    // and publishing it would feed main_ekf_ its own pose back as a measurement
    if (!result.converged && result.iterations == 0) {
        return FrameOutcome::POOR_FIT;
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

std::optional<Eigen::Matrix3d> LidarPipeline::covariance(const IcpResult& result, double sigma, uint32_t& healthFlags) {
    // same kernel scale ICP used (in²), H = JᵀJ / kappa near zero error, so (JᵀJ)⁻¹ = H⁻¹ / kappa
    const double kappa = Icp::kernelScale(sigma);

    // if H isn't finite, has a negative diagonal or constrains nothing, return nothing
    const Eigen::Vector3d diag = result.hessian.diagonal();
    if (!result.hessian.allFinite() || (diag.array() < 0.0).any() || !(diag.maxCoeff() > 0.0)) {
        return std::nullopt;
    }

    // scale H to unit diagonal (D = diag(1/√H_ii)) so x, y (in) and θ (rad) compare on the same footing. an axis H
    // doesn't see at all (a zero diagonal, e.g. along a wall parallel to x) keeps scale 1, so it comes out as a zero
    // eigenvalue below and is inflated, instead of the whole frame being dropped
    Eigen::Vector3d d;
    for (Eigen::Index i = 0; i < 3; ++i) {
        d(i) = diag(i) > 0.0 ? 1.0 / std::sqrt(diag(i)) : 1.0;
    }
    const Eigen::Matrix3d hs = d.asDiagonal() * result.hessian * d.asDiagonal();

    // eigenvalues of the scaled H smallest first, and their directions as columns
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(hs);
    if (eig.info() != Eigen::Success) {
        return std::nullopt;
    }
    const Eigen::Vector3d lambda = eig.eigenvalues();
    const Eigen::Matrix3d vecs = eig.eigenvectors();

    // if H has no constraint at all, return nothing. a direction that's weak or unobserved (λ near 0) is inflated
    // below rather than rejected, so the directions ICP did measure (distance to a wall, heading) still get published
    if (!(lambda(2) > 0.0)) {
        return std::nullopt;
    }

    // residual variance s² from the weighted RMS residual. the mean |e| squared would be about 2/π of the variance
    const double s2 = result.residualRms * result.residualRms;

    // Σ = s² · D · Hs⁻¹ · D / kappa, built one scaled direction at a time, weak directions inflated after
    Eigen::Matrix3d sigmaIcp = Eigen::Matrix3d::Zero();
    for (Eigen::Index i = 0; i < 3; ++i) {
        // this direction back in x, y, θ units
        const Eigen::Vector3d u = d.asDiagonal() * vecs.col(i);

        // if this direction is weak, flag it and add a large variance along it, otherwise s² over kappa times its eigenvalue
        if (lambda(i) < LIDAR_DEGENERATE_EIGEN_RATIO * lambda(2)) {
            healthFlags |= lidar_health::DEGENERATE;
            const Eigen::Vector3d dir = u.normalized();
            sigmaIcp += LIDAR_DEGENERATE_SIGMA_IN * LIDAR_DEGENERATE_SIGMA_IN * dir * dir.transpose();
        }
        else {
            sigmaIcp += (s2 / (kappa * lambda(i))) * u * u.transpose();
        }
    }

    // if ICP ran out of iterations before settling, it's less sure of the pose than H says, so widen Σ
    if (!result.converged) {
        sigmaIcp *= LIDAR_NOT_CONVERGED_COV_SCALE;
    }

    // floor the x, y and heading variances, since 1/N over many points makes Σ smaller than the real error
    sigmaIcp(0, 0) = std::max(sigmaIcp(0, 0), LIDAR_COV_FLOOR_XY_IN * LIDAR_COV_FLOOR_XY_IN);
    sigmaIcp(1, 1) = std::max(sigmaIcp(1, 1), LIDAR_COV_FLOOR_XY_IN * LIDAR_COV_FLOOR_XY_IN);
    sigmaIcp(2, 2) = std::max(sigmaIcp(2, 2), LIDAR_COV_FLOOR_RAD * LIDAR_COV_FLOOR_RAD);

    return sigmaIcp;
}

double LidarPipeline::staticShare(const IcpResult& result) {
    // if there are no matches, return 0
    if (result.correspondences <= 0) {
        return 0.0;
    }
    return static_cast<double>(result.staticCorrespondences) / result.correspondences;
}

double LidarPipeline::fitScore(const IcpResult& result) {
    // inlier ratio, minus a little per inch of mean residual
    return result.inlierRatio - LIDAR_AMBIGUITY_RESIDUAL_WEIGHT * result.meanResidual;
}

HeadingCheck LidarPipeline::checkHeading(const std::vector<Eigen::Vector2d>& points, const Pose& tInit, const Pose& pose, double sigma) const {
    // every hypothesis is aligned the same way, static layer only with this frame's tau and sigma, so the local map
    // (built at the current heading) can't favor the current heading. the fitted heading is re-scored from its pose
    const double own = fitScore(m_relocIcp.align(points, pose, m_threshold.tau(), sigma));

    // best fit score of the guess rotated 90, 180 and 270 deg. rotating the guess rather than the fit, and aligning
    // narrow rather than wide, keeps each rotation near the guessed position: a wide pull-in or a fit stuck in the
    // wrong place let real wrong headings pass, and let the 180 deg rotation reach the field's point-symmetric twin
    double bestOther = -1e9;
    for (int quarter = 1; quarter <= 3; ++quarter) {
        const Pose rotated{tInit.x, tInit.y, utils::wrapAngle(tInit.theta + quarter * M_PI / 2.0)};
        bestOther = std::max(bestOther, fitScore(m_relocIcp.align(points, rotated, m_threshold.tau(), sigma)));
    }

    // if another rotation leads the guess by more than the margin, the heading is wrong
    if (bestOther > own + LIDAR_AMBIGUITY_MARGIN) {
        return HeadingCheck::WRONG;
    }

    // if another rotation is within the margin of the guess, it's ambiguous
    if (bestOther > own - LIDAR_AMBIGUITY_MARGIN) {
        return HeadingCheck::AMBIGUOUS;
    }

    return HeadingCheck::UNIQUE;
}

std::optional<IcpResult> LidarPipeline::relocalize(const std::vector<Eigen::Vector2d>& points, const Pose& tInit, double sigma) const {
    // align from every -1, 0, +1 step in x, y and heading around the guess, 26 seeds. each seed is aligned wide to pull in,
    // then refined with this frame's tau and sigma, and the refined fit is the one kept and scored. all on the static layer only
    std::vector<IcpResult> fits;
    for (int i = -1; i <= 1; ++i) {
        for (int j = -1; j <= 1; ++j) {
            for (int k = -1; k <= 1; ++k) {
                // if it's the guess itself, skip it since it was just rejected
                if (i == 0 && j == 0 && k == 0) {
                    continue;
                }
                const Pose seed{tInit.x + i * LIDAR_RELOC_STEP_IN, tInit.y + j * LIDAR_RELOC_STEP_IN, utils::wrapAngle(tInit.theta + k * LIDAR_RELOC_STEP_RAD)};
                const IcpResult coarse = m_relocIcp.align(points, seed, LIDAR_RELOC_TAU_IN, LIDAR_RELOC_SIGMA_IN);
                fits.push_back(m_relocIcp.align(points, coarse.pose, m_threshold.tau(), sigma));
            }
        }
    }

    // best converged fit with enough static correspondences
    const IcpResult* best = nullptr;
    for (const IcpResult& fit : fits) {
        if (fit.converged && fit.staticCorrespondences >= LIDAR_GATE_MIN_STATIC && (!best || fitScore(fit) > fitScore(*best))) {
            best = &fit;
        }
    }
    // if no fit qualifies or the best scores below LIDAR_RELOC_MIN_SCORE, return nothing
    if (!best || fitScore(*best) < LIDAR_RELOC_MIN_SCORE) {
        return std::nullopt;
    }

    // if a fit that ended more than a seed step away scores within LIDAR_AMBIGUITY_MARGIN of the best, return nothing
    for (const IcpResult& fit : fits) {
        const bool farAway = std::hypot(fit.pose.x - best->pose.x, fit.pose.y - best->pose.y) > LIDAR_RELOC_STEP_IN || std::abs(utils::wrapAngle(fit.pose.theta - best->pose.theta)) > LIDAR_RELOC_STEP_RAD;
        if (&fit != best && fit.converged && farAway && fitScore(fit) > fitScore(*best) - LIDAR_AMBIGUITY_MARGIN) {
            return std::nullopt;
        }
    }

    // if a 90, 180 or 270 deg rotation of the found pose fits about as well or better, return nothing
    if (checkHeading(points, best->pose, best->pose, sigma) != HeadingCheck::UNIQUE) {
        return std::nullopt;
    }
    return *best;
}

FrameOutcome LidarPipeline::relocalized(const IcpResult& found, const Pose& odomAtRef) {
    startTrack(found.pose, odomAtRef);

    // relocalize() just ran the heading check on the found pose, so the next check is the periodic one
    m_checkPending = false;

    return record(FrameOutcome::RELOCALIZED);
}

bool LidarPipeline::countTowardRecovery(const IcpResult& result, const Pose& odomAtRef) {
    // only a settled, well-fitting result counts, otherwise the run starts over
    const bool goodFit = result.converged && fitScore(result) >= LIDAR_RELOC_MIN_SCORE;
    if (!goodFit) {
        m_recoveryPose.reset();
        m_recoveryFrames = 0;
        return false;
    }

    // does it agree with the last counted frame, moved forward by odom's motion since then
    bool agrees = false;
    if (m_recoveryPose) {
        const Pose predicted = se2::compose(*m_recoveryPose, se2::between(m_recoveryOdom, odomAtRef));
        const double offIn = std::hypot(result.pose.x - predicted.x, result.pose.y - predicted.y);
        const double offRad = std::abs(utils::wrapAngle(result.pose.theta - predicted.theta));
        agrees = offIn <= LIDAR_RECOVERY_AGREE_IN && offRad <= LIDAR_RECOVERY_AGREE_RAD;
    }

    // extend the run if it agrees, otherwise start a new one from this frame
    m_recoveryFrames = agrees ? m_recoveryFrames + 1 : 1;
    m_recoveryPose = result.pose;
    m_recoveryOdom = odomAtRef;
    m_frame.recoveryFrames = m_recoveryFrames;

    // once enough frames agree, track from this one
    if (m_recoveryFrames < LIDAR_RECOVERY_FRAMES) {
        return false;
    }
    startTrack(result.pose, odomAtRef);
    return true;
}

void LidarPipeline::startTrack(const Pose& pose, const Pose& odomAtRef) {
    // start tracking from the pose, the next frames use it moved forward by odom as their guess
    m_trackPose = pose;
    m_trackOdom = odomAtRef;
    m_trackFrames = 0;

    // reset the threshold and local map since they were built at the wrong pose, and restart the warm-up. the
    // heading hasn't been checked at this pose, so check it on the next passing frame
    m_threshold.reset();
    if (m_localMap) {
        m_localMap->reset();
    }
    m_warmupFrames = LIDAR_WARMUP_FRAMES;
    m_checkPending = true;
    m_framesSinceCheck = 0;

    // the guess is fixed now, so the counts toward a search or another recovery start over
    m_rejectsSinceSearch = 0;
    m_recoveryPose.reset();
    m_recoveryFrames = 0;
}

FrameOutcome LidarPipeline::publish(const IcpResult& result, const Eigen::Matrix3d& cov, uint32_t flags, int64_t tRef, int64_t publishUs) {
    // if publishing is off, count it without submitting
    if (!m_publishing) {
        return record(FrameOutcome::NOT_PUBLISHING);
    }

    // submit, stamped with t_ref
    m_ekf.submitLidarMeasurement(LidarMeasurement{tRef, result.pose, cov, flags});

    // publish time minus t_ref, released before record() takes the same lock
    {
        std::lock_guard<std::mutex> lock(m_statsMutex);
        m_stats.lastLatencyUs = publishUs - tRef;
        m_stats.maxLatencyUs = std::max(m_stats.maxLatencyUs, m_stats.lastLatencyUs);
    }

    return record(FrameOutcome::PUBLISHED);
}

void LidarPipeline::applyPendingReset() {
    // if a reset is pending, clear it, reset the threshold, end any track, restart the search count and the warm-up,
    // clear a wrong heading, and check the heading on the next frame
    if (m_resetPending->exchange(false)) {
        m_threshold.reset();
        m_headingWrong = false;
        m_wrongChecks = 0;
        m_trackPose.reset();
        m_rejectsSinceSearch = 0;
        m_recoveryPose.reset();
        m_recoveryFrames = 0;
        m_warmupFrames = LIDAR_WARMUP_FRAMES;
        m_checkPending = true;

        // if there's a local map, clear it since its points are in the old frame
        if (m_localMap) {
            m_localMap->reset();
        }
    }
}

FrameOutcome LidarPipeline::record(FrameOutcome outcome) {
    // finish this frame's diagnostics before taking the lock
    m_frame.outcome = outcome;
    m_frame.totalUs = microsSince(m_frameStart);

    std::lock_guard<std::mutex> lock(m_statsMutex);
    m_lastFrame = m_frame;

    // count this outcome
    ++m_stats.outcomes[static_cast<std::size_t>(outcome)];

    switch (outcome) {
        // a gate rejection adds to the streak
        case FrameOutcome::TOO_FEW_STATIC:
        case FrameOutcome::CORRECTION_TOO_LARGE:
        case FrameOutcome::SINGULAR:
        case FrameOutcome::AMBIGUOUS:
        case FrameOutcome::HEADING_WRONG:
        case FrameOutcome::POOR_FIT:
            ++m_stats.rejectStreak;
            break;

        // a frame that passed every gate, was recovered or was re-localized ends the streak, published or not
        case FrameOutcome::PUBLISHED:
        case FrameOutcome::NOT_PUBLISHING:
        case FrameOutcome::RECOVERED:
        case FrameOutcome::RELOCALIZED:
            m_stats.rejectStreak = 0;
            break;

        // no cloud or no guess leaves the streak as it is
        case FrameOutcome::NO_CLOUD:
        case FrameOutcome::NO_GUESS:
            break;
    }

    return outcome;
}
