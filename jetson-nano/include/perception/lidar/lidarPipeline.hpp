#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>

#include <Eigen/Dense>

#include "config/constants/lidarConstants.hpp"
#include "localization/ekf/ekfInterface.hpp"
#include "localization/odometry.hpp"
#include "mapping/dynamicLayer.hpp"
#include "perception/lidar/adaptiveThreshold.hpp"
#include "perception/lidar/deskew.hpp"
#include "perception/lidar/icp.hpp"
#include "perception/lidar/lidarTypes.hpp"
#include "perception/lidar/poseBuffer.hpp"
#include "perception/lidar/voxelDownsample.hpp"

/**
 * @brief Bits for LidarMeasurement::healthFlags, logged only (main_ekf_ doesn't reject on them).
 */
namespace lidar_health {
constexpr uint32_t SINGLE_SENSOR = 1u << 0; ///< one sensor was stale or missing in this frame
constexpr uint32_t DEGENERATE = 1u << 1; ///< a direction of H was weak, its covariance was inflated
constexpr uint32_t NOT_CONVERGED = 1u << 2; ///< ICP stopped at LIDAR_ICP_MAX_ITERS
constexpr uint32_t DROPPED_POINTS = 1u << 3; ///< deskew dropped points that had no odom pose
constexpr uint32_t RELOCALIZED = 1u << 4; ///< this frame's guess came from a re-localization track, not main_ekf_
}

/**
 * @brief Why a registration frame didn't publish.
 */
enum class FrameOutcome : uint8_t {
    PUBLISHED, ///< passed every gate and was submitted
    NOT_PUBLISHING, ///< passed every gate, but publishing is turned off
    NO_CLOUD, ///< no new deskewed cloud, or it was empty
    NO_GUESS, ///< no main_ekf_ pose at t_ref, even reconstructed
    TOO_FEW_STATIC, ///< fewer than LIDAR_GATE_MIN_STATIC correspondences on the static layer
    CORRECTION_TOO_LARGE, ///< ICP moved the guess more than LIDAR_GATE_MAX_CORRECTION_IN or _RAD
    SINGULAR, ///< H constrained nothing or wasn't finite, so there's no covariance
    AMBIGUOUS, ///< another 90 deg rotation fits about as well, or clearly better but not yet LIDAR_HEADING_WRONG_CHECKS times in a row, so the heading can't be trusted
    HEADING_WRONG, ///< another 90 deg rotation clearly fit better LIDAR_HEADING_WRONG_CHECKS checks in a row since the last pose reset, nothing is published until the next one
    POOR_FIT, ///< under LIDAR_GATE_MIN_INLIER_RATIO of the points matched, or ICP never took a step from the guess
    RECOVERED, ///< LIDAR_RECOVERY_FRAMES CORRECTION_TOO_LARGE frames in a row agreed on a pose, the next frames track from it
    RELOCALIZED ///< the guess was rejected repeatedly and a seed search found the pose, the next frames track from it. keep last, FRAME_OUTCOME_COUNT's static_assert uses it
};

constexpr std::size_t FRAME_OUTCOME_COUNT = 12; ///< number of FrameOutcome values
static_assert(FRAME_OUTCOME_COUNT == static_cast<std::size_t>(FrameOutcome::RELOCALIZED) + 1, "FRAME_OUTCOME_COUNT must match FrameOutcome");

/**
 * @brief A FrameOutcome's name, for logs and tools.
 *
 * @param outcome The outcome.
 * @return const char* Its enumerator name, "?" for a value outside FrameOutcome.
 */
inline const char* frameOutcomeName(FrameOutcome outcome) {
    switch (outcome) {
        case FrameOutcome::PUBLISHED: return "PUBLISHED";
        case FrameOutcome::NOT_PUBLISHING: return "NOT_PUBLISHING";
        case FrameOutcome::NO_CLOUD: return "NO_CLOUD";
        case FrameOutcome::NO_GUESS: return "NO_GUESS";
        case FrameOutcome::TOO_FEW_STATIC: return "TOO_FEW_STATIC";
        case FrameOutcome::CORRECTION_TOO_LARGE: return "CORRECTION_TOO_LARGE";
        case FrameOutcome::SINGULAR: return "SINGULAR";
        case FrameOutcome::AMBIGUOUS: return "AMBIGUOUS";
        case FrameOutcome::HEADING_WRONG: return "HEADING_WRONG";
        case FrameOutcome::POOR_FIT: return "POOR_FIT";
        case FrameOutcome::RECOVERED: return "RECOVERED";
        case FrameOutcome::RELOCALIZED: return "RELOCALIZED";
    }
    return "?";
}

/**
 * @brief What the heading check found.
 */
enum class HeadingCheck : uint8_t {
    UNIQUE,    ///< the guessed heading fits clearly best
    AMBIGUOUS, ///< another 90 deg rotation fits within LIDAR_AMBIGUITY_MARGIN of the guess
    WRONG      ///< another 90 deg rotation fits better than the guess by more than LIDAR_AMBIGUITY_MARGIN
};

/**
 * @brief Counters since construction, for logging and tuning.
 */
struct PipelineStats {
    std::array<uint32_t, FRAME_OUTCOME_COUNT> outcomes{}; ///< frames per FrameOutcome, indexed by its value
    int rejectStreak = 0; ///< consecutive gate rejections, 0 after a publish
    int64_t lastLatencyUs = 0; ///< publish time minus t_ref of the last published measurement (us)
    int64_t maxLatencyUs = 0; ///< largest publish minus t_ref so far (us)
    int64_t lastSearchUs = 0; ///< how long the last seed search took (us)
    int64_t maxSearchUs = 0; ///< longest seed search so far (us)
    int64_t wideRetries = 0; ///< frames whose static share was below LIDAR_WIDE_RETRY_STATIC_SHARE and were aligned again wide, kept or not
};

/**
 * @brief What the last registration frame saw and did, for logging and tuning. Fields past the step a frame
 * stopped at keep their defaults (e.g. a NO_CLOUD frame has only outcome and totalUs).
 */
struct FrameDiagnostics {
    FrameOutcome outcome = FrameOutcome::NO_CLOUD; ///< how the frame ended
    int64_t tRefUs = 0; ///< reference time of the cloud (us), 0 if there was none

    // cloud
    std::size_t cloudPoints = 0; ///< deskewed points, both sensors merged
    uint64_t droppedPoints = 0; ///< points deskew dropped for having no odom pose
    bool singleSensor = false; ///< one sensor was stale or missing
    std::size_t mergePoints = 0; ///< P_merge, the downsampled cloud the local map takes
    std::size_t icpPoints = 0; ///< P_hat, the downsampled cloud ICP registers

    // guess
    bool tracking = false; ///< the guess came from a re-localization track, not main_ekf_
    std::optional<Pose> guess; ///< T_init, the initial guess, nothing if there was none (NO_GUESS)
    int warmupFramesLeft = 0; ///< passing frames left in the warm-up when the frame started

    // ICP
    double sigmaIn = 0.0; ///< adaptive threshold σ_t the frame used (in)
    double tauIn = 0.0; ///< adaptive threshold τ_t, the max correspondence distance (in)
    bool warmingUp = false; ///< the result came from the static-only ICP, during the warm-up or after a kept wide retry
    bool wideRetry = false; ///< the static share was low, so it was aligned again wide on the static layer
    bool wideRetryKept = false; ///< the wide retry's static fit replaced the frame's fit
    std::optional<IcpResult> result; ///< the ICP result the gates saw (or the re-localized one), nothing before ICP
    double staticShare = 0.0; ///< staticShare() of result
    double fitScore = 0.0; ///< fitScore() of result
    int64_t icpUs = 0; ///< time spent in ICP, the wide retry included (us)

    // re-localization
    bool relocSearched = false; ///< a seed search ran this frame, found or not
    int64_t searchUs = 0; ///< time the seed search took (us)

    // recovery
    int recoveryFrames = 0; ///< agreeing CORRECTION_TOO_LARGE frames in a row, this one included, 0 if this frame wasn't one

    // heading check
    bool headingChecked = false; ///< the 90 deg heading check ran this frame
    HeadingCheck heading = HeadingCheck::UNIQUE; ///< its result, if it ran
    int64_t headingCheckUs = 0; ///< time it took (us)

    int64_t totalUs = 0; ///< step() start to its outcome, a published frame's track update isn't counted (us)
};

/**
 * @brief The LiDAR registration loop: deskew, downsample, initial guess, ICP, gate, publish.
 *
 * addScan() is called from the driver threads. step() runs one registration frame on the registration
 * thread. setPublishing() and stats() may be called from any thread. Pose resets from main_ekf_ arrive
 * on the EKF thread and are applied at the start of the next step().
 *
 * After startup, after a pose reset, and every LIDAR_AMBIGUITY_EVERY_FRAMES frames, a frame that passes the
 * gates is also aligned from the guess rotated 90, 180 and 270 deg, each scored the same static-only way as the fitted
 * heading (see checkHeading()). It is only published if the fitted heading fits clearly best, which catches a heading
 * that is 90 or 180 deg wrong. A rotation must fit clearly better LIDAR_HEADING_WRONG_CHECKS checks in a row before
 * the heading is latched wrong.
 *
 * Each guess-off rejection widens the adaptive threshold. Once LIDAR_RECOVERY_FRAMES CORRECTION_TOO_LARGE frames in a
 * row agree on a pose (moved by odom, within LIDAR_RECOVERY_AGREE_IN and _RAD) with a good fit, a track starts from it,
 * the same way as after a seed search, and the heading check runs on the next passing frame.
 *
 * After a seed search finds the pose, the next frames take their guess from the last tracked pose moved by odom.
 * Each one is submitted with its own t_ref and the RELOCALIZED bit. This goes on until main_ekf_'s pose agrees,
 * LIDAR_RELOC_TRACK_FRAMES frames have passed or a pose reset arrives. A rejected frame doesn't end it, the next
 * frame guesses from the last passing pose again.
 *
 * For LIDAR_WARMUP_FRAMES passing frames after startup, a pose reset or a re-localization, ICP first aligns wide
 * (LIDAR_RELOC_TAU_IN, LIDAR_RELOC_SIGMA_IN) and then refines, both on the static layer only, and the local map
 * isn't updated. A guess a few inches off then pulls in, and the local map only starts from a settled pose.
 *
 * Outside the warm-up, a frame whose share of static matches is below LIDAR_WIDE_RETRY_STATIC_SHARE is aligned again
 * the same wide, static-only way, and its own pose is refined on the static layer only. The better of the two static
 * fits is kept if it ends more than LIDAR_WIDE_RETRY_MOVE_IN or _RAD from the frame's fit, the local map is cleared
 * (it was built at the rejected pose) and the warm-up restarts. This catches a fit the local map is holding at a wrong
 * pose, such as after a shove.
 *
 * Local map voxels not seen for LIDAR_DYN_TTL_US are dropped at the start of every frame, before ICP, whatever the
 * frame's outcome. Voxels past LIDAR_DYN_RANGE_MAX_IN are dropped after a passing frame, since that needs a trusted pose.
 */
class LidarPipeline {
public:
    /**
     * @brief Wires the pipeline to the EKFs and the map layers, and subscribes to pose resets.
     *
     * @param ekf EKF interface, for the initial guess, publishing and pose resets. Must outlive this pipeline.
     * @param odom odom_ekf_ pose buffer, for deskew and the reconstructed guess. Must outlive this pipeline.
     * @param staticMap Static field map layer (StaticLayer). Must outlive this pipeline.
     * @param localMap Dynamic local map layer (DynamicLayer), updated and reset by the pipeline, or nullptr for none.
     *                 Must outlive this pipeline.
     */
    LidarPipeline(EkfInterface& ekf, const PoseBuffer& odom, const MapLayer* staticMap, DynamicLayer* localMap);

    /**
     * @brief Stores a sensor's newest sweep for the next frame (driver threads).
     *
     * @param scan Robot-frame scan from one sensor.
     */
    void addScan(const RobotScan& scan);

    /**
     * @brief Runs one registration frame.
     *
     * @param nowUs Current Nano steady_clock time (us) when the frame starts, for the latency measurement. The time
     *              step() takes up to the submit is added to it.
     * @return FrameOutcome What happened to this frame.
     */
    FrameOutcome step(int64_t nowUs);

    /**
     * @brief Turns publishing to main_ekf_ on or off at runtime. Frames still run and are counted.
     *
     * @param enabled False keeps every measurement from being submitted.
     */
    void setPublishing(bool enabled);

    /**
     * @brief Whether measurements are being submitted.
     *
     * @return bool True while publishing.
     */
    bool publishing() const;

    /**
     * @brief Counters since construction (thread-safe).
     *
     * @return PipelineStats A copy.
     */
    PipelineStats stats() const;

    /**
     * @brief What the last step() saw and did (thread-safe).
     *
     * @return FrameDiagnostics A copy.
     */
    FrameDiagnostics lastFrame() const;

    /**
     * @brief Measurement covariance Σ_icp ≈ s²·H⁻¹, inflated along weak directions of H (an unobserved direction,
     * such as along a single wall, included), scaled by LIDAR_NOT_CONVERGED_COV_SCALE if ICP didn't converge, with its
     * x, y and heading variances floored at LIDAR_COV_FLOOR_XY_IN² and LIDAR_COV_FLOOR_RAD². Public so offline tools
     * (lidar_bench) use the same covariance.
     *
     * @param result ICP result, H and the residual come from it.
     * @param sigma The σ ICP used (in), from #147, so H's 1/κ scale (κ = Icp::kernelScale(σ)) can be taken out.
     * @param healthFlags DEGENERATE is set here if a direction was inflated.
     * @param floored False skips the floors, for checking the raw covariance against the real error. The pipeline
     *                always floors.
     * @return std::optional<Eigen::Matrix3d> Nothing if H constrains no direction or isn't finite.
     */
    static std::optional<Eigen::Matrix3d> covariance(const IcpResult& result, double sigma, uint32_t& healthFlags,
                                                     bool floored = true);

    /**
     * @brief How well an ICP result fits the map, for comparing fits of the same scan.
     *
     * @param result ICP result.
     * @return double Inlier ratio minus LIDAR_AMBIGUITY_RESIDUAL_WEIGHT per inch of mean residual, higher is better. Public so
     *         offline tools (lidar_bench) score fits the same way.
     */
    static double fitScore(const IcpResult& result);

private:
    /**
     * @brief main_ekf_'s pose at t_ref
     *
     * @param tRefUs Reference time of the cloud (us).
     * @return std::optional<Pose> Nothing if neither way gives a pose.
     */
    std::optional<Pose> initialGuess(int64_t tRefUs) const;

    /**
     * @brief Checks an ICP result against the static-support, fit and max-correction gates.
     *
     * @param result ICP result.
     * @param tInit Initial guess ICP started from.
     * @return FrameOutcome PUBLISHED if it passes, otherwise the gate that rejected it.
     */
    static FrameOutcome gate(const IcpResult& result, const Pose& tInit);

    /**
     * @brief Share of an ICP result's matches that are on the static layer.
     *
     * @param result ICP result.
     * @return double Static correspondences over all correspondences, 0 if there are none.
     */
    static double staticShare(const IcpResult& result);

    /**
     * @brief Compares the fitted heading with the guess rotated 90, 180 and 270 deg.
     *
     * Every hypothesis is aligned on the static layer only with this frame's tau and sigma. The fitted heading is
     * re-scored from the fitted pose, and the rotations are seeded at the guess and aligned without a wide pull-in.
     * Four ICP runs.
     *
     * @param points Downsampled scan points, robot frame (in).
     * @param tInit The guess the frame's ICP started from, the rotations are seeded from it.
     * @param pose The fitted pose to check, the frame's ICP result.
     * @param sigma The σ the frame's ICP run used (in).
     * @return HeadingCheck UNIQUE if the fitted heading leads every other rotation by LIDAR_AMBIGUITY_MARGIN, WRONG if
     * another rotation leads it by more than that, AMBIGUOUS otherwise.
     */
    HeadingCheck checkHeading(const std::vector<Eigen::Vector2d>& points, const Pose& tInit, const Pose& pose, double sigma) const;

    /**
     * @brief Aligns from seeds around tInit and returns the best fit, if it's good and unique.
     *
     * Each seed is aligned with LIDAR_RELOC_TAU_IN and LIDAR_RELOC_SIGMA_IN to pull in, then refined with this frame's
     * tau and sigma. The refined fits are the ones scored. The best one must also pass the 90 deg heading check.
     * Seeds are aligned on the static layer only.
     *
     * @param points Downsampled scan points, robot frame (in).
     * @param tInit The rejected guess.
     * @param sigma Adaptive threshold σ_t (in).
     * @return std::optional<IcpResult> Nothing if no seed fits well enough, two far-apart seeds fit about as well, or the heading isn't unique.
     */
    std::optional<IcpResult> relocalize(const std::vector<Eigen::Vector2d>& points, const Pose& tInit, double sigma) const;

    /**
     * @brief Starts a track from the found pose, resets the threshold and local map and restarts the warm-up.
     *
     * The heading check isn't made pending, since relocalize() already ran it on the found pose.
     *
     * @param found Best seed alignment from relocalize().
     * @param odomAtRef odom_ekf_ pose at the cloud's t_ref, read before the search.
     * @return FrameOutcome RELOCALIZED.
     */
    FrameOutcome relocalized(const IcpResult& found, const Pose& odomAtRef);

    /**
     * @brief Counts a CORRECTION_TOO_LARGE frame toward recovery, and starts a track from it once
     * LIDAR_RECOVERY_FRAMES in a row agree.
     *
     * A frame counts if ICP converged with a fit score of at least LIDAR_RELOC_MIN_SCORE, and its pose agrees with the
     * last counted frame's moved by odom, within LIDAR_RECOVERY_AGREE_IN and _RAD. A frame that doesn't agree starts
     * the count again from itself.
     *
     * @param result The rejected frame's ICP result.
     * @param odomAtRef odom_ekf_ pose at the cloud's t_ref.
     * @return bool True if a track was started (the frame's outcome is then RECOVERED).
     */
    bool countTowardRecovery(const IcpResult& result, const Pose& odomAtRef);

    /**
     * @brief Starts a track from a pose, resets the threshold, local map and warm-up, makes the heading check pending
     * and clears the seed search and recovery counts.
     *
     * @param pose The last agreeing frame's ICP pose.
     * @param odomAtRef odom_ekf_ pose at that frame's t_ref.
     */
    void startTrack(const Pose& pose, const Pose& odomAtRef);

    /**
     * @brief Publish switch, submit and latency for a frame that's going out.
     *
     * @param result ICP result to submit.
     * @param cov Measurement covariance from covariance().
     * @param flags Health bits so far.
     * @param tRef Reference time of the cloud (us).
     * @param publishUs Time of the submit (us), step()'s nowUs plus the time it has taken so far.
     * @return FrameOutcome NOT_PUBLISHING or PUBLISHED.
     */
    FrameOutcome publish(const IcpResult& result, const Eigen::Matrix3d& cov, uint32_t flags, int64_t tRef, int64_t publishUs);

    /**
     * @brief Applies a pending pose reset: resets the threshold and the local map. Registration thread only.
     */
    void applyPendingReset();

    /**
     * @brief Counts a frame's outcome and updates the reject streak.
     *
     * @param outcome What happened to the frame.
     * @return FrameOutcome The same outcome, so step() can return it directly.
     */
    FrameOutcome record(FrameOutcome outcome);

    EkfInterface& m_ekf; ///< initial guess, publishing, pose resets
    const PoseBuffer& m_odom; ///< odom_ekf_ poses for deskew and the reconstructed guess
    DynamicLayer* m_localMap; ///< local map, nullptr for none. updated and range-pruned after each passing frame outside the warm-up, expired by TTL every frame, cleared on a pose reset, a re-localization or a kept wide retry
    ScanMerger m_merger; ///< latest sweep per sensor, deskewed to t_ref
    VoxelDownsampler m_downsampler; ///< P_merge and P_hat from the deskewed cloud
    AdaptiveThreshold m_threshold; ///< τ_t and σ_t
    Icp m_icp; ///< registration against the static and local layers
    Icp m_relocIcp; ///< static layer only, for the seed search and the warm-up, so a local map built at a drifted pose can't pull them
    std::atomic<bool> m_publishing{LIDAR_PUBLISH_ENABLED}; ///< runtime publish switch
    std::shared_ptr<std::atomic<bool>> m_resetPending = std::make_shared<std::atomic<bool>>(false); ///< set by the pose reset callback, cleared by step(), the callback holds its own copy so it stays valid after this pipeline is destroyed
    bool m_checkPending = true; ///< true if the next frame that passes the gates must run the heading check, registration thread only
    int m_framesSinceCheck = 0; ///< frames since the heading check last passed, registration thread only
    int m_rejectsSinceSearch = 0; ///< guess-off rejections since the last seed search or passing frame, registration thread only
    bool m_headingWrong = false; ///< true once the heading check found WRONG LIDAR_HEADING_WRONG_CHECKS times in a row, cleared by the next pose reset, registration thread only
    int m_wrongChecks = 0; ///< heading checks in a row that found WRONG, registration thread only
    std::optional<Pose> m_trackPose; ///< last re-localized or tracked ICP pose, nothing when not tracking, registration thread only
    Pose m_trackOdom{0.0, 0.0, 0.0}; ///< odom_ekf_ pose at m_trackPose's t_ref, registration thread only
    int m_trackFrames = 0; ///< tracked frames since the last seed search, passing or not, registration thread only
    std::optional<Pose> m_recoveryPose; ///< last frame counted toward recovery, nothing if the count is 0, registration thread only
    Pose m_recoveryOdom{0.0, 0.0, 0.0}; ///< odom_ekf_ pose at m_recoveryPose's t_ref, registration thread only
    int m_recoveryFrames = 0; ///< agreeing CORRECTION_TOO_LARGE frames in a row, registration thread only
    int m_warmupFrames = LIDAR_WARMUP_FRAMES; ///< passing frames left that align wide then static-only and skip the local map, registration thread only
    mutable std::mutex m_statsMutex; ///< guards m_stats
    PipelineStats m_stats; ///< counters since construction
    FrameDiagnostics m_frame; ///< the frame being run, registration thread only
    std::chrono::steady_clock::time_point m_frameStart; ///< when the frame being run started, registration thread only
    FrameDiagnostics m_lastFrame; ///< the last finished frame, guarded by m_statsMutex
};
