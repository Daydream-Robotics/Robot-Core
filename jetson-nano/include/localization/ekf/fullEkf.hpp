#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "config/constants/ekfConstants.hpp"
#include "localization/ekf/se2.hpp"
#include "localization/pose.hpp"

/**
 * @brief Where an absolute pose measurement came from. Each source has its own SourceConfig and SourceStats.
 */
enum class MeasurementSource : uint8_t {
    ICP ///< KISS-ICP scan-to-map match
};

constexpr std::size_t MEASUREMENT_SOURCE_COUNT = 1; ///< number of MeasurementSource values

// the last source must fit in the per-source arrays, update this when a source is added
static_assert(static_cast<std::size_t>(MeasurementSource::ICP) < MEASUREMENT_SOURCE_COUNT,
              "MEASUREMENT_SOURCE_COUNT is smaller than the number of MeasurementSource values");

/**
 * @brief Absolute pose measurement for the full EKF.
 */
struct PoseMeasurement {
    int64_t tUs = 0; ///< time the measurement describes (NOT arrival time), Nano steady_clock (us)
    Pose pose{0.0, 0.0, 0.0}; ///< field frame
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero(); ///< covariance of pose (x, y, θ order, in² and rad²)
    MeasurementSource source{}; ///< source
    uint32_t healthFlags = 0; ///< source health bits, carried for diagnostics, not used by FullEkf (the gate decides whether it's used)
};

/**
 * @brief Per-source settings (thread-safe to change at runtime with setSourceConfig()).
 */
struct SourceConfig {
    bool enabled = true; ///< false rejects every measurement from this source
    double gate = FULL_EKF_GATE; ///< reject an update with d² above this, starts at χ² 3-DOF 99%
    ///< floor on the measurement covariance, applied before the gate
    Eigen::Matrix3d minCov = Eigen::Vector3d(FULL_EKF_ICP_MIN_XY_SIGMA * FULL_EKF_ICP_MIN_XY_SIGMA,
                                             FULL_EKF_ICP_MIN_XY_SIGMA * FULL_EKF_ICP_MIN_XY_SIGMA,
                                             FULL_EKF_ICP_MIN_THETA_SIGMA * FULL_EKF_ICP_MIN_THETA_SIGMA).asDiagonal();
};

/**
 * @brief Per-source counters, for logging and tuning.
 */
struct SourceStats {
    uint32_t accepted = 0; ///< passed the gate and were applied
    uint32_t rejected = 0; ///< disabled, invalid (non-finite, a negative variance, or not positive definite after the floor), or above the gate
    int rejectStreak = 0; ///< consecutive gate rejections
    uint32_t tooOld = 0; ///< older than the history, dropped before update()
    uint32_t queueDropped = 0; ///< dropped from the queue because more than FULL_EKF_PENDING_MAX were waiting
    double lastNis = 0.0; ///< d² of the most recent gated measurement
};

/**
 * @brief Result of one measurement update, for logging and consistency checks.
 */
struct UpdateResult {
    int64_t tUs = 0; ///< time of the measurement, Nano steady_clock (us)
    MeasurementSource source{}; ///< which source it came from
    bool accepted = false; ///< passed the gate and was applied
    double nis = 0.0; ///< d² = νᵀ S⁻¹ ν
};

/**
 * @brief One measurement taken off the queue and what the filter did with it, for logging and replay.
 *
 * Replay submits the measurement right before the predict() with the same cycleUs, so main_ekf_ sees
 * the same measurements in the same cycles as on the robot.
 */
struct UpdateRecord {
    int64_t cycleUs = 0; ///< t1Us of the increment whose predict() applied it, Nano steady_clock (us)
    PoseMeasurement measurement; ///< as submitted, before the covariance floor
    UpdateResult result; ///< gate decision and NIS
    bool tooOld = false; ///< older than the history, dropped without an update
};

/**
 * @brief Noise settings for FullEkf. Starting values go in ekfConstants.hpp ([FULL EKF] section).
 */
struct FullEkfNoise {
    ///< extra inflation per predict for what odometry can't see, such as collisions
    Eigen::Matrix3d qExtra = Eigen::Vector3d(FULL_EKF_Q_EXTRA_XY_SIGMA * FULL_EKF_Q_EXTRA_XY_SIGMA,
                                             FULL_EKF_Q_EXTRA_XY_SIGMA * FULL_EKF_Q_EXTRA_XY_SIGMA,
                                             FULL_EKF_Q_EXTRA_THETA_SIGMA * FULL_EKF_Q_EXTRA_THETA_SIGMA).asDiagonal();
    int recoveryRejects = FULL_EKF_RECOVERY_REJECTS; ///< consecutive rejections before P is raised to recoveryP
    ///< P is raised to at least this after recoveryRejects consecutive rejections
    Eigen::Matrix3d recoveryP = Eigen::Vector3d(FULL_EKF_RECOVERY_XY_SIGMA * FULL_EKF_RECOVERY_XY_SIGMA,
                                                FULL_EKF_RECOVERY_XY_SIGMA * FULL_EKF_RECOVERY_XY_SIGMA,
                                                FULL_EKF_RECOVERY_THETA_SIGMA * FULL_EKF_RECOVERY_THETA_SIGMA).asDiagonal();
};


/**
 * @brief Full EKF: odometry prediction plus gated absolute pose updates, in the field frame.
 *
 * State is (x, y, theta) in the field frame. predict() runs in the EKF's thread, submit() and
 * latest() may be called from any thread.
 *
 * Lock order: m_stateMutex, then m_pendingMutex. m_callbackMutex isn't held with either.
 */
class FullEkf {
public:
    using PoseCallback = std::function<void(const StampedPose&)>;
    using UpdateCallback = std::function<void(const UpdateRecord&)>;

    /**
     * @brief Constructs the filter at the field origin. Call setPose() with the start pose before use.
     *
     * @param noise Process inflation and recovery settings (the gate is per source, see setSourceConfig()).
     */
    explicit FullEkf(const FullEkfNoise& noise);

    /**
     * @brief Sets the field pose and covariance, clears history and queued measurements, and notifies subscribers (thread-safe).
     *
     * Call with the known start position for the match or auton, with a small covariance
     * (FULL_EKF_INIT_XY_SIGMA, FULL_EKF_INIT_THETA_SIGMA). odom_ekf_ is not reset, only its
     * increments are used. Ignored if the pose or covariance has a NaN or infinity, or the
     * covariance is not positive definite (checked after it is made symmetric, the matrix that gets stored).
     *
     * @param p Field pose, its time on the Nano's steady_clock (us), and covariance (x, y, θ order, in² and rad²).
     */
    void setPose(const StampedPose& p);

    /**
     * @brief Subscribes to pose resets (LiDAR A10). Called once per accepted setPose(), after the state is set.
     *
     * Register before the EKF thread starts. Callbacks must not call setPose().
     *
     * @param cb Called with the new pose.
     */
    void onPoseReset(PoseCallback cb);

    /**
     * @brief Subscribes to every measurement taken off the queue, accepted, rejected or too old (Phase E logging).
     *
     * Called on the predict() thread after the state lock is released. Register before the EKF thread
     * starts. Callbacks must not call predict() or setPose().
     *
     * @param cb Called once per measurement with its cycle, the measurement and the gate result.
     */
    void onUpdate(UpdateCallback cb);

    /**
     * @brief Predicts forward by one odometry increment, then applies the queued measurements stamped at or before
     * the new state's time.
     *
     * Each one is applied at its own stamp, with the cycles since replayed. Ones newer than the state stay queued for
     * a later predict(). Increments that start before the last setPose(), or have a NaN or infinity, are dropped, and
     * the queue is still drained.
     *
     * @param inc One cycle's motion in the previous pose's frame, from OdomEkf::onIncrement().
     */
    void predict(const PoseIncrement& inc);

    /**
     * @brief Queues an absolute measurement (thread-safe). Applied by the first predict() that reaches its stamp.
     *
     * At most FULL_EKF_PENDING_MAX wait. If more are queued the longest waiting is dropped and counted in
     * SourceStats::queueDropped.
     *
     * @param m Field-frame pose measurement.
     */
    void submit(const PoseMeasurement& m);

    /**
     * @brief Latest field pose with covariance (thread-safe).
     *
     * @return StampedPose Pose, its time, and P.
     */
    StampedPose latest() const;

    /**
     * @brief Result of the most recent update, accepted or not (thread-safe).
     *
     * @return UpdateResult Default-constructed if no measurement has been applied yet.
     */
    UpdateResult lastUpdate() const;

    /**
     * @brief Pose at a past time, interpolated from history (thread-safe).
     *
     * @param tUs Time on the Nano's steady_clock (us).
     * @return std::optional<StampedPose> Nothing if tUs is outside the history.
     */
    std::optional<StampedPose> poseAt(int64_t tUs) const;

    /**
     * @brief Replaces one source's settings (thread-safe).
     *
     * Ignored if the gate isn't a positive finite number, or minCov has a NaN, an infinity or a negative variance.
     *
     * @param source Source to change.
     * @param config New enable flag, gate, and covariance floor.
     */
    void setSourceConfig(MeasurementSource source, const SourceConfig& config);

    /**
     * @brief Turns one source on or off at runtime (thread-safe).
     *
     * @param source Source to change.
     * @param enabled False rejects every measurement from it.
     */
    void setSourceEnabled(MeasurementSource source, bool enabled);

    /**
     * @brief One source's counters (thread-safe).
     *
     * @param source Source to read.
     * @return SourceStats Accepted and rejected counts and the last NIS.
     */
    SourceStats sourceStats(MeasurementSource source) const;

private:
    /**
     * @brief An accepted measurement, kept with the history entry it was applied at so a replay can apply it again.
     */
    struct AppliedMeasurement {
        PoseMeasurement m; ///< the measurement as submitted, its tUs places it within the entry's cycle
        bool raisedP = false; ///< true if P was raised to recoveryP just before it was applied
        bool accepted = true; ///< false for a rejected one, kept only because it raised P
    };

    /**
     * @brief One cycle of filter history.
     */
    struct HistoryEntry {
        int64_t tUs = 0; ///< time of this state, Nano steady_clock (us)
        Pose x{0.0, 0.0, 0.0}; ///< field pose after this cycle, and after the measurements in applied
        Eigen::Matrix3d P = Eigen::Matrix3d::Identity(); ///< covariance of x
        PoseIncrement inc; ///< the increment that led to this entry
        std::vector<AppliedMeasurement> applied; ///< accepted measurements applied during this entry's cycle, in time order
    };

    /**
     * @brief Moves m_x and m_P forward by one increment. Caller holds m_stateMutex.
     *
     * @param inc One cycle's motion in the previous pose's frame.
     */
    void propagate(const PoseIncrement& inc);

    /**
     * @brief Stores the current state and the increment that led to it. Caller holds m_stateMutex.
     *
     * @param inc The increment just applied.
     */
    void pushHistory(const PoseIncrement& inc);

    /**
     * @brief Finds the first history entry at or after a time. Caller holds m_stateMutex.
     *
     * @param tUs Time to look up.
     * @return std::optional<int> Logical index, 0 is the oldest. Nothing if the history is empty or tUs is older than it.
     */
    std::optional<int> findEntry(int64_t tUs) const;

    /**
     * @brief Applies a measurement from the past at its own time and replays the increments since. Caller holds
     * m_stateMutex.
     *
     * Starts from the entry before the measurement's cycle, moves along that cycle's increment to the measurement's
     * stamp, applies it there, then finishes the cycle. The replay applies each entry's accepted measurements again at
     * their own times, so corrections already made aren't lost.
     *
     * @param m Measurement with tUs at or before m_tUs.
     * @return UpdateResult Whether it was accepted, and its NIS.
     */
    UpdateResult applyLate(const PoseMeasurement& m);

    /**
     * @brief Corrects the state with one absolute measurement, if it passes the gate. Caller holds m_stateMutex.
     *
     * The covariance is made symmetric and its diagonal floored at the source's minCov, then rejected if it isn't
     * positive definite. A negative variance is rejected, 0 is floored.
     *
     * @param m Measurement to apply.
     * @param raisedP Set to true if P was raised before the gate (raiseP()), false otherwise.
     * @return UpdateResult Whether it was accepted, and its NIS.
     */
    UpdateResult update(const PoseMeasurement& m, bool& raisedP);

    /**
     * @brief How far through an increment a time is.
     *
     * @param inc The increment.
     * @param tUs Time (us).
     * @return double 0 at inc.t0Us to 1 at inc.t1Us, clamped. 1 for a zero-length increment.
     */
    static double fractionOf(const PoseIncrement& inc, int64_t tUs);

    /**
     * @brief Moves m_x and m_P along part of an increment, with that share of its noise. Caller holds m_stateMutex.
     *
     * The motion is scaled linearly between the fractions. From 0 to 1 is the same as propagate(inc).
     *
     * @param inc The cycle's increment.
     * @param from Fraction of the cycle already done, 0 to 1.
     * @param to Fraction of the cycle to move to, from to 1.
     */
    void propagateSpan(const PoseIncrement& inc, double from, double to);

    /**
     * @brief Runs one history entry's cycle again from the current state, applying its measurements at their own
     * times, and saves the result into the entry. Caller holds m_stateMutex.
     *
     * @param f The entry. m_x and m_P must be the state of the entry before it.
     * @param fresh A new measurement in this cycle to gate and apply, or nullptr.
     * @param freshResult Set to fresh's result, unused if fresh is nullptr.
     */
    void replayEntry(HistoryEntry& f, const PoseMeasurement* fresh, UpdateResult* freshResult);

    /**
     * @brief Adds an accepted measurement to an entry, keeping the entry's list in time order.
     *
     * @param e The entry.
     * @param applied The measurement and whether P was raised before it.
     */
    static void insertApplied(HistoryEntry& e, const AppliedMeasurement& applied);

    /**
     * @brief Raises P to at least recoveryP, or sets it to recoveryP if it is no longer positive definite. Caller
     * holds m_stateMutex.
     */
    void raiseP();

    /**
     * @brief Applies a kept measurement again during a replay, with no gate and no counters: raises P if it did the
     * first time, then corrects with it if it was accepted. Caller holds m_stateMutex.
     *
     * @param applied The measurement and whether P was raised before it.
     */
    void reapply(const AppliedMeasurement& applied);

    /**
     * @brief Kalman correction with a measurement that's already been checked. Caller holds m_stateMutex.
     *
     * @param nu Innovation, measured minus predicted, heading wrapped.
     * @param R Floored measurement covariance.
     * @param sLdlt Factored innovation covariance P + R.
     */
    void correct(const Eigen::Vector3d& nu, const Eigen::Matrix3d& R, const Eigen::LDLT<Eigen::Matrix3d>& sLdlt);

    /**
     * @brief Innovation of a measurement against the current state, heading wrapped. Caller holds m_stateMutex.
     *
     * @param m Measurement.
     * @return Eigen::Vector3d Measured minus predicted.
     */
    Eigen::Vector3d innovation(const PoseMeasurement& m) const;

    /**
     * @brief Measurement covariance made symmetric, with its diagonal floored at the source's minCov. Caller holds
     * m_stateMutex.
     *
     * @param m Measurement.
     * @return Eigen::Matrix3d Floored covariance.
     */
    Eigen::Matrix3d flooredCov(const PoseMeasurement& m) const;

    /**
     * @brief Takes every queued measurement and applies the ones at or before m_tUs with applyLate(), oldest first,
     * puts the newer ones back on the queue, then gives each applied one's UpdateRecord to the onUpdate() subscribers.
     *
     * Takes m_stateMutex, then m_pendingMutex.
     *
     * @param cycleUs t1Us of the increment just predicted, stamped on each UpdateRecord.
     */
    void drainQueue(int64_t cycleUs);

    /**
     * @brief Drops the longest waiting measurements past FULL_EKF_PENDING_MAX, counted in m_queueDropped. Caller holds
     * m_pendingMutex.
     */
    void trimPending();

    /**
     * @brief Array slot for a source.
     *
     * @param source Source to look up.
     * @return std::size_t Index into m_sourceConfig and m_sourceStats.
     */
    static std::size_t sourceIndex(MeasurementSource source);


    Pose m_x{0.0, 0.0, 0.0}; ///< field pose
    Eigen::Matrix3d m_P = Eigen::Matrix3d::Identity(); ///< covariance of m_x (x, y, θ order, in² and rad²)
    int64_t m_tUs = 0; ///< time of the latest predict, Nano steady_clock (us)
    int64_t m_resetUs = 0; ///< time of the last setPose(), increments starting before it are dropped (us)
    double m_lastSpeed = 0.0; ///< speed over the last applied increment, sizes the inflation over a hole (in/s)
    double m_lastTurnRate = 0.0; ///< |turn rate| over the last applied increment, sizes the inflation over a hole (rad/s)
    FullEkfNoise m_noise; ///< process inflation and recovery
    UpdateResult m_lastUpdate; ///< most recent update, for lastUpdate()
    std::array<HistoryEntry, FULL_EKF_HISTORY_SIZE> m_history{}; ///< ring buffer of past cycles
    int m_histHead = 0; ///< slot the next entry is written to
    int m_histCount = 0; ///< number of stored entries, up to FULL_EKF_HISTORY_SIZE
    std::array<SourceConfig, MEASUREMENT_SOURCE_COUNT> m_sourceConfig{}; ///< per-source settings
    std::array<SourceStats, MEASUREMENT_SOURCE_COUNT> m_sourceStats{}; ///< per-source counters
    mutable std::mutex m_stateMutex; ///< guards m_x, m_P, m_tUs, m_resetUs, m_lastUpdate, history, source settings and counters
    std::vector<PoseMeasurement> m_pending; ///< measurements waiting for a predict() that reaches their stamp
    std::array<uint32_t, MEASUREMENT_SOURCE_COUNT> m_queueDropped{}; ///< per-source drops by trimPending()
    mutable std::mutex m_pendingMutex; ///< guards m_pending and m_queueDropped, submit() runs on other threads. taken after m_stateMutex
    std::vector<PoseCallback> m_resetCallbacks; ///< onPoseReset() subscribers
    std::vector<UpdateCallback> m_updateCallbacks; ///< onUpdate() subscribers
    std::mutex m_callbackMutex; ///< guards m_resetCallbacks and m_updateCallbacks
};
