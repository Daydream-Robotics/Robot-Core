#include "localization/ekf/fullEkf.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>

#include "config/constants/odomConstants.hpp"
#include "utils/mathHelpers.hpp"

FullEkf::FullEkf(const FullEkfNoise& noise) : m_noise(noise) {}


void FullEkf::setPose(const StampedPose& p) {
    // skip a pose or covariance with a NaN or infinity
    if (!(std::isfinite(p.pose.x) && std::isfinite(p.pose.y) && std::isfinite(p.pose.theta) && p.cov.allFinite())) {
        return;
    }

    // rounding asymmetry removed first, so the check below is on the matrix that gets stored (llt() reads only the
    // lower triangle)
    const Eigen::Matrix3d cov = ((p.cov + p.cov.transpose()) / 2.0).eval();

    // skip a covariance that isn't positive definite
    if (cov.llt().info() != Eigen::Success) {
        return;
    }

    // the stored state, handed to subscribers after the state lock is released
    StampedPose reset;

    {
        // state lock first, then the queue lock, the same order as drainQueue(), so a drain can't take measurements
        // from before the reset and apply them after it
        std::lock_guard<std::mutex> lock(m_stateMutex);

        // drop measurements queued before the reset
        {
            std::lock_guard<std::mutex> pendingLock(m_pendingMutex);
            m_pending.clear();
        }

        // new state, heading wrapped
        m_x = Pose{p.pose.x, p.pose.y, utils::wrapAngle(p.pose.theta)};
        m_P = cov;
        // rejections from before the reset don't count, for any source
        for (SourceStats& s : m_sourceStats) {
            s.rejectStreak = 0;
        }

        // forget cycles from before the reset
        m_histHead = 0;
        m_histCount = 0;

        // measurements stamped before the reset now count as too old
        m_tUs = p.tUs;
        // increments that started before this reset are dropped
        m_resetUs = p.tUs;
        // the speed before the reset doesn't carry over
        m_lastSpeed = 0.0;
        m_lastTurnRate = 0.0;
        // start state as the first history entry, no motion led to it
        pushHistory(PoseIncrement{p.tUs, p.tUs, Pose{0.0, 0.0, 0.0}, Eigen::Matrix3d::Zero()});

        // no update since the reset yet
        m_lastUpdate = UpdateResult{};

        // copy what the filter stored, wrapped heading and symmetric P
        reset = StampedPose{m_tUs, m_x, m_P};
    }

    // copy the subscribers under the lock so a callback can call onPoseReset()
    std::vector<PoseCallback> callbacks;
    {
        std::lock_guard<std::mutex> lock(m_callbackMutex);
        callbacks = m_resetCallbacks;
    }

    // tell subscribers after both locks are released
    for (const PoseCallback& cb : callbacks) {
        cb(reset);
    }
}

void FullEkf::onPoseReset(PoseCallback cb) {
    std::lock_guard<std::mutex> lock(m_callbackMutex);
    // keep every subscriber, each gets every reset
    m_resetCallbacks.push_back(std::move(cb));
}

void FullEkf::onUpdate(UpdateCallback cb) {
    // keep every subscriber, each gets every record
    std::lock_guard<std::mutex> lock(m_callbackMutex);
    m_updateCallbacks.push_back(std::move(cb));
}

void FullEkf::predict(const PoseIncrement& inc) {
    // skip an increment with a NaN or infinity, the queue is still drained below
    if (std::isfinite(inc.delta.x) && std::isfinite(inc.delta.y) && std::isfinite(inc.delta.theta) && inc.cov.allFinite()) {
        std::lock_guard<std::mutex> lock(m_stateMutex);

        // if the increment started before the last reset, drop it
        if (inc.t0Us >= m_resetUs) {
            // if there is a time hole before inc (e.g. adapter re-seed on epoch change), inflate inc.cov for the gap
            // so both the live state and any replay through propagateSpan() see the added uncertainty
            PoseIncrement bridged = inc;
            if (m_tUs != 0 && inc.t0Us > m_tUs) {
                const double gapS = static_cast<double>(inc.t0Us - m_tUs) * 1e-6;
                // motion lost in the hole, the last speed held over it plus what acceleration could add
                const double posSigma = m_lastSpeed * gapS + 0.5 * ODOM_EKF_ACCEL_SIGMA * gapS * gapS;
                const double thSigma = m_lastTurnRate * gapS + 0.5 * ODOM_EKF_ANG_ACCEL_SIGMA * gapS * gapS;
                const double posVar = std::min(m_noise.recoveryP(0, 0), posSigma * posSigma);
                const double thVar = std::min(m_noise.recoveryP(2, 2), thSigma * thSigma);
                bridged.cov(0, 0) += posVar;
                bridged.cov(1, 1) += posVar;
                bridged.cov(2, 2) += thVar;
            }

            // speed over this increment, for the next hole
            const double dtS = static_cast<double>(inc.t1Us - inc.t0Us) * 1e-6;
            if (dtS > 0.0) {
                m_lastSpeed = std::hypot(inc.delta.x, inc.delta.y) / dtS;
                m_lastTurnRate = std::abs(inc.delta.theta) / dtS;
            }

            // move the state forward one cycle
            propagate(bridged);
            // save this cycle for late measurements
            pushHistory(bridged);
        }
    }

    // then the queued measurements, tagged with this cycle for the log. after the increment, so one stamped inside
    // this cycle is applied at its own time within it, not to the state from before the motion
    drainQueue(inc.t1Us);
}

void FullEkf::submit(const PoseMeasurement& m) {
    // queue it, the EKF thread applies it on a later predict()
    std::lock_guard<std::mutex> lock(m_pendingMutex);
    m_pending.push_back(m);
    trimPending();
}

void FullEkf::trimPending() {
    // drop the longest waiting ones, counted for their source
    while (m_pending.size() > static_cast<std::size_t>(FULL_EKF_PENDING_MAX)) {
        ++m_queueDropped[sourceIndex(m_pending.front().source)];
        m_pending.erase(m_pending.begin());
    }
}

StampedPose FullEkf::latest() const {
    // the EKF thread may be writing m_x and m_P
    std::lock_guard<std::mutex> lock(m_stateMutex);
    // copy out while locked
    return StampedPose{m_tUs, m_x, m_P};
}

UpdateResult FullEkf::lastUpdate() const {
    // update() writes m_lastUpdate under the lock
    std::lock_guard<std::mutex> lock(m_stateMutex);
    return m_lastUpdate;
}

Eigen::Vector3d FullEkf::innovation(const PoseMeasurement& m) const {
    // measured minus predicted, heading wrapped
    return Eigen::Vector3d(m.pose.x - m_x.x, m.pose.y - m_x.y, utils::wrapAngle(m.pose.theta - m_x.theta));
}

Eigen::Matrix3d FullEkf::flooredCov(const PoseMeasurement& m) const {
    // rounding asymmetry removed, then the diagonal floored
    const SourceConfig& cfg = m_sourceConfig[sourceIndex(m.source)];
    Eigen::Matrix3d R = ((m.cov + m.cov.transpose()) / 2.0).eval();
    for (int i = 0; i < 3; ++i) {
        R(i, i) = std::max(R(i, i), cfg.minCov(i, i));
    }
    return R;
}

void FullEkf::correct(const Eigen::Vector3d& nu, const Eigen::Matrix3d& R, const Eigen::LDLT<Eigen::Matrix3d>& sLdlt) {
    // Kalman gain, P S⁻¹
    const Eigen::Matrix3d K = sLdlt.solve(m_P).transpose();

    // move the pose by gain times innovation, heading wrapped
    const Eigen::Vector3d dx = K * nu;
    m_x.x += dx(0);
    m_x.y += dx(1);
    m_x.theta = utils::wrapAngle(m_x.theta + dx(2));

    // Joseph form covariance update
    const Eigen::Matrix3d ikh = Eigen::Matrix3d::Identity() - K;
    m_P = ikh * m_P * ikh.transpose() + K * R * K.transpose();
    // remove rounding asymmetry
    m_P = ((m_P + m_P.transpose()) / 2.0).eval();
}

UpdateResult FullEkf::update(const PoseMeasurement& m, bool& raisedP) {
    // not accepted until it passes the gate
    UpdateResult result = {m.tUs, m.source};
    raisedP = false;

    // this source's settings and counters
    const SourceConfig& cfg = m_sourceConfig[sourceIndex(m.source)];
    SourceStats& stats = m_sourceStats[sourceIndex(m.source)];

    // skip a disabled source, a NaN or infinity, or a negative variance. a variance of 0 is floored below
    if (!cfg.enabled || !(std::isfinite(m.pose.x) && std::isfinite(m.pose.y)
        && std::isfinite(m.pose.theta) && m.cov.allFinite()) || (m.cov.diagonal().array() < 0.0).any()) {
        ++stats.rejected;
        return result;
    }

    // innovation and floored measurement covariance
    const Eigen::Vector3d nu = innovation(m);
    const Eigen::Matrix3d R = flooredCov(m);

    // skip a covariance that isn't positive definite after the floor (off-diagonals too big for the variances), it
    // could make P indefinite
    if (R.llt().info() != Eigen::Success) {
        ++stats.rejected;
        return result;
    }

    // after too many rejections in a row, or if P is no longer positive definite, raise P so the gate reopens
    if (stats.rejectStreak >= m_noise.recoveryRejects || m_P.llt().info() != Eigen::Success) {
        raiseP();
        stats.rejectStreak = 0;
        raisedP = true;
    }

    // innovation covariance, filter uncertainty plus measurement noise
    const Eigen::Matrix3d S = m_P + R;
    // factor S once for both solves
    const Eigen::LDLT<Eigen::Matrix3d> sLdlt = S.ldlt();
    // reject if S can't be factored or isn't positive definite
    if (sLdlt.info() != Eigen::Success || !sLdlt.isPositive()) {
        ++stats.rejected;
        return result;
    }

    // Mahalanobis distance squared
    const double d2 = nu.dot(sLdlt.solve(nu));
    result.nis = d2;

    // reject if d² isn't a number or is negative
    if (!std::isfinite(d2) || d2 < 0.0) {
        ++stats.rejected;
        return result;
    }

    // NIS for tuning
    stats.lastNis = d2;

    // reject above this source's gate
    if (d2 > cfg.gate) {
        ++stats.rejectStreak;
        ++stats.rejected;
        return result;
    }
    stats.rejectStreak = 0;

    // correct the state
    correct(nu, R, sLdlt);

    // applied
    ++stats.accepted;
    result.accepted = true;
    return result;
}

void FullEkf::drainQueue(int64_t cycleUs) {
    // what the filter did with each measurement, handed to subscribers after the state lock is released
    std::vector<UpdateRecord> records;

    {
        // state lock first, then the queue lock, the same order as setPose(), so a reset can't land between taking
        // the queue and applying it
        std::lock_guard<std::mutex> lock(m_stateMutex);

        // take every queued measurement, m_pending is left empty
        std::vector<PoseMeasurement> batch;
        {
            std::lock_guard<std::mutex> pendingLock(m_pendingMutex);
            batch.swap(m_pending);
        }

        // nothing queued this cycle
        if (batch.empty()) {
            return;
        }

        // oldest first
        std::sort(batch.begin(), batch.end(), [](const PoseMeasurement& a, const PoseMeasurement& b) {
            return a.tUs < b.tUs;
        });

        // newer than the state, waiting for the increment that reaches their time
        std::vector<PoseMeasurement> notYet;

        // apply each one and keep the latest result
        for (const PoseMeasurement& m : batch) {
            // no increment covers its time yet, applying it now would add this gap's motion on top of it
            if (m.tUs > m_tUs) {
                notYet.push_back(m);
                continue;
            }

            // this source's too-old count before applying it
            const uint32_t tooOldBefore = m_sourceStats[sourceIndex(m.source)].tooOld;

            // applied at its own time, with the cycles since replayed
            m_lastUpdate = applyLate(m);

            // record what the filter did with it, tooOld if applyLate() raised the count
            const bool tooOld = m_sourceStats[sourceIndex(m.source)].tooOld != tooOldBefore;
            records.push_back(UpdateRecord{cycleUs, m, m_lastUpdate, tooOld});
        }

        // back on the queue, ahead of anything submitted since, still under the state lock so a setPose() clears them
        if (!notYet.empty()) {
            std::lock_guard<std::mutex> pendingLock(m_pendingMutex);
            m_pending.insert(m_pending.begin(), notYet.begin(), notYet.end());
            trimPending();
        }
    }

    // copy the subscribers under the lock so a callback can call onUpdate()
    std::vector<UpdateCallback> callbacks;
    {
        std::lock_guard<std::mutex> lock(m_callbackMutex);
        callbacks = m_updateCallbacks;
    }

    // give every record to every subscriber after both locks are released
    for (const UpdateRecord& record : records) {
        for (const UpdateCallback& cb : callbacks) {
            cb(record);
        }
    }
}

void FullEkf::raiseP() {
    // if P is no longer positive definite, start again from the recovery covariance, otherwise raise it to at least that
    if (m_P.llt().info() != Eigen::Success) {
        m_P = m_noise.recoveryP;
    }
    else {
        m_P = m_P.cwiseMax(m_noise.recoveryP);
    }
}

void FullEkf::reapply(const AppliedMeasurement& applied) {
    // raise P the same way the first time did
    if (applied.raisedP) {
        raiseP();
    }

    // a rejected one only raised P
    if (!applied.accepted) {
        return;
    }

    // innovation against the replayed state, floored covariance
    const Eigen::Vector3d nu = innovation(applied.m);
    const Eigen::Matrix3d R = flooredCov(applied.m);

    // if S can't be factored, skip it, the replayed state stays uncorrected by this one
    const Eigen::LDLT<Eigen::Matrix3d> sLdlt = (m_P + R).ldlt();
    if (sLdlt.info() != Eigen::Success || !sLdlt.isPositive()) {
        return;
    }

    // accepted the first time, so no gate
    correct(nu, R, sLdlt);
}

std::optional<StampedPose> FullEkf::poseAt(int64_t tUs) const {
    std::lock_guard<std::mutex> lock(m_stateMutex);
    // first entry at or after tUs, nothing if empty or too old
    const std::optional<int> found = findEntry(tUs);
    if (found == std::nullopt) {
        return std::nullopt;
    }

    // oldest slot in the ring, then entry *found
    const int oldest = (m_histHead - m_histCount + FULL_EKF_HISTORY_SIZE) % FULL_EKF_HISTORY_SIZE;
    const HistoryEntry& b = m_history[(oldest + *found) % FULL_EKF_HISTORY_SIZE];
    // newer than the newest entry
    if (b.tUs < tUs) {
        return std::nullopt;
    }

    // exact hit
    if (b.tUs == tUs) {
        return StampedPose{b.tUs, b.x, b.P};
    }

    // entry just before tUs
    const HistoryEntry& a = m_history[(oldest + *found - 1) % FULL_EKF_HISTORY_SIZE];
    // fraction of the way from a to b
    const double alpha = static_cast<double>(tUs - a.tUs) / static_cast<double>(b.tUs - a.tUs);
    // x and y linear, heading the short way around
    const Pose p {(a.x.x + alpha * (b.x.x - a.x.x)), (a.x.y + alpha * (b.x.y - a.x.y)), utils::wrapAngle(a.x.theta + alpha * utils::wrapAngle(b.x.theta - a.x.theta))};
    // covariance from the nearer entry
    return StampedPose{tUs, p, alpha < 0.5 ? a.P : b.P};
}

void FullEkf::setSourceConfig(MeasurementSource source, const SourceConfig& config) {
    // if the gate is NaN, infinite or not positive, keep the old settings
    if (!std::isfinite(config.gate) || config.gate <= 0.0) {
        return;
    }

    // if the covariance floor has a NaN, an infinity or a negative variance, keep the old settings
    if (!config.minCov.allFinite() || config.minCov.diagonal().minCoeff() < 0.0) {
        return;
    }

    std::lock_guard<std::mutex> lock(m_stateMutex);
    // replace this source's settings
    m_sourceConfig[sourceIndex(source)] = config;
}

void FullEkf::setSourceEnabled(MeasurementSource source, bool enabled) {
    std::lock_guard<std::mutex> lock(m_stateMutex);
    // turn this source on or off
    m_sourceConfig[sourceIndex(source)].enabled = enabled;
}

SourceStats FullEkf::sourceStats(MeasurementSource source) const {
    std::lock_guard<std::mutex> lock(m_stateMutex);
    // copy this source's counters
    SourceStats stats = m_sourceStats[sourceIndex(source)];
    // and the queue's drops, state lock then queue lock like everywhere else
    std::lock_guard<std::mutex> pendingLock(m_pendingMutex);
    stats.queueDropped = m_queueDropped[sourceIndex(source)];
    return stats;
}

std::size_t FullEkf::sourceIndex(MeasurementSource source) {
    return static_cast<std::size_t>(source);
}

void FullEkf::propagate(const PoseIncrement& inc) {
    // Jacobians at the old pose
    const Eigen::Matrix3d F = se2::composeJacA(m_x, inc.delta);
    const Eigen::Matrix3d G = se2::composeJacB(m_x);

    // move the pose by this cycle's increment
    m_x = se2::compose(m_x, inc.delta);

    // propagate the covariance
    m_P = F * m_P * F.transpose() + G * inc.cov * G.transpose() + m_noise.qExtra;
    // remove rounding asymmetry
    m_P = ((m_P + m_P.transpose()) / 2.0).eval();

    // time of the new pose
    m_tUs = inc.t1Us;
}

void FullEkf::pushHistory(const PoseIncrement& inc) {
    // store the state after this cycle and the increment that led to it
    m_history[m_histHead] = HistoryEntry{m_tUs, m_x, m_P, inc, {}};
    // move the head forward
    m_histHead = (m_histHead + 1) % FULL_EKF_HISTORY_SIZE;
    // count up until the buffer is full
    m_histCount = std::min(m_histCount + 1, FULL_EKF_HISTORY_SIZE);
}

std::optional<int> FullEkf::findEntry(int64_t tUs) const {
    // oldest slot in the ring
    const int oldest = (m_histHead - m_histCount + FULL_EKF_HISTORY_SIZE) % FULL_EKF_HISTORY_SIZE;
    // nothing stored, or older than the history
    if (m_histCount == 0 || tUs < m_history[oldest].tUs) {
        return std::nullopt;
    }

    // binary search
    int lo = 0;
    int hi = m_histCount - 1;
    while (lo < hi) {
        const int mid = (lo + hi) / 2;
        if (m_history[(oldest + mid) % FULL_EKF_HISTORY_SIZE].tUs < tUs) {
            lo = mid + 1;
        }
        else {
            hi = mid;
        }
    }
    // first entry at or after tUs
    return lo;
}

UpdateResult FullEkf::applyLate(const PoseMeasurement& m) {
    // first entry at or after m.tUs
    const std::optional<int> found = findEntry(m.tUs);
    if (found == std::nullopt) {
        // older than the history, drop and count it for this source
        ++m_sourceStats[sourceIndex(m.source)].tooOld;
        return UpdateResult{m.tUs, m.source};
    }

    // oldest slot in the ring
    const int oldest = (m_histHead - m_histCount + FULL_EKF_HISTORY_SIZE) % FULL_EKF_HISTORY_SIZE;
    HistoryEntry& e = m_history[(oldest + *found) % FULL_EKF_HISTORY_SIZE];
    UpdateResult result{m.tUs, m.source};

    if (*found == 0) {
        // stamped at the oldest entry's own time, there's no earlier state to start its cycle from, so correct the
        // entry's state directly
        m_x = e.x;
        m_P = e.P;
        m_tUs = e.tUs;
        bool raisedP = false;
        result = update(m, raisedP);
        e.x = m_x;
        e.P = m_P;
        // kept if accepted, or if it raised P, so a replay does the same
        if (result.accepted || raisedP) {
            insertApplied(e, AppliedMeasurement{m, raisedP, result.accepted});
        }
    }
    else {
        // start from the entry before, and run the measurement's cycle with the measurement applied at its own time
        const HistoryEntry& prev = m_history[(oldest + *found - 1) % FULL_EKF_HISTORY_SIZE];
        m_x = prev.x;
        m_P = prev.P;
        m_tUs = prev.tUs;
        replayEntry(e, &m, &result);
    }

    // replay the later cycles up to now, with the measurements already applied in each one
    for (int i = *found + 1; i < m_histCount; ++i) {
        replayEntry(m_history[(oldest + i) % FULL_EKF_HISTORY_SIZE], nullptr, nullptr);
    }
    return result;
}

double FullEkf::fractionOf(const PoseIncrement& inc, int64_t tUs) {
    // a zero-length increment (the reset entry) is all at its end
    if (inc.t1Us <= inc.t0Us) {
        return 1.0;
    }
    const double frac = static_cast<double>(tUs - inc.t0Us) / static_cast<double>(inc.t1Us - inc.t0Us);
    return std::clamp(frac, 0.0, 1.0);
}

void FullEkf::propagateSpan(const PoseIncrement& inc, double from, double to) {
    // the part of the increment from one fraction to the other. the motion is scaled linearly, which is close for one
    // cycle (a short, nearly straight arc). from 0 to 1 is exactly inc.delta
    const Pose start{inc.delta.x * from, inc.delta.y * from, inc.delta.theta * from};
    const Pose end{inc.delta.x * to, inc.delta.y * to, inc.delta.theta * to};
    const Pose piece = (from == 0.0) ? end : se2::between(start, end);

    // Jacobians at the current pose
    const Eigen::Matrix3d F = se2::composeJacA(m_x, piece);
    const Eigen::Matrix3d G = se2::composeJacB(m_x);

    // move the pose by the piece
    m_x = se2::compose(m_x, piece);

    // the piece gets its share of the increment's noise and of the process inflation, so the parts add up to one cycle
    const double share = to - from;
    m_P = F * m_P * F.transpose() + share * (G * inc.cov * G.transpose()) + share * m_noise.qExtra;
    // remove rounding asymmetry
    m_P = ((m_P + m_P.transpose()) / 2.0).eval();

    // time at the end of the piece, exactly t1 at the end of the cycle
    m_tUs = (to >= 1.0) ? inc.t1Us
                        : inc.t0Us + static_cast<int64_t>(std::llround(to * static_cast<double>(inc.t1Us - inc.t0Us)));
}

void FullEkf::replayEntry(HistoryEntry& f, const PoseMeasurement* fresh, UpdateResult* freshResult) {
    // how far through the cycle the state is
    double done = 0.0;
    // measurements kept with the entry after this pass, in time order
    std::vector<AppliedMeasurement> kept;
    kept.reserve(f.applied.size() + (fresh ? 1 : 0));

    // walk the stored measurements and the fresh one in time order, moving along the increment to each one's time
    size_t k = 0;
    bool freshPending = fresh != nullptr;
    while (k < f.applied.size() || freshPending) {
        // the fresh one goes before a stored one with a later stamp
        const bool takeFresh = freshPending && (k >= f.applied.size() || fresh->tUs < f.applied[k].m.tUs);
        const int64_t tUs = takeFresh ? fresh->tUs : f.applied[k].m.tUs;

        // move along the increment to its time
        const double at = std::max(done, fractionOf(f.inc, tUs));
        if (at > done) {
            propagateSpan(f.inc, done, at);
            done = at;
        }

        if (takeFresh) {
            // a new measurement goes through the gate, and is kept if accepted or if it raised P, so a later replay
            // does the same
            bool raisedP = false;
            *freshResult = update(*fresh, raisedP);
            if (freshResult->accepted || raisedP) {
                kept.push_back(AppliedMeasurement{*fresh, raisedP, freshResult->accepted});
            }
            freshPending = false;
        }
        else {
            // a stored one is applied again without the gate (or only raises P again, if it was rejected)
            reapply(f.applied[k]);
            kept.push_back(f.applied[k]);
            ++k;
        }
    }

    // the rest of the cycle
    if (done < 1.0) {
        propagateSpan(f.inc, done, 1.0);
    }

    // save the replayed entry
    f.applied = std::move(kept);
    f.x = m_x;
    f.P = m_P;
}

void FullEkf::insertApplied(HistoryEntry& e, const AppliedMeasurement& applied) {
    // keep the entry's measurements in time order, after any with the same stamp
    const auto pos = std::upper_bound(e.applied.begin(), e.applied.end(), applied.m.tUs,
                                      [](int64_t tUs, const AppliedMeasurement& a) { return tUs < a.m.tUs; });
    e.applied.insert(pos, applied);
}
