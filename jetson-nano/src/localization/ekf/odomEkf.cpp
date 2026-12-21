#include "localization/ekf/odomEkf.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>

#include "config/constants/driveConstants.hpp"
#include "config/constants/odomConstants.hpp"
#include "localization/ekf/odomInputsData.hpp"
#include "utils/mathHelpers.hpp"

void OdomEkf::step(const OdomInputs& in) {
    // skip a duplicate, out-of-order, or infinite dt
    if (in.dt <= 0.0 || !std::isfinite(in.dt)) {
        return;
    }

    StampedPose pose;
    PoseIncrement inc;
    {
        std::lock_guard<std::mutex> lock(m_mutex);

        // clear this cycle's flags
        m_health.slipThisCycle = false;
        m_health.predictOnly = false;

        // state at the start of this cycle, the increment is measured from here
        const State before = m_s;

        // start of this cycle, Nano steady_clock (us)
        const int64_t t0Us = in.tUs - std::llround(in.dt * 1e6);

        // link stall or adapter restart: the velocity may have changed arbitrarily, reopen its uncertainty
        if (in.dt > ODOM_EKF_MAX_DT ||
            (m_tUs != 0 && t0Us - m_tUs > std::llround(ODOM_EKF_MAX_DT * 1e6))) {
            m_P.bottomRightCorner<3, 3>() = initialP.bottomRightCorner<3, 3>();
            m_P.topRightCorner<3, 3>().setZero();
            m_P.bottomLeftCorner<3, 3>().setZero();
        }

        // this cycle's covariance starts with the pose known exactly, only the velocity uncertainty carries in
        m_Pstep = m_P;
        m_Pstep.topRows<3>().setZero();
        m_Pstep.leftCols<3>().setZero();

        // move the state forward and grow P
        predict(in.dt);

        Measurement measurement = buildMeasurement(in);
        // no valid source this cycle: coast on the prediction
        if (measurement.z.size() != 0) {
            update(measurement);
        }
        else {
            // nothing applied this cycle
            m_health.predictOnly = true;
            m_omegaObserved = false;
        }

        // forward acceleration over this cycle, for next cycle's IME noise
        m_accelY = std::abs(m_s[4] - m_prevVy) / in.dt;
        m_prevVy = m_s[4];

        // this cycle ends now
        m_tUs = in.tUs;

        inc = stepIncrement(before, t0Us);
        storeIncrement(inc);

        // latest odometry-frame pose with its absolute covariance
        pose = StampedPose{m_tUs, Pose{m_s[0], m_s[1], m_s[2]}, m_P.topLeftCorner<3, 3>()};
    }

    publish(pose, inc);
}

OdomEkf::State OdomEkf::state() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_s;
}

OdomEkf::Cov OdomEkf::covariance() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_P;
}

void OdomEkf::restore(const State& state, const Cov& cov, int64_t tUs, double accelY) {
    // if the state or covariance has a NaN or infinity skip it
    if (!state.allFinite() || !cov.allFinite()) {
        return;
    }

    std::lock_guard<std::mutex> lock(m_mutex);

    // the logged state, covariance and time
    m_s = state;
    m_P = cov;
    m_tUs = tUs;

    // no increment can be composed across this point, same as reset()
    m_Pstep.setZero();
    m_incrementHead = 0;
    m_incrementCount = 0;

    // what step() left for the next step's IME noise
    m_prevVy = state[4];
    m_accelY = accelY;
}

void OdomEkf::reset(const Pose& pose) {
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta)) {
        return;
    }

    std::lock_guard<std::mutex> lock(m_mutex);

    // zero everything, so v_x, v_y, omega start at rest
    m_s.setZero();

    // new pose in the odometry frame, heading wrapped to (-pi, pi]
    m_s[0] = pose.x;
    m_s[1] = pose.y;
    m_s[2] = utils::wrapAngle(pose.theta);

    // drop the old covariance and correlations, start from the initial P
    m_P = initialP;

    // the odometry frame jumped, so no increment can be composed across this point
    m_incrementHead = 0;
    m_incrementCount = 0;
    m_Pstep.setZero();

    // velocity restarts at zero
    m_prevVy = 0.0;
    m_accelY = 0.0;
    m_omegaObserved = true;
}

void OdomEkf::onPose(PoseCallback cb) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_poseCallbacks.push_back(std::move(cb));
}

void OdomEkf::onIncrement(IncrementCallback cb) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_incrementCallbacks.push_back(std::move(cb));
}

std::optional<PoseIncrement> OdomEkf::increment(int64_t t0Us, int64_t t1Us) const {
    std::lock_guard<std::mutex> lock(m_mutex);

    if (t0Us >= t1Us || m_incrementCount == 0) {
        return std::nullopt;
    }

    // oldest stored increment, the slot just past the newest once the buffer wraps
    const int oldest = (m_incrementHead - m_incrementCount + INCREMENT_HISTORY) % INCREMENT_HISTORY;
    // newest stored increment, the slot just before the head
    const int newest = (m_incrementHead - 1 + INCREMENT_HISTORY) % INCREMENT_HISTORY;

    // the span starts before the buffer (too old, or before a reset), or after the latest step
    if (t0Us < m_increments[oldest].t0Us || t0Us >= m_increments[newest].t1Us) {
        return std::nullopt;
    }

    // a span ending after the latest step stops at it
    t1Us = std::min(t1Us, m_increments[newest].t1Us);

    // start with no motion and no uncertainty
    Pose delta{0.0, 0.0, 0.0};
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    // span actually covered
    int64_t firstUs = 0;
    int64_t lastUs = 0;
    int64_t prevT1Us = 0;
    bool any = false;

    for (int k = 0; k < m_incrementCount; ++k) {
        const PoseIncrement& inc = m_increments[(oldest + k) % INCREMENT_HISTORY];

        // skip cycles fully outside [t0Us, t1Us]
        if (inc.t1Us <= t0Us || inc.t0Us >= t1Us) {
            continue;
        }
        // stop at a restart hole so we never compose across missing motion
        if (any && inc.t0Us != prevT1Us) {
            break;
        }

        // both Jacobians at the old delta, before it's overwritten
        const Eigen::Matrix3d Ja = se2::composeJacA(delta, inc.delta);
        const Eigen::Matrix3d Jb = se2::composeJacB(delta);

        // cycles treated as independent, an approximation
        cov = Ja * cov * Ja.transpose() + Jb * inc.cov * Jb.transpose();
        delta = se2::compose(delta, inc.delta);

        if (!any) {
            firstUs = inc.t0Us;
            any = true;
        }
        lastUs = inc.t1Us;
        prevT1Us = inc.t1Us;
    }

    if (!any) {
        return std::nullopt;
    }

    return PoseIncrement{firstUs, lastUs, delta, cov};
}

Twist OdomEkf::twist() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    const double v = m_s[4];
    const double omega = m_s[5];
    Eigen::Matrix2d cov;
    cov << m_P(4, 4), m_P(4, 5),
           m_P(5, 4), m_P(5, 5);
    return Twist{m_tUs, v, omega, cov};
}

OdomHealth OdomEkf::health() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_health;
}

void OdomEkf::countRow(Measurement::Source src, bool kept) {
    // this source's counters
    uint32_t* offered = nullptr;
    uint32_t* rejected = nullptr;
    switch (src) {
        case Measurement::PAR:
            offered = &m_health.offeredPar;
            rejected = &m_health.rejectedPar;
            break;
        case Measurement::PERP:
            offered = &m_health.offeredPerp;
            rejected = &m_health.rejectedPerp;
            break;
        case Measurement::IME_L:
        case Measurement::IME_R:
            offered = &m_health.offeredIme;
            rejected = &m_health.rejectedIme;
            break;
        case Measurement::IMU:
            offered = &m_health.offeredImu;
            rejected = &m_health.rejectedImu;
            break;
    }
    if (offered == nullptr) {
        return;
    }

    ++*offered;
    if (!kept) {
        ++*rejected;
    }
}

PoseIncrement OdomEkf::stepIncrement(const State& before, int64_t t0Us) const {
    // pose at the start and end of this cycle, odometry frame
    const Pose p0{before[0], before[1], before[2]};
    const Pose p1{m_s[0], m_s[1], m_s[2]};

    // motion from p0 to p1 in p0's frame, theta wrapped
    const Pose delta = se2::between(p0, p1);

    // rotate x, y into p0's frame
    Eigen::Matrix3d J = Eigen::Matrix3d::Identity();
    J.topLeftCorner<2, 2>() = Eigen::Rotation2Dd(before[2]).toRotationMatrix();
    const Eigen::Matrix3d cov = J * m_Pstep.topLeftCorner<3, 3>() * J.transpose();

    return PoseIncrement{t0Us, m_tUs, delta, cov};
}

void OdomEkf::storeIncrement(const PoseIncrement& inc) {
    m_increments[m_incrementHead] = inc;
    m_incrementHead = (m_incrementHead + 1) % INCREMENT_HISTORY;
    m_incrementCount = std::min(m_incrementCount + 1, INCREMENT_HISTORY);
}

void OdomEkf::publish(const StampedPose& pose, const PoseIncrement& inc) {
    // copy the lists under the lock so a subscriber added from another thread can't reallocate them mid-loop,
    // then call them with the lock released
    std::vector<PoseCallback> poseCallbacks;
    std::vector<IncrementCallback> incrementCallbacks;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        poseCallbacks = m_poseCallbacks;
        incrementCallbacks = m_incrementCallbacks;
    }

    for (const PoseCallback& cb : poseCallbacks) {
        cb(pose);
    }

    for (const IncrementCallback& cb : incrementCallbacks) {
        cb(inc);
    }
}

void OdomEkf::predict(double dt) {
    // old state
    const double theta = m_s[2];
    const double vX = m_s[3];
    const double vY = m_s[4];
    const double omega = m_s[5];

    // if no applied row observed omega last cycle, decay omega toward 0 so an unobserved spin doesn't coast forever
    const double omegaDecay = m_omegaObserved ? 1.0 : std::exp(-dt / ODOM_EKF_OMEGA_DECAY_SEC);
    const double omegaEff = omega * omegaDecay;

    // heading halfway through the cycle, makes the straight step match the arc
    const double thetaMid = theta + omegaEff * dt / 2.0;
    const double cosThetaMid = std::cos(thetaMid);
    const double sinThetaMid = std::sin(thetaMid);

    // robot-frame velocity rotated into the odometry frame, times dt
    const double dx = dt * (vX * cosThetaMid + vY * sinThetaMid);
    const double dy = dt * (-vX * sinThetaMid + vY * cosThetaMid);

    // F = d(new state) / d(old state), identity except where the pose depends on theta or the velocities
    Cov F = Cov::Identity();
    F(0, 2) = dy; // dx/dtheta, a heading error swings the step sideways
    F(1, 2) = -dx; // dy/dtheta
    F(0, 3) = dt * cosThetaMid; // dx/dvX, sideways speed moves perpendicular to the heading
    F(1, 3) = -dt * sinThetaMid; // dy/dvX
    F(0, 4) = dt * sinThetaMid; // dx/dvY, forward speed moves along the heading
    F(1, 4) = dt * cosThetaMid; // dy/dvY
    F(0, 5) = dy * omegaDecay * dt / 2.0; // dx/domega
    F(1, 5) = -dx * omegaDecay * dt / 2.0; // dy/domega
    F(2, 5) = omegaDecay * dt; // dtheta/domega
    F(5, 5) = omegaDecay;

    // process noise is a change in velocity this cycle
    const double accelStep = ODOM_EKF_ACCEL_SIGMA * dt; // in/s the speed may change this cycle
    const double angAccelStep = ODOM_EKF_ANG_ACCEL_SIGMA * dt; // rad/s the turn rate may change this cycle

    Eigen::Matrix3d Qv = Eigen::Matrix3d::Zero();
    Qv(0, 0) = accelStep * accelStep;
    Qv(1, 1) = accelStep * accelStep;
    Qv(2, 2) = angAccelStep * angAccelStep;

    // G maps a velocity change (vX, vY, omega) into the state, with the same rotation as the prediction
    Eigen::Matrix<double, 6, 3> G = Eigen::Matrix<double, 6, 3>::Zero();
    G(0, 0) = dt * cosThetaMid;
    G(0, 1) = dt * sinThetaMid;
    G(1, 0) = -dt * sinThetaMid;
    G(1, 1) = dt * cosThetaMid;
    G(2, 2) = dt;
    G(3, 0) = 1.0;
    G(4, 1) = 1.0;
    G(5, 2) = 1.0;

    // new state, linear velocities stay constant, omega decays if unobserved
    m_s[0] += dx;
    m_s[1] += dy;
    m_s[2] = utils::wrapAngle(theta + omegaEff * dt);
    m_s[5] = omegaEff;

    // propagate the uncertainty and add this cycle's process noise, in both velocity and pose
    m_P = F * m_P * F.transpose() + G * Qv * G.transpose();
    // same propagation for this cycle's covariance
    m_Pstep = F * m_Pstep * F.transpose() + G * Qv * G.transpose();

    // remove rounding asymmetry
    m_P = ((m_P + m_P.transpose()) / 2.0).eval();
    m_Pstep = ((m_Pstep + m_Pstep.transpose()) / 2.0).eval();
}

OdomEkf::Measurement OdomEkf::buildMeasurement(const OdomInputs& in) const {
    // one row per valid source
    const int n = in.parValid + in.perpValid + in.imeLeftValid + in.imeRightValid + in.imuValid;
    if (n == 0) {
        return Measurement{};
    }

    // H columns 0 to 2 and R off-diagonals stay zero, every row below fills z, H columns 3 to 5, and R's diagonal
    Measurement m;
    m.z.resize(n);
    m.H.setZero(n, 6);
    m.R.setZero(n, n);

    const double dt = in.dt;
    // IME scrub grows with turn rate in either direction
    const double absOmega = std::abs(m_s[5]);

    int row = 0;

    // writes one row (measured value, its source, H in the vX, vY, omega columns, sigma squared into R) and moves to the next
    const auto addRow = [&](double zVal, Measurement::Source s, double hVx, double hVy, double hOmega, double sigma) {
        m.z(row) = zVal;
        m.src[row] = s;
        m.H(row, 3) = hVx;
        m.H(row, 4) = hVy;
        m.H(row, 5) = hOmega;
        m.R(row, row) = sigma * sigma;
        ++row;
    };

    // parallel wheel: dt * (vY - offset * omega), offset positive to the right
    if (in.parValid) {
        const double hOmega = -dt * PARALLEL_TRACKING_WHEEL_OFFSET;
        const double sigma = ODOM_EKF_TRACKING_SIGMA_PER_IN * std::abs(in.dsPar) + ODOM_EKF_TRACKING_SIGMA_FLOOR;
        addRow(in.dsPar, Measurement::PAR, 0.0, dt, hOmega, sigma);
    }

    // perpendicular wheel: dt * (vX - offset * omega), offset positive behind
    // it can miss the robot's slide in turns, so its error also grows with the sideways accel |vY * omega|, which
    // widens the sideways step the full EKF gets and lets LiDAR correct the slide instead of failing the gate
    if (in.perpValid) {
        const double hOmega = -dt * PERPENDICULAR_TRACKING_WHEEL_OFFSET;
        const double latAccel = std::abs(m_s[4] * m_s[5]);
        const double sigma = ODOM_EKF_TRACKING_SIGMA_PER_IN * std::abs(in.dsPerp) + ODOM_EKF_TRACKING_SIGMA_FLOOR
                           + ODOM_EKF_PERP_SIGMA_PER_LAT_ACCEL * latAccel * dt;
        addRow(in.dsPerp, Measurement::PERP, dt, 0.0, hOmega, sigma);
    }

    // drive IMEs: dt * (vY +/- omega * track / 2), noisier and worse in turns, validated per side
    if (in.imeLeftValid || in.imeRightValid) {
        const double hOmega = dt * TRACK_WIDTH / 2.0;
        // error shared by both sides: turn scrub, acceleration, and the floor
        const double turnSigma = ODOM_EKF_IME_SIGMA_PER_OMEGA * absOmega
                               + ODOM_EKF_IME_SIGMA_PER_ACCEL * m_accelY
                               + ODOM_EKF_IME_SIGMA_FLOOR;
        if (in.imeLeftValid) {
            const double sigmaLeft = ODOM_EKF_IME_SIGMA_PER_IN * std::abs(in.dsLeft) + turnSigma;
            addRow(in.dsLeft, Measurement::IME_L, 0.0, dt, hOmega, sigmaLeft);
        }
        if (in.imeRightValid) {
            const double sigmaRight = ODOM_EKF_IME_SIGMA_PER_IN * std::abs(in.dsRight) + turnSigma;
            addRow(in.dsRight, Measurement::IME_R, 0.0, dt, -hOmega, sigmaRight);
        }
    }

    // IMU: dt * omega, heading jitter plus drift times dt
    if (in.imuValid) {
        const double sigma = ODOM_EKF_IMU_NOISE_DENSITY * std::sqrt(dt) + ODOM_EKF_IMU_BIAS_SIGMA * dt;
        addRow(in.dTheta, Measurement::IMU, 0.0, 0.0, dt, sigma);
    }

    // a source counted but not added (or the reverse) would leave bad rows, skip the update instead
    if (row != n) {
        return Measurement{};
    }
    return m;
}

void OdomEkf::update(const Measurement& m) {
    // nothing to correct with
    if (m.z.size() == 0) {
        return;
    }

    // rows this cycle
    const int rows = static_cast<int>(m.z.size());
    // indices of rows that passed the gate
    std::array<int, MAX_ROWS> keptRows;
    // how many of keptRows are filled
    int keptCount = 0;

    // column i is P * H_i^T
    const Gain PHt = m_P * m.H.transpose();

    // gate results for the slip check and omega observation tracking
    bool imeLRejected = false;
    bool imeRRejected = false;
    bool parAccepted = false;
    bool omegaObserved = false;

    // drop any row whose disagreement with the prediction is too big to be noise
    for (int i = 0; i < rows; ++i) {
        // this row of H, 1 x 6, picks the states the source measures
        const auto hRow = m.H.row(i);
        // innovation, measured minus predicted
        const double nuI = m.z(i) - hRow.dot(m_s);
        // S(i, i), how big the innovation should be: state uncertainty plus sensor noise
        const double sII = hRow.dot(PHt.col(i)) + m.R(i, i);
        // innovation in its own standard deviations (squared)
        const double d2 = nuI * nuI / sII;
        // every row is gated, tracking wheels too: a stale wheel reads 0 while moving, and the speed check can't catch
        // that. a hard shove is covered by ODOM_EKF_ACCEL_SIGMA in the process noise
        const bool kept = d2 <= ODOM_EKF_ROW_GATE;

        // offered and rejected counts for this row's source
        countRow(m.src[i], kept);

        if (kept) {
            keptRows[keptCount++] = i;
            if (m.src[i] == Measurement::PAR) {
                parAccepted = true;
            }
            // if the row depends on omega it observed omega, a tracking wheel does through its offset
            if (m.H(i, 5) != 0.0) {
                omegaObserved = true;
            }
        }
        else {
            // which IME side was rejected, for the slip check
            if (m.src[i] == Measurement::IME_L) {
                imeLRejected = true;
            }
            if (m.src[i] == Measurement::IME_R) {
                imeRRejected = true;
            }
        }
    }

    // drive wheels slipped: both IMEs rejected, parallel wheel kept
    m_health.slipThisCycle = imeLRejected && imeRRejected && parAccepted;
    m_omegaObserved = omegaObserved;

    // every source disagreed, so coast on the prediction
    if (keptCount == 0) {
        // nothing applied this cycle
        m_health.predictOnly = true;
        return;
    }

    // the surviving rows, packed together
    MeasVec zKept(keptCount);
    MeasMat hKept(keptCount, 6);
    MeasCov rKept = MeasCov::Zero(keptCount, keptCount);
    Gain PHtKept(6, keptCount);

    // copy each kept row down, PHt's column is reused instead of recomputed
    for (int i = 0; i < keptCount; ++i) {
        const int src = keptRows[i];
        zKept(i) = m.z(src);
        hKept.row(i) = m.H.row(src);
        rKept(i, i) = m.R(src, src);
        PHtKept.col(i) = PHt.col(src);
    }

    // how far off the prediction was, one entry per kept row
    const MeasVec nu = zKept - hKept * m_s;
    // innovation covariance, off-diagonals say how much the rows see the same uncertainty
    const MeasCov S = hKept * PHtKept + rKept;
    // gain, 6 x keptCount, how far to move each state per unit of each row's innovation
    const Gain K = S.ldlt().solve(PHtKept.transpose()).transpose();

    // correct the state, then keep heading in (-pi, pi]
    m_s += K * nu;
    m_s[2] = utils::wrapAngle(m_s[2]);

    // Joseph form, a sum of two symmetric products
    const Cov ikh = Cov::Identity() - K * hKept;
    m_P = ikh * m_P * ikh.transpose() + K * rKept * K.transpose();
    // same correction for this cycle's covariance, with the gain from the full P
    m_Pstep = ikh * m_Pstep * ikh.transpose() + K * rKept * K.transpose();

    // remove rounding asymmetry
    m_P = ((m_P + m_P.transpose()) / 2.0).eval();
    m_Pstep = ((m_Pstep + m_Pstep.transpose()) / 2.0).eval();
}
