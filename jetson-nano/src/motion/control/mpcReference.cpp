#include "motion/control/mpcReference.hpp"

#include "utils/mathHelpers.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

template<class Drive, std::size_t F>
MPCReference<Drive, F>::MPCReference(const Params& params)
    : m_params(params),
      m_G(Drive::G(params.geom)),
      m_K(Drive::K(params.geom)),
      m_profile(typename VelocityProfile<Drive>::Limits{params.geom, params.a, params.b, params.a_max, params.a_lat_max}) {
    //a diff drive can only face along its path
    if constexpr (!Drive::HOLONOMIC) {
        m_params.heading = HeadingMode::TANGENT;
    }
}

//build reference trajectory
template<class Drive, std::size_t F>
typename MPCReference<Drive, F>::ZRef MPCReference<Drive, F>::build(const Pose& currentPose, const ALS_Path& path, std::size_t idx, bool reverse, const VecM& omega) {
    //measured speed from the body twist of the measured group speeds
    double vx_meas = 0.0;
    double vy_meas = 0.0;
    for (std::size_t j = 0; j < N; j++) {
        vx_meas += m_K[0][j] * omega(j);
        vy_meas += m_K[1][j] * omega(j);
    }
    double v_meas = std::hypot(vx_meas, vy_meas);

    // if the profile isn't planned for this path (a new path, or after reset()), plan it from the robot's place on the path and its speed, and start the clock there
    if (m_path != &path) {
        // latch the heading HOLD keeps on the first build after reset()
        if (!m_have_hold) {
            m_hold_theta = currentPose.theta;
            m_have_hold = true;
        }

        // robot heading, compass
        const double th = currentPose.theta;
        const double cosTh = std::cos(th);
        const double sinTh = std::sin(th);

        // robot velocity in the field frame, forward is (sin, cos) and left is (-cos, sin)
        const double vfx = vx_meas * sinTh - vy_meas * cosTh;
        const double vfy = vx_meas * cosTh + vy_meas * sinTh;

        // direction the path moves at the robot, the same for forward and reverse paths
        const double hTravel = path.getSamples()[idx].heading;

        // speed along the path's direction of travel, 0 if the robot is moving the other way
        const double vAlong = std::max(0.0, vfx * std::sin(hTravel) + vfy * std::cos(hTravel));

        // plan the profile from that speed
        m_profile.build(path, reverse, m_params.heading, m_hold_theta, vAlong);

        // arc length of the path point closest to the robot (in)
        const double startS = path.getSamples()[idx].s;

        // if the robot isn't at the path start, redo the speed-up from where it is at that speed
        if (startS > 0.0) {
            m_profile.replanFrom(startS, vAlong);
        }

        // start the clock at the robot's place on the profile
        m_tau = m_profile.timeAtS(startS);
        m_path = &path;
        // a new path (or a restart mid-path) latches its own end approach
        m_endLatched = false;
    }
    else {
        // otherwise move the clock forward one MPC tick
        m_tau += m_params.h;
    }
    const std::vector<Sample>& samples = path.getSamples();
    // arc length of the path point closest to the robot (in)
    const double robotS = samples[idx].s;
    // arc length the plan says the robot should be at (in)
    const double refS = m_profile.sAt(m_tau);

    // if the robot is behind and the plan's speed is more than MPC_REF_REPLAN_DV above its measured speed, replan from its position and speed and move the clock to it
    if (refS > robotS && m_profile.vAt(m_tau) - v_meas > MPC_REF_REPLAN_DV) {
        m_profile.replanFrom(robotS, v_meas);
        m_tau = m_profile.timeAtS(robotS);
    }
    // if the robot is more than MPC_REF_MAX_LAG_IN behind, move the clock back so the plan is that far ahead
    else if (refS - robotS > MPC_REF_MAX_LAG_IN) {
        m_tau = m_profile.timeAtS(robotS + MPC_REF_MAX_LAG_IN);
    }
    // if the robot is ahead of the plan, move the clock up to the robot
    else if (robotS > refS) {
        m_tau = m_profile.timeAtS(robotS);
    }

    constexpr double INF = std::numeric_limits<double>::infinity();

    //sample period (s)
    const double h = m_params.h;
    //top speed each group plans for (rad/s): a tank drive's is MPC_REF_WHEEL_FRAC of the top speed measured on the
    //ground at 12 V, other drives have none measured so theirs is 90% of each group's 12 V steady state
    std::array<double, N> wheel_max{};
    for (std::size_t j = 0; j < N; j++) {
        if constexpr (!Drive::HOLONOMIC) {
            wheel_max[j] = MPC_REF_WHEEL_FRAC * MPC_REF_WHEEL_TOP_RAD_S;
        }
        else {
            wheel_max[j] = 0.9 * 12.0 * m_params.b[j] / m_params.a[j];
        }
    }
    // max feasible heading rate derate to 90%: the slowest group that spins to rotate the robot sets it
    double W_REF_MAX = INF;
    for (std::size_t j = 0; j < N; j++) {
        if (std::abs(m_G[j][2]) > 1e-9) {
            W_REF_MAX = std::min(W_REF_MAX, wheel_max[j] / std::abs(m_G[j][2]));
        }
    }
    W_REF_MAX *= 0.9;

    //target heading at a path point before rate limiting
    const HeadingMode mode = m_params.heading;
    const double hold_theta = m_hold_theta;
    auto headingAt = [mode, reverse, hold_theta](const InterpSample& smp) -> double {
        if (mode == HeadingMode::HOLD) {
            return hold_theta;
        }
        //TANGENT: if driving backwards, face opposite to path tangent
        return reverse ? utils::wrapAngle(smp.theta + PI) : smp.theta;
    };

    // end approach: the first tick within MPC_END_APPROACH_IN of the path end latches the robot's sideways offset and
    // the distance it had left, then the reference closes that offset as offset * u^2, u = distance to the end over the
    // latched distance, so it arrives on the end point with no slope (along the end heading). without it the stages
    // pile up on the end point once the 0.3 s horizon reaches it, an inch or two out while braking, too late for a
    // tank drive to close an offset. latched once, not each tick: measured each tick the blend restarts at wherever the
    // robot is, so an offset that grows inside the window (cutting a curve into the end) shows the MPC no error
    const double sEnd = samples.back().s;
    const double sLeft = sEnd - robotS;
    if (!m_endLatched && MPC_END_APPROACH_IN > 0.0 && sLeft > 1e-3 && sLeft <= MPC_END_APPROACH_IN) {
        // robot's offset right of the path, perpendicular to the direction of travel
        const InterpSample here = path.sampleAtArcLength(robotS);
        const double offset = (currentPose.x - here.x) * std::cos(here.theta) - (currentPose.y - here.y) * std::sin(here.theta);
        // the blend's steepest slope is 2 * offset / sLeft at the robot, cap it at MPC_END_APPROACH_MAX_DEG
        const double maxOffset = std::tan(MPC_END_APPROACH_MAX_DEG * PI / 180.0) * sLeft / 2.0;
        m_endOffset = std::clamp(offset, -maxOffset, maxOffset);
        m_endEntryLeft = sLeft;
        m_endLatched = true;
    }
    const bool endApproach = m_endLatched;
    const double endOffset = m_endOffset;

    //prev stages unrawped ref theta
    double prev_theta = 0.0;
    bool have_prev = false;

    ZRef z;

    //gen F+1 reference stages
    for (std::size_t i = 0; i <= F; ++i) {
        // arc length the plan reaches i ticks ahead of the clock
        const double s = m_profile.sAt(m_tau + static_cast<double>(i) * h);
        // path pose at that arc length
        InterpSample ref = path.sampleAtArcLength(s);
        // end approach: shift the stage right of the path by the blend and turn it along the blend's slope
        double blendTurn = 0.0;
        if (endApproach) {
            const double u = std::clamp((sEnd - s) / m_endEntryLeft, 0.0, 1.0);
            const double offset = endOffset * u * u;
            ref.x += offset * std::cos(ref.theta);
            ref.y -= offset * std::sin(ref.theta);
            // d(offset)/ds, more right as it goes turns the direction of travel clockwise (positive)
            blendTurn = std::atan(-2.0 * endOffset * u / m_endEntryLeft);
        }
        double ref_theta = headingAt(ref);
        if (mode == HeadingMode::TANGENT) {
            ref_theta = utils::wrapAngle(ref_theta + blendTurn);
        }
        if (!have_prev) {
            //first stage: unrwap rel to robot's actual heading so MPC sees small heading error
            ref_theta = currentPose.theta + utils::wrapAngle(ref_theta - currentPose.theta);
        }
        else {
            //subsequent stages: rate-limit heading change to the feasible turn-rate
            double dth = utils::wrapAngle(ref_theta - prev_theta);
            //max heading change per step
            double dth_max = W_REF_MAX * h;
            dth = std::clamp(dth, -dth_max, dth_max);
            ref_theta = prev_theta + dth;
        }
        prev_theta = ref_theta;
        have_prev = true;

        //write stage i ref
        z(i * r_states + 0) = ref.x;
        z(i * r_states + 1) = ref.y;
        z(i * r_states + 2) = ref_theta;
    }
    return z;
}

//explicit instantiation for every drive (must match MPCController)
template class MPCReference<kinematics::DiffDrive, MPC_PREDICTION_HORIZON>;
template class MPCReference<kinematics::XDrive, MPC_PREDICTION_HORIZON>;
template class MPCReference<kinematics::HDrive, MPC_PREDICTION_HORIZON>;
