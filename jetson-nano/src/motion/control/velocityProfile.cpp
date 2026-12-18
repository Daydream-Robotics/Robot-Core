#include "motion/control/velocityProfile.hpp"

#include "utils/mathHelpers.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

template<class Drive>
VelocityProfile<Drive>::VelocityProfile(const Limits& limits)
    : m_limits(limits),
      m_G(Drive::G(limits.geom)) {
    // top speed each group plans for (rad/s): a tank drive's is MPC_REF_WHEEL_FRAC of the top speed measured on the
    // ground at 12 V, other drives have none measured so theirs is 90% of each group's 12 V steady state
    for (std::size_t i = 0; i < N; ++i) {
        if constexpr (!Drive::HOLONOMIC) {
            m_wheelMax[i] = MPC_REF_WHEEL_FRAC * MPC_REF_WHEEL_TOP_RAD_S;
        }
        else {
            m_wheelMax[i] = 0.9 * 12.0 * m_limits.b[i] / m_limits.a[i];
        }
    }
}

template<class Drive>
void VelocityProfile<Drive>::build(const ALS_Path& path, bool reverse, HeadingMode mode, double holdTheta, double vStart) {
    const std::vector<Sample>& samples = path.getSamples();

    // if there are no samples, clear the points and speed limits and return so valid() reports false
    if (samples.empty()) {
        m_pts.clear();
        m_vMax.clear();
        return;
    }

    const std::size_t n = samples.size();
    m_pts.assign(n, ProfilePoint{});
    m_vMax.assign(n, 0.0);

    // start every point at its cap
    for (std::size_t i = 0; i < n; ++i) {
        m_pts[i].s = samples[i].s;
        m_vMax[i] = capAt(samples[i], reverse, mode, holdTheta);
        m_pts[i].v = m_vMax[i];
    }

    // backward pass: stopped at the end, and slow enough everywhere to brake for what's ahead
    m_pts[n - 1].v = 0.0;
    for (std::size_t i = n - 1; i-- > 0;) {
        const double ds = m_pts[i + 1].s - m_pts[i].s;
        m_pts[i].v = std::min(m_pts[i].v, std::sqrt(m_pts[i + 1].v * m_pts[i + 1].v + 2.0 * m_limits.a_max * ds));
    }

    // fastest allowed at each point after the braking pass
    for (std::size_t i = 0; i < n; ++i) {
        m_vMax[i] = m_pts[i].v;
    }

    // forward pass: start at vStart, at most the braking limit, and accelerate no faster than the motors allow
    m_pts[0].v = std::min(m_pts[0].v, vStart);
    for (std::size_t i = 1; i < n; ++i) {
        const double ds = m_pts[i].s - m_pts[i - 1].s;
        const double vPrev = m_pts[i - 1].v;
        m_pts[i].v = std::min(m_pts[i].v, std::sqrt(vPrev * vPrev + 2.0 * accelAt(vPrev) * ds));
    }

    // timestamps: time to each point is distance over the average speed
    m_pts[0].t = 0.0;
    for (std::size_t i = 1; i < n; ++i) {
        const double ds = m_pts[i].s - m_pts[i - 1].s;
        // average speed, at least 1e-3
        const double vAvg = std::max(1e-3, (m_pts[i - 1].v + m_pts[i].v) / 2.0);
        m_pts[i].t = m_pts[i - 1].t + ds / vAvg;
    }
}

template<class Drive>
void VelocityProfile<Drive>::replanFrom(double s, double v) {
    // if nothing is planned, return
    if (m_pts.empty()) {
        return;
    }

    // the point at or before s
    const std::size_t k = utils::findInterval(m_pts, s, [](const ProfilePoint& p) { return p.s; });
    const std::size_t n = m_pts.size();

    // start at the robot's speed, at most the braking limit there
    m_pts[k].v = std::min(v, m_vMax[k]);

    // speed-up pass from k: what the robot can reach from the point before, at most the braking limit
    for (std::size_t i = k + 1; i < n; ++i) {
        const double ds = m_pts[i].s - m_pts[i - 1].s;
        const double vPrev = m_pts[i - 1].v;
        // fastest the robot can be here, accelerating from vPrev over ds
        const double reachable = std::sqrt(vPrev * vPrev + 2.0 * accelAt(vPrev) * ds);
        m_pts[i].v = std::min(m_vMax[i], reachable);
    }

    // re-stamp the times after k with the new speeds, k keeps its time
    for (std::size_t i = k + 1; i < n; ++i) {
        const double ds = m_pts[i].s - m_pts[i - 1].s;
        // average speed, at least 1e-3
        const double vAvg = std::max(1e-3, (m_pts[i - 1].v + m_pts[i].v) / 2.0);
        m_pts[i].t = m_pts[i - 1].t + ds / vAvg;
    }
}

template<class Drive>
bool VelocityProfile<Drive>::valid() const {
    return !m_pts.empty();
}

template<class Drive>
double VelocityProfile<Drive>::duration() const {
    // if nothing is planned return 0
    if (m_pts.empty()) {
        return 0.0;
    }
    // time stamp of the last point
    return m_pts.back().t;
}

template<class Drive>
double VelocityProfile<Drive>::sAt(double t) const {
    return pointAt(t).s;
}

template<class Drive>
double VelocityProfile<Drive>::vAt(double t) const {
    return pointAt(t).v;
}

template<class Drive>
ProfilePoint VelocityProfile<Drive>::pointAt(double t) const {
    // if nothing is planned, return all zeros
    if (m_pts.empty()) {
        return ProfilePoint{};
    }

    // if t is before the start or past the end, return the first or last point
    if (t <= m_pts.front().t) {
        return m_pts.front();
    }
    if (t >= m_pts.back().t) {
        return m_pts.back();
    }

    // the two points around t
    const std::size_t i = utils::findInterval(m_pts, t, [](const ProfilePoint& p) { return p.t; });
    const ProfilePoint& a = m_pts[i];
    const ProfilePoint& b = m_pts[i + 1];

    // time since a, and the constant accel from a to b
    const double dt = t - a.t;
    const double acc = (b.v - a.v) / std::max(b.t - a.t, 1e-9);

    // arc length and speed at t, arc length at most b's
    ProfilePoint p;
    p.t = t;
    p.v = a.v + acc * dt;
    p.s = std::min(b.s, a.s + a.v * dt + 0.5 * acc * dt * dt);
    return p;
}

template<class Drive>
double VelocityProfile<Drive>::timeAtS(double s) const {
    // if nothing is planned, return 0
    if (m_pts.empty()) {
        return 0.0;
    }

    // if s is before the start or past the end, return the first or last point's time
    if (s <= m_pts.front().s) {
        return m_pts.front().t;
    }
    if (s >= m_pts.back().s) {
        return m_pts.back().t;
    }

    // the two points around s
    const std::size_t i = utils::findInterval(m_pts, s, [](const ProfilePoint& p) { return p.s; });
    const ProfilePoint& a = m_pts[i];
    const ProfilePoint& b = m_pts[i + 1];

    // if the two points are at the same arc length, return a's time
    const double ds = b.s - a.s;
    if (ds < 1e-9) {
        return a.t;
    }

    // how far s is from a to b, 0 to 1
    const double frac = (s - a.s) / ds;
    // speed at s, speed squared changes linearly with distance at constant accel
    const double aSquaredVelocity = a.v * a.v;
    const double vS = std::sqrt(std::max(0.0, aSquaredVelocity + (b.v * b.v - aSquaredVelocity) * frac));
    // average speed from a to s, at least 1e-3
    const double vAvg = std::max(1e-3, (a.v + vS) / 2.0);

    // a's time plus distance over the average speed
    return a.t + (s - a.s) / vAvg;
}

template<class Drive>
double VelocityProfile<Drive>::capAt(const Sample& smp, bool reverse, HeadingMode mode, double holdTheta) const {
    // heading the robot holds at this sample
    double robotHeading = 0.0;
    // heading change per inch of travel (rad/in)
    double kappaH = 0.0;
    if (mode == HeadingMode::HOLD) {
        robotHeading = holdTheta;
        kappaH = 0.0;
    }
    else {
        // TANGENT faces along the path, backwards on a reverse path
        if (!reverse) {
            robotHeading = smp.heading;
        }
        else {
            robotHeading = utils::wrapAngle(smp.heading + M_PI);
        }
        kappaH = std::abs(smp.curvature);
    }

    // direction of travel relative to the robot (rad)
    const double rel = smp.heading - robotHeading;
    // forward and left parts of the travel, body frame
    const double dx = std::cos(rel);
    const double dy = -std::sin(rel);

    // fastest the robot can go here (in/s)
    double cap = std::numeric_limits<double>::infinity();

    // motor limit: no group past its top speed
    for (std::size_t i = 0; i < N; ++i) {
        // group speed per 1 in/s of robot speed, travel plus the outside-wheel turn
        const double perV = std::abs(m_G[i][0] * dx + m_G[i][1] * dy) + std::abs(m_G[i][2]) * kappaH;
        // if this group doesn't move for this motion, skip it
        if (perV < 1e-9) {
            continue;
        }
        cap = std::min(cap, m_wheelMax[i] / perV);
    }

    // grip limit: sideways accel v^2 * curvature under a_lat_max
    const double curv = std::abs(smp.curvature);
    if (curv > 1e-6) {
        cap = std::min(cap, std::sqrt(m_limits.a_lat_max / curv));
    }

    return cap;
}

template<class Drive>
double VelocityProfile<Drive>::accelAt(double v) const {
    // robot accel (in/s^2), at most a_max
    double accel = m_limits.a_max;

    for (std::size_t i = 0; i < N; ++i) {
        // group speed per 1 in/s of driving forward
        const double perV = std::abs(m_G[i][0]);
        // if this group doesn't turn when driving forward, skip it
        if (perV < 1e-9) {
            continue;
        }

        // group speed at robot speed v (rad/s)
        const double omega = v * perV;
        // wheel accel left at 12 V (rad/s^2)
        const double wheelAccel = m_limits.b[i] * 12.0 - m_limits.a[i] * omega;

        // robot accel from this group, at least 0
        accel = std::min(accel, std::max(0.0, wheelAccel) / perV);
    }

    return accel;
}

//explicit instantiation for every drive (must match MPCController)
template class VelocityProfile<kinematics::DiffDrive>;
template class VelocityProfile<kinematics::XDrive>;
template class VelocityProfile<kinematics::HDrive>;
