#include "motion/control/velocityProfile.hpp"

#include "utils/mathHelpers.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

template<class Drive>
VelocityProfile<Drive>::VelocityProfile(const Limits& limits)
    : m_limits(limits),
      m_G(Drive::G(limits.geom)) {
    // top speed each group plans for, 90% of its 12 V steady state (rad/s)
    for (std::size_t i = 0; i < N; ++i) {
        m_wheelMax[i] = 0.9 * 12.0 * m_limits.b[i] / m_limits.a[i];
    }
}

template<class Drive>
void VelocityProfile<Drive>::build(const ALS_Path& path, bool reverse, HeadingMode mode, double holdTheta, double vStart) {
    const std::vector<Sample>& samples = path.getSamples();

    // if there are no samples, clear the points and caps and return so valid() reports false
    if (samples.empty()) {
        m_pts.clear();
        m_cap.clear();
        return;
    }

    const std::size_t n = samples.size();
    m_pts.assign(n, ProfilePoint{});
    m_cap.assign(n, 0.0);

    // start every point at its cap
    for (std::size_t i = 0; i < n; ++i) {
        m_pts[i].s = samples[i].s;
        m_cap[i] = capAt(samples[i], reverse, mode, holdTheta);
        m_pts[i].v = m_cap[i];
    }

    // backward pass: stopped at the end, and slow enough everywhere to brake for what's ahead
    m_pts[n - 1].v = 0.0;
    for (std::size_t i = n - 1; i-- > 0;) {
        const double ds = m_pts[i + 1].s - m_pts[i].s;
        m_pts[i].v = std::min(m_pts[i].v, std::sqrt(m_pts[i + 1].v * m_pts[i + 1].v + 2.0 * m_limits.a_max * ds));
    }

    // forward pass: start at the robot's speed and accelerate no faster than the motors allow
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
    // TODO: find the sample at s, set its v, re-run the forward pass from there over m_cap and the backward result
    // TODO: re-stamp times from that sample on, keeping t at s the same
    (void)s;
    (void)v;
}

template<class Drive>
bool VelocityProfile<Drive>::valid() const {
    return !m_pts.empty();
}

template<class Drive>
double VelocityProfile<Drive>::duration() const {
    // TODO: last point's t, 0 if empty
    return 0.0;
}

template<class Drive>
double VelocityProfile<Drive>::sAt(double t) const {
    // TODO: binary search t, interpolate s between the two points (constant accel between them)
    (void)t;
    return 0.0;
}

template<class Drive>
double VelocityProfile<Drive>::vAt(double t) const {
    // TODO: binary search t, interpolate v
    (void)t;
    return 0.0;
}

template<class Drive>
double VelocityProfile<Drive>::timeAtS(double s) const {
    // TODO: binary search s, interpolate t
    (void)s;
    return 0.0;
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
