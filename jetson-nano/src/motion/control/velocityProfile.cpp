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
    // TODO: one ProfilePoint per sample, s from samples[i].s
    // TODO: m_cap[i] = capAt(samples[i], ...)
    // TODO: backward pass from the end at 0: v[i] = min(cap[i], sqrt(v[i+1]^2 + 2 a_max ds))
    // TODO: forward pass from vStart: v[i] = min(v[i], sqrt(v[i-1]^2 + 2 accelAt(v[i-1]) ds))
    // TODO: timestamps: t[i+1] = t[i] + 2 ds / (v[i] + v[i+1]), guard v = 0 at the ends
    (void)path;
    (void)reverse;
    (void)mode;
    (void)holdTheta;
    (void)vStart;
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
        // group doesn't move for this motion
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
    // TODO: per group, wheel accel left at 12 V is b*12 - a*omega(v), divided by that group's per_v
    // TODO: min over groups, then min with a_max
    (void)v;
    return m_limits.a_max;
}

//explicit instantiation for every drive (must match MPCController)
template class VelocityProfile<kinematics::DiffDrive>;
template class VelocityProfile<kinematics::XDrive>;
template class VelocityProfile<kinematics::HDrive>;
