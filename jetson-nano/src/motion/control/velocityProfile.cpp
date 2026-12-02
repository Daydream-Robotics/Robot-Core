#include "motion/control/velocityProfile.hpp"
#include "utils/mathHelpers.hpp"
#include <algorithm>
#include <cmath>

template<class Drive>
VelocityProfile<Drive>::VelocityProfile(const Limits& limits)
    : m_limits(limits),
      m_G(Drive::G(limits.geom)) {
    // TODO: m_wheelMax[j] = 0.9 * 12 V steady state, same as MPCReference::build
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
    // TODO: heading the robot holds here: TANGENT follows smp.heading (+pi if reverse), HOLD keeps holdTheta
    // TODO: turn per inch: |curvature| for TANGENT, 0 for HOLD
    // TODO: per group: per_v = |G_x dx + G_y dy| + |G_w| kappa_h, cap = min(wheelMax / per_v)
    // TODO: grip: cap = min(cap, sqrt(a_lat_max / |curvature|))
    (void)smp;
    (void)reverse;
    (void)mode;
    (void)holdTheta;
    return 0.0;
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
