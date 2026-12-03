#include "localization/ekf/log/ekfConsistency.hpp"

#include "config/constants.h"

std::pair<double, double> chiSquareMeanBounds(std::size_t n, int dof, double confidence) {
    // TODO(#192): k = n * dof, quantiles of χ²(k) at (1 - confidence) / 2 and (1 + confidence) / 2
    // (Wilson-Hilferty: k * (1 - 2/(9k) + z * sqrt(2/(9k)))^3 is close for k above ~30), divided by n
    (void)n;
    (void)dof;
    (void)confidence;
    return {0.0, 0.0};
}

ConsistencyReport checkConsistency(const EkfLog& log) {
    ConsistencyReport report;
    // TODO(#192): NIS: for every update that isn't tooOld, add result.nis to its source's sum and count accepted
    // TODO(#192): NIS: mean = sum / count, bounds from chiSquareMeanBounds(count, EKF_POSE_DOF, EKF_CONSISTENCY_CONFIDENCE)
    // TODO(#192): NEES: if log.truth isn't empty, for each main row inside the truth's time span interpolate the
    // true pose (theta the short way), e = main - truth with theta wrapped, add eᵀ P⁻¹ e
    // TODO(#192): NEES: mean and bounds the same way as NIS
    (void)log;
    return report;
}

bool writeConsistencyReport(const ConsistencyReport& report, const std::string& path) {
    // TODO(#192): one line per source: name, count, accepted, mean, [lo, hi], verdict, and the same for NEES if present
    (void)report;
    (void)path;
    return false;
}
