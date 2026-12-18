#include "localization/ekf/log/ekfConsistency.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <optional>
#include <tuple>

#include "config/constants/ekfConstants.hpp"
#include "utils/mathHelpers.hpp"

namespace {

/**
 * @brief Value z with P(Z <= z) = p for a standard normal Z.
 *
 * @param p Probability, between 0 and 1.
 * @return double The quantile.
 */
double normalQuantile(double p) {
    // a range every probability's quantile falls in
    double lo = -10.0;
    double hi = 10.0;

    // halve the range until lo and hi meet
    for (int i = 0; i < 200; ++i) {
        const double mid = 0.5 * (lo + hi);

        // if the normal CDF at mid is below p the quantile is above mid
        if (0.5 * std::erfc(-mid / std::sqrt(2.0)) < p) {
            lo = mid;
        }
        else {
            hi = mid;
        }
    }

    return 0.5 * (lo + hi);
}

/**
 * @brief Value x with P(X <= x) = p for X ~ χ²(k), from the Wilson-Hilferty approximation.
 *
 * @param p Probability, between 0 and 1.
 * @param k Degrees of freedom.
 * @return double The quantile, 0 if k is 0.
 */
double chiSquareQuantile(double p, double k) {
    // if there are no degrees of freedom return 0
    if (k <= 0.0) {
        return 0.0;
    }

    // Wilson-Hilferty: (X / k)^(1/3) is about normal with mean 1 - a and variance a
    const double a = 2.0 / (9.0 * k);
    const double cubeRoot = 1.0 - a + normalQuantile(p) * std::sqrt(a);

    // cube it back to X, at least 0
    return std::max(0.0, k * cubeRoot * cubeRoot * cubeRoot);
}

/**
 * @brief True pose at a time, interpolated between the two truth rows around it.
 *
 * @param truth truth.csv rows sorted by time.
 * @param tUs Time to interpolate to (us).
 * @return std::optional<Pose> The pose, theta interpolated the short way, nothing if tUs is outside the rows.
 */
std::optional<Pose> truthAt(const std::vector<TruthRecord>& truth, int64_t tUs) {
    // if there's no truth at this time return nothing
    if (truth.empty() || tUs < truth.front().tUs || tUs > truth.back().tUs) {
        return std::nullopt;
    }

    // first row at or after tUs
    const auto after = std::partition_point(truth.begin(), truth.end(), [&](const TruthRecord& r) {
        return r.tUs < tUs;
    });

    // if a row is exactly at tUs return its pose
    if (after->tUs == tUs) {
        return after->pose;
    }

    // fraction of the way from the row before to the row after
    const auto before = std::prev(after);
    const double alpha = static_cast<double>(tUs - before->tUs) / static_cast<double>(after->tUs - before->tUs);

    // x and y in a straight line, theta the short way around
    const Pose& a = before->pose;
    const Pose& b = after->pose;
    return Pose{a.x + alpha * (b.x - a.x), a.y + alpha * (b.y - a.y),
                utils::wrapAngle(a.theta + alpha * utils::wrapAngle(b.theta - a.theta))};
}

/**
 * @brief NEES of one main_ekf_ pose against the true pose.
 *
 * @param pose main_ekf_'s pose and covariance.
 * @param truth True pose at the same time.
 * @return std::optional<double> eᵀ P⁻¹ e with theta wrapped, nothing if P isn't invertible.
 */
std::optional<double> neesOf(const StampedPose& pose, const Pose& truth) {
    // error against the true pose, heading wrapped
    const Eigen::Vector3d e(pose.pose.x - truth.x, pose.pose.y - truth.y, utils::wrapAngle(pose.pose.theta - truth.theta));

    // if P isn't positive definite return nothing
    const Eigen::LDLT<Eigen::Matrix3d> ldlt = pose.cov.ldlt();
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive() || ldlt.vectorD().minCoeff() <= 0.0) {
        return std::nullopt;
    }

    // eᵀ P⁻¹ e
    return e.dot(ldlt.solve(e));
}

/**
 * @brief Verdict for a mean against its consistency bounds.
 *
 * @param mean Mean NIS or NEES.
 * @param lo Lower bound.
 * @param hi Upper bound.
 * @return const char* "overconfident" above hi, "underconfident" below lo, otherwise "consistent".
 */
const char* verdict(double mean, double lo, double hi) {
    // above the bounds is overconfident, below is underconfident
    if (mean > hi) {
        return "overconfident";
    }
    if (mean < lo) {
        return "underconfident";
    }
    return "consistent";
}

/**
 * @brief Name of a measurement source for the report.
 *
 * @param source Source.
 * @return const char* Lowercase name, such as "icp".
 */
const char* sourceName(MeasurementSource source) {
    // lowercase name of each source
    switch (source) {
        case MeasurementSource::ICP:
            return "icp";
    }
    return "unknown";
}

}

std::pair<double, double> chiSquareMeanBounds(std::size_t n, int dof, double confidence) {
    // if there are no values return no bounds
    if (n == 0) {
        return {0.0, 0.0};
    }

    // the sum of n values is χ²(n * dof)
    const double nD = static_cast<double>(n);
    const double k = nD * dof;

    // cut (1 - confidence) / 2 off each end, divided by n for the mean
    const double tail = (1.0 - confidence) / 2.0;
    const double lo = chiSquareQuantile(tail, k) / nD;
    const double hi = chiSquareQuantile(1.0 - tail, k) / nD;

    return {lo, hi};
}

ConsistencyReport checkConsistency(const EkfLog& log) {
    ConsistencyReport report;

    // add up each source's NIS, too-old measurements have none
    std::array<double, MEASUREMENT_SOURCE_COUNT> nisSum{};
    for (const UpdateRecord& record : log.updates) {
        if (record.tooOld) {
            continue;
        }

        const std::size_t s = static_cast<std::size_t>(record.measurement.source);
        nisSum[s] += record.result.nis;
        ++report.nis[s].count;
        if (record.result.accepted) {
            ++report.nis[s].accepted;
        }
    }

    // mean and bounds for each source that had a measurement
    for (std::size_t s = 0; s < MEASUREMENT_SOURCE_COUNT; ++s) {
        NisStats& stats = report.nis[s];
        if (stats.count == 0) {
            continue;
        }

        stats.mean = nisSum[s] / static_cast<double>(stats.count);
        std::tie(stats.lo, stats.hi) = chiSquareMeanBounds(stats.count, EKF_POSE_DOF, EKF_CONSISTENCY_CONFIDENCE);
    }

    // if there's no truth return without NEES
    if (log.truth.empty()) {
        return report;
    }

    // add up NEES over the main rows with a true pose and a usable P
    double neesSum = 0.0;
    NeesStats nees;
    for (const StampedPose& row : log.main) {
        const std::optional<Pose> truth = truthAt(log.truth, row.tUs);
        if (!truth) {
            continue;
        }

        const std::optional<double> e = neesOf(row, *truth);
        if (!e) {
            continue;
        }

        neesSum += *e;
        ++nees.count;
    }

    // if any row had NEES set its mean and bounds
    if (nees.count > 0) {
        nees.mean = neesSum / static_cast<double>(nees.count);
        std::tie(nees.lo, nees.hi) = chiSquareMeanBounds(nees.count, EKF_POSE_DOF, EKF_CONSISTENCY_CONFIDENCE);
        report.nees = nees;
    }

    return report;
}

bool printConsistencyReport(const ConsistencyReport& report, std::FILE* out) {
    // false once any line fails to write
    bool ok = true;

    // one line per source with its count, mean, bounds and verdict
    for (std::size_t s = 0; s < MEASUREMENT_SOURCE_COUNT; ++s) {
        const NisStats& stats = report.nis[s];
        const char* name = sourceName(static_cast<MeasurementSource>(s));

        // if a source had no measurements write only its count
        if (stats.count == 0) {
            ok = std::fprintf(out, "%s: n=0\n", name) >= 0 && ok;
            continue;
        }

        ok = std::fprintf(out, "%s: n=%zu accepted=%zu mean=%.3f bounds=[%.3f, %.3f] %s\n", name, stats.count,
                          stats.accepted, stats.mean, stats.lo, stats.hi, verdict(stats.mean, stats.lo, stats.hi)) >= 0 &&
             ok;
    }

    // NEES the same way, or say there was no truth
    if (report.nees) {
        const NeesStats& nees = *report.nees;
        ok = std::fprintf(out, "nees: n=%zu mean=%.3f bounds=[%.3f, %.3f] %s\n", nees.count, nees.mean, nees.lo,
                          nees.hi, verdict(nees.mean, nees.lo, nees.hi)) >= 0 &&
             ok;
    }
    else {
        ok = std::fprintf(out, "nees: no truth\n") >= 0 && ok;
    }

    return ok;
}

bool writeConsistencyReport(const ConsistencyReport& report, const std::string& path) {
    // if the file can't be opened return false
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (f == nullptr) {
        return false;
    }

    // print into the file, then false if a line or the close fails to write
    const bool printed = printConsistencyReport(report, f);
    return std::fclose(f) == 0 && printed;
}

bool writeNeesCsv(const EkfLog& log, const std::string& path) {
    // if the file can't be opened return false
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (f == nullptr) {
        return false;
    }

    // header row, the plot takes its column titles from it
    bool ok = std::fprintf(f, "tUs,nees\n") >= 0;

    // one row per main row with a true pose and a usable P, the same rows checkConsistency() averages
    for (const StampedPose& row : log.main) {
        const std::optional<Pose> truth = truthAt(log.truth, row.tUs);
        if (!truth) {
            continue;
        }

        const std::optional<double> nees = neesOf(row, *truth);
        if (!nees) {
            continue;
        }

        ok = std::fprintf(f, "%lld,%.6g\n", static_cast<long long>(row.tUs), *nees) >= 0 && ok;
    }

    // false if a row or the close fails to write
    return std::fclose(f) == 0 && ok;
}
