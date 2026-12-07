#pragma once

#include <array>
#include <cstddef>
#include <cstdio>
#include <optional>
#include <string>
#include <utility>

#include "localization/ekf/fullEkf.hpp"
#include "localization/ekf/log/ekfLogReader.hpp"

/**
 * @brief NIS summary for one measurement source over a run.
 *
 * Averaged over every gated measurement, accepted or rejected, so the gate doesn't hide an
 * overconfident filter. Too-old measurements have no NIS and are left out.
 */
struct NisStats {
    std::size_t count = 0; ///< gated measurements
    std::size_t accepted = 0; ///< of those, passed the gate
    double mean = 0.0; ///< mean d², about EKF_POSE_DOF if the filter is consistent
    double lo = 0.0; ///< lower bound on the mean for a consistent filter at EKF_CONSISTENCY_CONFIDENCE
    double hi = 0.0; ///< upper bound on the mean for a consistent filter at EKF_CONSISTENCY_CONFIDENCE
};

/**
 * @brief NEES summary of main_ekf_ against ground truth, simulated runs only.
 */
struct NeesStats {
    std::size_t count = 0; ///< main.csv rows with a true pose at their time
    double mean = 0.0; ///< mean eᵀ P⁻¹ e, about EKF_POSE_DOF if the filter is consistent
    double lo = 0.0; ///< lower bound on the mean for a consistent filter
    double hi = 0.0; ///< upper bound on the mean for a consistent filter
};

/**
 * @brief Consistency results for one run.
 */
struct ConsistencyReport {
    std::array<NisStats, MEASUREMENT_SOURCE_COUNT> nis{}; ///< one per MeasurementSource
    std::optional<NeesStats> nees; ///< nothing for robot runs, which have no truth.csv
};

/**
 * @brief Bounds a consistent filter's mean of n χ²(dof) values falls in, at a two-sided confidence.
 *
 * The sum of n values is χ²(n * dof), so the bounds are its quantiles divided by n.
 *
 * @param n Number of values averaged.
 * @param dof Degrees of freedom of each value.
 * @param confidence Two-sided confidence
 * @return std::pair<double, double> Lower and upper bound on the mean, {0, 0} if n is 0.
 */
std::pair<double, double> chiSquareMeanBounds(std::size_t n, int dof, double confidence);

/**
 * @brief NIS per source from update.csv, and NEES from main.csv against truth.csv if it has one.
 *
 * NEES uses e = (x, y, wrapped theta) of main_ekf_ minus the true pose interpolated to the main row's time.
 *
 * @param log Logged or replayed run.
 * @return ConsistencyReport Per-source NIS and, for simulated runs, NEES.
 */
ConsistencyReport checkConsistency(const EkfLog& log);

/**
 * @brief Prints a report as plain text, one line per source and one for NEES, each flagged
 * "consistent", "overconfident" (above hi) or "underconfident" (below lo).
 *
 * @param report Report to print.
 * @param out Open stream to print to, such as stdout. Not closed.
 * @return bool false if a line couldn't be written.
 */
bool printConsistencyReport(const ConsistencyReport& report, std::FILE* out);

/**
 * @brief Writes a report to a file, in the same format as printConsistencyReport().
 *
 * @param report Report to write.
 * @param path File to write.
 * @return bool false if the file couldn't be written.
 */
bool writeConsistencyReport(const ConsistencyReport& report, const std::string& path);

/**
 * @brief Writes nees.csv (tUs,nees), one row per main.csv row with a true pose and a usable P, for
 * common-utils/gnuplot/ekf/nees.gp.
 *
 * @param log Run with truth.csv, the replay's output for the plots next to report.txt.
 * @param path File to write.
 * @return bool false if the file couldn't be written.
 */
bool writeNeesCsv(const EkfLog& log, const std::string& path);
