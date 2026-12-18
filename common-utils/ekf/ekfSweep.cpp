// main_ekf_ noise sweep over logged runs, runs on a laptop.
//
//   ekf_sweep <logDir> [<logDir> ...]
//
// Replays each run folder with a grid of FullEkfNoise settings and prints the NIS (and NEES for
// simulated runs) per setting, so FULL_EKF_Q_EXTRA_* can be picked where the filter is consistent
// (#193). Use the fwd_rev_stop_go tuning runs and full autons.
//
// Only FULL_EKF_Q_EXTRA_* are swept. The ICP floor (FULL_EKF_ICP_MIN_*) and odom_ekf_'s
// ODOM_EKF_ACCEL_SIGMA and ODOM_EKF_ANG_ACCEL_SIGMA are read straight from ekfConstants.hpp and
// odomConstants.hpp, sweep them by editing those and running again.
//
// Robot runs are judged by the NIS of ICP (LiDAR) updates and need them in the log. The robot's
// main.cpp feeds LiDAR into main_ekf_, so a run logged with the LiDAR on gives a result. Simulated
// runs with truth are also judged by NEES.

#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "config/constants/ekfConstants.hpp"
#include "localization/ekf/log/ekfConsistency.hpp"
#include "localization/ekf/log/ekfLogReader.hpp"
#include "localization/ekf/log/ekfReplay.hpp"

namespace {

/// @brief scales tried on each FULL_EKF_Q_EXTRA_* sigma
constexpr double SWEEP_SCALES[] = {0.25, 0.5, 1.0, 2.0, 4.0};

/**
 * @brief One grid point: the scales on the ekfConstants.hpp sigmas and the noise they make.
 */
struct GridPoint {
    double xyScale = 1.0; ///< scale on FULL_EKF_Q_EXTRA_XY_SIGMA
    double thetaScale = 1.0; ///< scale on FULL_EKF_Q_EXTRA_THETA_SIGMA
    FullEkfNoise noise; ///< main_ekf_ settings with those scales
};

/**
 * @brief The FullEkfNoise settings to try.
 *
 * @return std::vector<GridPoint> Every pair of SWEEP_SCALES on the xy and theta sigmas.
 */
std::vector<GridPoint> noiseGrid() {
    std::vector<GridPoint> grid;
    for (const double xy : SWEEP_SCALES) {
        for (const double th : SWEEP_SCALES) {
            GridPoint p;
            p.xyScale = xy;
            p.thetaScale = th;
            const double xySigma = FULL_EKF_Q_EXTRA_XY_SIGMA * xy;
            const double thSigma = FULL_EKF_Q_EXTRA_THETA_SIGMA * th;
            p.noise.qExtra = Eigen::Vector3d(xySigma * xySigma, xySigma * xySigma, thSigma * thSigma).asDiagonal();
            grid.push_back(p);
        }
    }
    return grid;
}

/**
 * @brief Pooled mean of many runs' means and its bounds for a consistent filter.
 */
struct Pooled {
    std::size_t count = 0; ///< values over every run
    double sum = 0.0; ///< sum of the values
    double mean = 0.0; ///< sum / count
    double lo = 0.0; ///< lower bound on the mean for a consistent filter
    double hi = 0.0; ///< upper bound on the mean for a consistent filter

    /**
     * @brief Adds one run's mean over count values.
     *
     * @param n Values in the run.
     * @param runMean Mean of those values.
     */
    void add(std::size_t n, double runMean) {
        count += n;
        sum += runMean * static_cast<double>(n);
    }

    /**
     * @brief Works out the mean and bounds after every run is added.
     */
    void finish() {
        if (count == 0) {
            return;
        }
        mean = sum / static_cast<double>(count);
        const std::pair<double, double> bounds = chiSquareMeanBounds(count, EKF_POSE_DOF, EKF_CONSISTENCY_CONFIDENCE);
        lo = bounds.first;
        hi = bounds.second;
    }

    /**
     * @brief Word for where the mean falls against the bounds.
     *
     * @return const char* "-" with no values, otherwise "ok", "over" or "under".
     */
    const char* verdict() const {
        if (count == 0) {
            return "-";
        }
        if (mean > hi) {
            return "over";
        }
        return mean < lo ? "under" : "ok";
    }
};

}

int main(int argc, char** argv) {
    // need at least one log folder
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <logDir> [<logDir> ...]\n", argv[0]);
        return 2;
    }

    // read every run folder, if one can't be read say which and return 1
    std::vector<EkfLog> logs;
    for (int i = 1; i < argc; ++i) {
        std::optional<EkfLog> log = readEkfLog(argv[i]);
        if (!log) {
            std::fprintf(stderr, "couldn't read an EKF log from %s\n", argv[i]);
            return 1;
        }
        logs.push_back(std::move(*log));
    }

    const std::vector<GridPoint> grid = noiseGrid();
    std::printf("%zu logs, %zu grid points, xy sigma %.4g in and theta sigma %.4g rad per predict at scale 1\n"
                "mean NIS (ICP) and NEES (sim runs) should be near %d, over = overconfident\n\n",
                logs.size(), grid.size(), FULL_EKF_Q_EXTRA_XY_SIGMA, FULL_EKF_Q_EXTRA_THETA_SIGMA, EKF_POSE_DOF);
    std::printf("  %8s %8s %8s %10s %6s %8s %10s %6s\n", "xy x", "theta x", "ICP n", "ICP NIS", "", "NEES n", "NEES", "");

    // replay every log at every grid point and pool the NIS and NEES over the logs
    std::size_t best = grid.size();
    double bestMiss = INFINITY;
    bool anyJudged = false;
    for (std::size_t g = 0; g < grid.size(); ++g) {
        EkfReplay replay(grid[g].noise);
        Pooled nis;
        Pooled nees;
        for (const EkfLog& log : logs) {
            const ConsistencyReport report = checkConsistency(replay.run(log).out);
            const NisStats& icp = report.nis[static_cast<std::size_t>(MeasurementSource::ICP)];
            nis.add(icp.count, icp.mean);
            if (report.nees) {
                nees.add(report.nees->count, report.nees->mean);
            }
        }
        nis.finish();
        nees.finish();
        std::printf("  %8.2f %8.2f %8zu %10.3f %6s %8zu %10.3f %6s\n", grid[g].xyScale, grid[g].thetaScale, nis.count,
                    nis.mean, nis.verdict(), nees.count, nees.mean, nees.verdict());

        // best: no overconfident pool, then the mean closest to EKF_POSE_DOF, NEES when there is truth
        const Pooled& judge = nees.count > 0 ? nees : nis;
        const bool over = (nis.count > 0 && nis.mean > nis.hi) || (nees.count > 0 && nees.mean > nees.hi);
        const double miss = std::abs(judge.mean - EKF_POSE_DOF);
        anyJudged = anyJudged || judge.count > 0;
        if (judge.count > 0 && !over && miss < bestMiss) {
            bestMiss = miss;
            best = g;
        }
    }

    // if the logs have no ICP updates and no truth say the LiDAR pipeline is missing
    if (!anyJudged) {
        std::printf("\nthe logs have no LiDAR (ICP) updates and no truth, nothing to judge the sweep by\n"
                    "this needs the LiDAR pipeline wired into the robot's main.cpp, or simulated runs with truth.csv\n");
        return 0;
    }

    // if no point was consistent enough say so
    if (best == grid.size()) {
        std::printf("\nevery grid point has an overconfident source\n");
        return 0;
    }
    std::printf("\nbest: xy x%.2f theta x%.2f\n", grid[best].xyScale, grid[best].thetaScale);
    std::printf("  FULL_EKF_Q_EXTRA_XY_SIGMA            %.6g (now %.6g) in\n", FULL_EKF_Q_EXTRA_XY_SIGMA * grid[best].xyScale,
                FULL_EKF_Q_EXTRA_XY_SIGMA);
    std::printf("  FULL_EKF_Q_EXTRA_THETA_SIGMA         %.6g (now %.6g) rad\n",
                FULL_EKF_Q_EXTRA_THETA_SIGMA * grid[best].thetaScale, FULL_EKF_Q_EXTRA_THETA_SIGMA);
    std::printf("  if the best point is on the edge of the grid, set it in ekfConstants.hpp and run again\n");
    return 0;
}
