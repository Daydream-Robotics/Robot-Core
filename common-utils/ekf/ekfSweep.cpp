// main_ekf_ noise sweep over logged runs, runs on a laptop.
//
//   ekf_sweep <logDir> [<logDir> ...]
//
// Replays each run folder with a grid of FullEkfNoise settings and prints the NIS (and NEES for
// simulated runs) per setting, so FULL_EKF_Q_EXTRA_* and FULL_EKF_ICP_MIN_* can be picked where the
// filter is consistent (#193). Use the fwd_rev_stop_go tuning runs and full autons.

#include <cstdio>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "localization/ekf/log/ekfConsistency.hpp"
#include "localization/ekf/log/ekfLogReader.hpp"
#include "localization/ekf/log/ekfReplay.hpp"

namespace {

/**
 * @brief The FullEkfNoise settings to try.
 *
 * @return std::vector<FullEkfNoise> One per grid point, starting from the constants.h values.
 */
std::vector<FullEkfNoise> noiseGrid() {
    std::vector<FullEkfNoise> grid;

    // TODO(#193): 1. scales such as 0.25, 0.5, 1, 2, 4 on FULL_EKF_Q_EXTRA_XY_SIGMA and FULL_EKF_Q_EXTRA_THETA_SIGMA
    // TODO(#193): 2. the same scales on the ICP floor, FULL_EKF_ICP_MIN_XY_SIGMA and FULL_EKF_ICP_MIN_THETA_SIGMA
    // TODO(#193): 3. odom_ekf_ reads its noise straight from constants.h, add an OdomNoise like FullEkfNoise to sweep ODOM_EKF_ACCEL_SIGMA and ODOM_EKF_ANG_ACCEL_SIGMA
    grid.push_back(FullEkfNoise{});

    return grid;
}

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

    const std::vector<FullEkfNoise> grid = noiseGrid();

    // TODO(#193): 1. for each grid point replay every log with EkfReplay{noise}.run()
    // TODO(#193): 2. checkConsistency() on each replay and add up the NIS per source over the logs
    // TODO(#193): 3. print one line per grid point with its settings, mean NIS per source and the verdicts
    // TODO(#193): 4. mark the grid point closest to EKF_POSE_DOF mean NIS with no overconfident source
    (void)grid;

    return 0;
}
