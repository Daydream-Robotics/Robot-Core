// EKF replay and consistency check, runs on a laptop.
//
//   ekf_replay <logDir> [outDir]
//
// Reads a run folder written by EkfLogger, replays it through OdomInputAdapter -> OdomEkf -> FullEkf,
// prints how far the replayed main_ekf_ is from the logged one, and prints NIS per source and, for
// simulated runs, NEES. With outDir, also writes the replayed streams and report.txt there for the
// plots in common-utils/gnuplot/ekf/.

#include <cstdio>
#include <string>

#include "localization/ekf/log/ekfConsistency.hpp"
#include "localization/ekf/log/ekfLogReader.hpp"
#include "localization/ekf/log/ekfReplay.hpp"

int main(int argc, char** argv) {
    // need at least the log folder
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <logDir> [outDir]\n", argv[0]);
        return 2;
    }

    const std::string logDir = argv[1];
    const std::string outDir = (argc > 2) ? argv[2] : "";

    // TODO(#192): readEkfLog(logDir), and if it fails print which folder and return 1
    // TODO(#192): EkfReplay{}.run(log), print mainCompared, maxPoseDiff and headingMisses
    // TODO(#192): checkConsistency() on the logged run and on the replay, print both
    // TODO(#192): if outDir is set, writeEkfLog(replay.out, outDir) and writeConsistencyReport(.., outDir + "/report.txt")
    // TODO(#192): return 1 if maxPoseDiff isn't 0 on a robot log, so a script can catch a replay that diverged
    (void)logDir;
    (void)outDir;
    return 0;
}
