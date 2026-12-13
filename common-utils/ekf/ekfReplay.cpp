// EKF replay and consistency check, runs on a laptop.
//
//   ekf_replay <logDir> [outDir]
//
// Reads a run folder written by EkfLogger, replays it through OdomInputAdapter -> OdomEkf -> FullEkf,
// prints how far the replayed main_ekf_ is from the logged one, and prints NIS per source and, for
// simulated runs, NEES. With outDir, also writes the replayed streams and report.txt there for the
// plots in common-utils/gnuplot/ekf/.

#include <cstdio>
#include <optional>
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

    // if the folder isn't an EKF log say which and return 1
    const std::optional<EkfLog> log = readEkfLog(logDir);
    if (!log) {
        std::fprintf(stderr, "couldn't read an EKF log from %s\n", logDir.c_str());
        return 1;
    }

    // replay it and print how close it came to the logged main_ekf_
    const ReplayResult replay = EkfReplay{}.run(*log);
    std::printf("replay: %zu main rows compared, max pose diff %.3g, %zu heading misses\n", replay.mainCompared,
                replay.maxPoseDiff, replay.headingMisses);

    // NIS and NEES for the logged run and the replay, printed to the terminal
    const ConsistencyReport logged = checkConsistency(*log);
    const ConsistencyReport replayed = checkConsistency(replay.out);
    std::printf("logged run:\n");
    printConsistencyReport(logged, stdout);
    std::printf("replayed run:\n");
    printConsistencyReport(replayed, stdout);

    // if an output folder was given write the replayed streams and the replay's report there
    if (!outDir.empty()) {
        if (!writeEkfLog(replay.out, outDir) || !writeConsistencyReport(replayed, outDir + "/report.txt")) {
            std::fprintf(stderr, "couldn't write %s, it must not exist yet\n", outDir.c_str());
            return 1;
        }

        // if the run has truth also write the replay's NEES per row for nees.gp
        if (!replay.out.truth.empty() && !writeNeesCsv(replay.out, outDir + "/nees.csv")) {
            std::fprintf(stderr, "couldn't write %s/nees.csv\n", outDir.c_str());
            return 1;
        }
    }

    // if a robot log's replay didn't compare any rows or diverged, return 1
    if (log->truth.empty() && ((replay.mainCompared == 0 && !log->main.empty()) || replay.maxPoseDiff != 0.0)) {
        std::fprintf(stderr, "replay diverged from the robot's filter\n");
        return 1;
    }

    return 0;
}
