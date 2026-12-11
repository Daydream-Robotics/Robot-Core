// lidar_bench: works out LiDAR constants from runs recorded with lidar_record. Runs on the desktop or the Nano.
//
//   lidar_bench <subcommand> [--flags] <runDir>...
//
// See README.md for what to record for each subcommand.

#include <cstdio>
#include <cstring>

#include "benchCommon.hpp"

namespace {

/**
 * @brief Prints the subcommands.
 *
 * @param program argv[0].
 */
void usage(const char* program) {
    std::fprintf(stderr,
                 "usage: %s <subcommand> [--flags] <runDir>...\n"
                 "  health    sweep rate, jitter, returns per sweep, link errors\n"
                 "  range     range bias and noise against a wall at a taped distance\n"
                 "  bearing   the sensor's bearing zero against a wall at a known bearing\n"
                 "  icp       ICP against the field map from taped poses: error, covariance, gates\n"
                 "  converge  which wrong starting guesses ICP still pulls in from\n"
                 "  timing    time per frame for voxel, ICP, heading check, wide retry, seed search\n"
                 "  voxel     ICP error and time over a grid of voxel settings\n"
                 "  mount     a sensor's mount x, y and psi from runs taped at robot poses\n"
                 "  cross     whether both sensors put the robot in the same place at the same taped pose\n"
                 "  height    which map slice the scans fit best, for the scan height and tilt\n"
                 "  mask      bearing masks, footprint and min range from runs with the robot in open space\n"
                 "  view      one run's sweeps, map and ICP fits as JSON, for the UI\n",
                 program);
}

}

int main(int argc, char** argv) {
    // need a subcommand
    if (argc < 2) {
        usage(argv[0]);
        return 2;
    }

    const char* cmd = argv[1];
    const Options opts = parseOptions(argc, argv, 2);

    // run the subcommand
    if (std::strcmp(cmd, "health") == 0) {
        return cmdHealth(opts);
    }
    if (std::strcmp(cmd, "range") == 0) {
        return cmdRange(opts);
    }
    if (std::strcmp(cmd, "bearing") == 0) {
        return cmdBearing(opts);
    }
    if (std::strcmp(cmd, "icp") == 0) {
        return cmdIcp(opts);
    }
    if (std::strcmp(cmd, "converge") == 0) {
        return cmdConverge(opts);
    }
    if (std::strcmp(cmd, "timing") == 0) {
        return cmdTiming(opts);
    }
    if (std::strcmp(cmd, "voxel") == 0) {
        return cmdVoxel(opts);
    }
    if (std::strcmp(cmd, "mount") == 0) {
        return cmdMount(opts);
    }
    if (std::strcmp(cmd, "cross") == 0) {
        return cmdCross(opts);
    }
    if (std::strcmp(cmd, "height") == 0) {
        return cmdHeight(opts);
    }
    if (std::strcmp(cmd, "mask") == 0) {
        return cmdMask(opts);
    }
    if (std::strcmp(cmd, "view") == 0) {
        return cmdView(opts);
    }

    usage(argv[0]);
    return 2;
}
