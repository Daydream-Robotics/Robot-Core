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
 * @brief One subcommand.
 */
struct Command {
    const char* name; ///< what to type
    int (*run)(const Options&); ///< runs it
    const char* help; ///< one line for the usage
};

const Command COMMANDS[] = {
    {"which", cmdWhich, "which run's sensor had an object held close to it, to tell the sensors apart"},
    {"health", cmdHealth, "sweep rate, jitter, returns per sweep, link errors"},
    {"range", cmdRange, "range bias and noise against a wall at a taped distance"},
    {"bearing", cmdBearing, "the sensor's bearing zero against a wall at a known bearing"},
    {"icp", cmdIcp, "ICP against the field map from taped poses: error, covariance, gates"},
    {"converge", cmdConverge, "which wrong starting guesses ICP still pulls in from"},
    {"timing", cmdTiming, "time per frame for voxel, ICP, heading check, wide retry, seed search"},
    {"voxel", cmdVoxel, "ICP error and time over a grid of voxel settings"},
    {"mount", cmdMount, "a sensor's mount x, y and psi from runs taped at robot poses"},
    {"spin", cmdSpin, "a sensor's mount x, y and psi from a step-turn spin with an EKF log, no tape"},
    {"cross", cmdCross, "whether both sensors put the robot in the same place at the same taped pose"},
    {"height", cmdHeight, "which map slice the scans fit best, for the scan height and tilt"},
    {"mask", cmdMask, "bearing masks, footprint and min range from runs with the robot in open space"},
    {"latency", cmdLatency, "the LiDAR's time offset against odometry, from a spin in place with an EKF log"},
    {"replay", cmdReplay, "a drive's sweeps and EKF log through the robot's LidarPipeline"},
    {"view", cmdView, "one run's sweeps, map and ICP fits as JSON, for the UI"},
};

}

int main(int argc, char** argv) {
    for (const Command& c : COMMANDS) {
        if (argc >= 2 && std::strcmp(argv[1], c.name) == 0) {
            return c.run(parseOptions(argc, argv, 2));
        }
    }

    // if the subcommand is missing or unknown print the list
    std::fprintf(stderr, "usage: %s <subcommand> [--flags] <runDir>...\n", argv[0]);
    for (const Command& c : COMMANDS) {
        std::fprintf(stderr, "  %-9s %s\n", c.name, c.help);
    }
    return 2;
}
