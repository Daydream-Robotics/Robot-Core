// which: tells the sensors apart from runs recorded with an object held close to one of them, and saves which port
// is sensor A and which is B to sensors.txt in the runs folder

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "benchCommon.hpp"

namespace {

/**
 * @brief The widest run of bearing bins that saw something close in most sweeps.
 */
struct NearCluster {
    double widthDeg = 0.0; ///< how wide it is (deg), 0 if no bin saw anything
    double centerDeg = 0.0; ///< its middle bearing (deg, CW+, 0 forward)
    double rangeIn = 0.0; ///< median range of its returns (in)
};

/**
 * @brief Finds the widest group of next to each other bins with a close return in at least minShare of sweeps.
 *
 * @param run The run.
 * @param minIn Closer returns are left out, the sensor's own mount is usually inside this (in).
 * @param nearIn Farther returns are left out (in).
 * @param binDeg Bin width (deg), rounded so a whole number of bins covers 360 deg.
 * @param minShare A bin counts if it has a close return in at least this share of sweeps.
 * @return NearCluster The widest group, widthDeg 0 if there's none.
 */
NearCluster widestNear(const Run& run, double minIn, double nearIn, double binDeg, double minShare) {
    // bins over the full turn, each counting the sweeps that had a close return in it and those returns' ranges
    const int bins = std::max(1, static_cast<int>(std::lround(360.0 / binDeg)));
    // the bins are equal and cover exactly 360 deg, so a --bin-deg that doesn't divide 360 is rounded to one that does
    const double width = 360.0 / bins;
    std::vector<int> sweepsWith(bins, 0);
    std::vector<std::vector<double>> ranges(bins);

    // for each bin the sweeps that had a close return in it
    for (const SweepRecord& sweep : run.sweeps) {
        std::vector<bool> hit(bins, false);
        for (const BenchPoint& p : sweep.points) {
            // if the return isn't between minIn and nearIn skip it
            if (!std::isfinite(p.rangeIn) || p.rangeIn < minIn || p.rangeIn > nearIn) {
                continue;
            }

            // bin 0 starts at -180 deg
            const int bin = static_cast<int>(std::floor((toDeg(p.bearingRad) + 180.0) / width)) % bins;
            hit[bin] = true;
            ranges[bin].push_back(p.rangeIn);
        }

        // a bin counts once per sweep however many returns it had
        for (int b = 0; b < bins; ++b) {
            sweepsWith[b] += hit[b] ? 1 : 0;
        }
    }

    // a bin is solid if it had a close return in at least minShare of sweeps. If none is solid there's no group
    std::vector<bool> solid(bins, false);
    bool any = false;
    bool all = true;
    for (int b = 0; b < bins; ++b) {
        solid[b] = sweepsWith[b] >= minShare * static_cast<double>(run.sweeps.size());
        any = any || solid[b];
        all = all && solid[b];
    }
    if (!any) {
        return {};
    }

    // the walk starts at the first empty bin. If every bin is solid it starts at 0
    int start = 0;
    while (!all && solid[start]) {
        ++start;
    }

    // walk once round from start. runStart and runEnd are steps from start, runStart is -1 outside a group
    NearCluster best;
    int runStart = -1;
    for (int i = 1; i <= bins; ++i) {
        const int b = (start + i) % bins;
        if (solid[b] && runStart < 0) {
            runStart = i;
        }

        // a group ends at an empty bin or at the end of the walk
        const bool ends = !solid[b] || i == bins;
        if (runStart >= 0 && ends) {
            const int runEnd = solid[b] ? i : i - 1;
            const int runWidth = runEnd - runStart + 1;

            // if it's the widest so far keep its width, middle bearing and median range
            if (runWidth * width > best.widthDeg) {
                std::vector<double> inside;
                for (int j = runStart; j <= runEnd; ++j) {
                    const std::vector<double>& r = ranges[(start + j) % bins];
                    inside.insert(inside.end(), r.begin(), r.end());
                }
                const double middle = (start + 0.5 * (runStart + runEnd)) * width + 0.5 * width - 180.0;
                best.widthDeg = runWidth * width;
                best.centerDeg = std::remainder(middle, 360.0);
                best.rangeIn = describe(inside).p50;
            }
            runStart = -1;
        }
    }
    return best;
}

}

int cmdWhich(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    if (!runs) {
        return 1;
    }
    // the flags, defaults as in README.md
    const double minIn = opts.number("min-in", 8.0);
    const double nearIn = opts.number("near-in", 24.0);
    const double binDeg = opts.number("bin-deg", 5.0);
    const double minShare = opts.number("min-share", 0.5);
    const double minWidthDeg = opts.number("min-width-deg", 15.0);
    if (!(binDeg > 0.0) || !(nearIn > minIn)) {
        std::fprintf(stderr, "--bin-deg must be positive and --near-in more than --min-in\n");
        return 2;
    }

    // one table row per run with the widest close object it saw. Runs with one at least minWidthDeg wide go in saw
    const double shownBinDeg = 360.0 / static_cast<double>(std::max(1L, std::lround(360.0 / binDeg)));
    std::printf("returns %.0f to %.0f in, in %.3g deg bins seen in %.0f%% of sweeps\n\n%-24s %6s %-34s %9s %10s %8s  %s\n",
                minIn, nearIn, shownBinDeg, 100.0 * minShare, "run", "sensor", "C1 serial", "width", "bearing", "range",
                "device");
    std::vector<const Run*> saw;
    for (const Run& run : *runs) {
        if (run.sweeps.empty()) {
            std::printf("%-24s has no sweeps, skipped\n", run.name().c_str());
            continue;
        }
        const NearCluster c = widestNear(run, minIn, nearIn, binDeg, minShare);
        std::printf("%-24s %6s %-34s", run.name().c_str(), sensorLetter(run.sensor()),
                    run.meta.text("c1_serial", "(not recorded)").c_str());
        if (c.widthDeg > 0.0) {
            std::printf(" %5.0f deg %+6.0f deg %5.1f in", c.widthDeg, c.centerDeg, c.rangeIn);
        }
        else {
            std::printf(" %9s %10s %8s", "-", "-", "-");
        }
        std::printf("  %s\n", run.meta.text("device", "?").c_str());
        if (c.widthDeg >= minWidthDeg) {
            saw.push_back(&run);
        }
    }

    // if exactly one run saw something wide enough print its port and serial, else say why there's no answer
    std::printf("\n");
    if (saw.size() == 1) {
        const Run& r = *saw.front();
        std::printf("the object was in front of %s: %s, C1 serial %s\n", r.name().c_str(), r.meta.text("device", "?").c_str(),
                    r.meta.text("c1_serial", "(not recorded)").c_str());

        // if there were two runs on different ports save the held one as --held (default A) and the other as the
        // other letter, for lidar_record to use when no --dev is given
        const Run* other = nullptr;
        for (const Run& run : *runs) {
            if (&run != &r && !run.sweeps.empty()) {
                other = &run;
            }
        }
        const std::optional<int> held = parseSensor(opts.text("held", "A"));
        if (runs->size() == 2 && other && held && r.meta.values.count("device") && other->meta.values.count("device") &&
            r.meta.text("device") != other->meta.text("device")) {
            const std::string heldLetter = sensorLetter(*held);
            const std::string otherLetter = sensorLetter(1 - *held);
            const std::map<std::string, std::string> ports{
                {heldLetter, r.meta.text("device")},
                {heldLetter + "_serial", r.meta.text("c1_serial")},
                {otherLetter, other->meta.text("device")},
                {otherLetter + "_serial", other->meta.text("c1_serial")},
            };
            const std::string path = opts.text("runs", defaultRunsDir()) + "/" + SENSORS_FILE;
            if (writeKeyValues(path, ports)) {
                std::printf("saved %s: sensor %s is %s, sensor %s is %s. lidar_record uses them when no --dev is given\n",
                            path.c_str(), heldLetter.c_str(), r.meta.text("device").c_str(), otherLetter.c_str(),
                            other->meta.text("device").c_str());
            }
            else {
                std::printf("couldn't write %s\n", path.c_str());
            }
        }
        return 0;
    }
    if (saw.empty()) {
        std::printf("no run saw an object at least %.0f deg wide, hold it %.0f to %.0f in from the C1, level with its window\n",
                    minWidthDeg, minIn, nearIn);
    }
    else {
        std::printf("%zu runs saw an object at least %.0f deg wide. Hold it where only one C1 can see it, or check for robot "
                    "parts in that range with nothing held\n",
                    saw.size(), minWidthDeg);
    }
    return 1;
}
