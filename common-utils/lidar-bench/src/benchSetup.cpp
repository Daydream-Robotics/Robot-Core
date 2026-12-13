// which: tells the sensors apart from runs recorded with an object held close to one of them

#include <algorithm>
#include <cmath>
#include <cstdio>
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
 * @param binDeg Bin width (deg).
 * @param minShare A bin counts if it has a close return in at least this share of sweeps.
 * @return NearCluster The widest group, widthDeg 0 if there's none.
 */
NearCluster widestNear(const Run& run, double minIn, double nearIn, double binDeg, double minShare) {
    const int bins = std::max(1, static_cast<int>(std::lround(360.0 / binDeg)));
    std::vector<int> sweepsWith(bins, 0);
    std::vector<std::vector<double>> ranges(bins);

    // for each bin the sweeps that had a close return in it
    for (const SweepRecord& sweep : run.sweeps) {
        std::vector<bool> hit(bins, false);
        for (const BenchPoint& p : sweep.points) {
            if (!std::isfinite(p.rangeIn) || p.rangeIn < minIn || p.rangeIn > nearIn) {
                continue;
            }
            const int bin = static_cast<int>(std::floor((toDeg(p.bearingRad) + 180.0) / binDeg)) % bins;
            hit[bin] = true;
            ranges[bin].push_back(p.rangeIn);
        }
        for (int b = 0; b < bins; ++b) {
            sweepsWith[b] += hit[b] ? 1 : 0;
        }
    }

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

    // start after an empty bin so a group across ±180 deg isn't split
    int start = 0;
    while (!all && solid[start]) {
        ++start;
    }

    NearCluster best;
    int runStart = -1;
    for (int i = 1; i <= bins; ++i) {
        const int b = (start + i) % bins;
        if (solid[b] && runStart < 0) {
            runStart = i;
        }
        const bool ends = !solid[b] || i == bins;
        if (runStart >= 0 && ends) {
            const int runEnd = solid[b] ? i : i - 1;
            const int width = runEnd - runStart + 1;
            if (width * binDeg > best.widthDeg) {
                std::vector<double> inside;
                for (int j = runStart; j <= runEnd; ++j) {
                    const std::vector<double>& r = ranges[(start + j) % bins];
                    inside.insert(inside.end(), r.begin(), r.end());
                }
                const double middle = (start + 0.5 * (runStart + runEnd)) * binDeg + 0.5 * binDeg - 180.0;
                best.widthDeg = width * binDeg;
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
    const double minIn = opts.number("min-in", 8.0);
    const double nearIn = opts.number("near-in", 24.0);
    const double binDeg = opts.number("bin-deg", 5.0);
    const double minShare = opts.number("min-share", 0.5);
    const double minWidthDeg = opts.number("min-width-deg", 15.0);
    if (!(binDeg > 0.0) || !(nearIn > minIn)) {
        std::fprintf(stderr, "--bin-deg must be positive and --near-in more than --min-in\n");
        return 2;
    }

    // the widest close object each run saw
    std::printf("returns %.0f to %.0f in, in %.0f deg bins seen in %.0f%% of sweeps\n\n%-24s %6s %-34s %9s %10s %8s  %s\n",
                minIn, nearIn, binDeg, 100.0 * minShare, "run", "sensor", "C1 serial", "width", "bearing", "range",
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

    // if exactly one run saw something wide enough that sensor is the one the object was held at
    std::printf("\n");
    if (saw.size() == 1) {
        const Run& r = *saw.front();
        std::printf("the object was in front of %s: %s, C1 serial %s\n", r.name().c_str(), r.meta.text("device", "?").c_str(),
                    r.meta.text("c1_serial", "(not recorded)").c_str());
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
