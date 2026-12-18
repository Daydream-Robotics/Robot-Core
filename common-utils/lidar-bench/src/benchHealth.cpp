#include <algorithm>
#include <cmath>
#include <cstdio>

#include "benchCommon.hpp"
#include "config/constants/lidarConstants.hpp"

namespace {

// LidarConfig defaults in lidarDriver.hpp, copied since that header needs the Slamtec SDK
constexpr double CFG_MIN_POINTS = 50; ///< LidarConfig::minPoints
constexpr double CFG_TIMEOUT_US = 500000; ///< LidarConfig::timeoutUs
constexpr double CFG_STARTUP_GRACE_US = 5000000; ///< LidarConfig::startupGraceUs

}

int cmdHealth(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, false);
    if (!runs) {
        return 1;
    }

    std::vector<double> periods;
    std::vector<double> jitters;
    std::vector<double> points;
    std::vector<double> startups;
    uint64_t totalErrors = 0;

    std::printf("%-20s %7s %8s %8s %8s %8s %8s %7s %7s %7s %7s %8s\n", "run", "sweeps", "Hz", "per p50", "per max",
                "jit p95", "pts min", "pts p50", "dropped", "readErr", "syncLs", "restarts");

    for (const Run& run : *runs) {
        // if the run has no rows say so and skip it
        if (run.health.empty()) {
            std::printf("%-20s no sweeps\n", run.name().c_str());
            continue;
        }

        // sweep period, jitter and returns per sweep, skipping the first row since it has no period yet
        std::vector<double> runPeriods;
        std::vector<double> runJitters;
        std::vector<double> runPoints;
        for (std::size_t i = 0; i < run.health.size(); ++i) {
            const HealthRecord& h = run.health[i];
            runPoints.push_back(static_cast<double>(h.points));
            if (i > 0 && h.lastSweepPeriodUs > 0) {
                runPeriods.push_back(static_cast<double>(h.lastSweepPeriodUs));
                runJitters.push_back(static_cast<double>(h.lastSweepJitterUs));
            }
        }
        const Stats per = describe(runPeriods);
        const Stats jit = describe(runJitters);
        const Stats pts = describe(runPoints);

        // counters over the run, last row minus first
        const HealthRecord& a = run.health.front();
        const HealthRecord& b = run.health.back();
        const uint64_t dropped = b.droppedSweeps - a.droppedSweeps;
        const uint64_t readErrors = b.readErrors - a.readErrors;
        const uint64_t syncLoss = b.syncLoss - a.syncLoss;
        const uint64_t restarts = b.restarts - a.restarts;
        // the driver adds the UART, checksum and standard-frame counters into readErrors too, so they're a breakdown
        // of it and aren't counted again
        const uint64_t uartErrors = (b.framingErrors - a.framingErrors) + (b.parityErrors - a.parityErrors) +
                                    (b.overrunErrors - a.overrunErrors) + (b.bufferOverrunErrors - a.bufferOverrunErrors);
        const uint64_t checksumErrors = b.checksumErrors - a.checksumErrors;
        const uint64_t standardErrors = b.standardErrors - a.standardErrors;
        totalErrors += dropped + readErrors + syncLoss + restarts;

        std::printf("%-20s %7zu %8.2f %8.0f %8.0f %8.0f %8.0f %7.0f %7llu %7llu %7llu %8llu\n", run.name().c_str(),
                    run.health.size(), per.p50 > 0 ? 1e6 / per.p50 : 0.0, per.p50, per.max, jit.p95, pts.min, pts.p50,
                    static_cast<unsigned long long>(dropped), static_cast<unsigned long long>(readErrors),
                    static_cast<unsigned long long>(syncLoss), static_cast<unsigned long long>(restarts));
        if (uartErrors + checksumErrors + standardErrors > 0) {
            std::printf("  %s of the read errors: UART %llu%s, checksum %llu, standard-frame %llu (bad framing or invalid "
                        "angle), the rest are SDK read failures\n",
                        run.name().c_str(), static_cast<unsigned long long>(uartErrors),
                        b.uartCountersAvailable ? "" : " (not available on this adapter)",
                        static_cast<unsigned long long>(checksumErrors), static_cast<unsigned long long>(standardErrors));
        }

        periods.insert(periods.end(), runPeriods.begin(), runPeriods.end());
        jitters.insert(jitters.end(), runJitters.begin(), runJitters.end());
        points.insert(points.end(), runPoints.begin(), runPoints.end());

        // power-on to first sweep, if the recorder wrote both times
        const std::optional<double> start = run.meta.number("start_us");
        const std::optional<double> first = run.meta.number("first_sweep_us");
        if (start && first && *first > *start) {
            startups.push_back(*first - *start);
        }
    }

    // if no run had a period there's nothing to suggest
    const Stats per = describe(periods);
    const Stats pts = describe(points);
    if (per.n == 0) {
        std::printf("no sweep periods, record for longer\n");
        return 1;
    }
    const Stats jit = describe(jitters);
    const Stats startup = describe(startups);

    std::printf("\nall runs: period p50 %.0f us, max %.0f us, jitter p95 %.0f us, points p05 %.0f, max %.0f",
                per.p50, per.max, jit.p95, pts.p05, pts.max);
    if (startup.n > 0) {
        std::printf(", start to first sweep max %.2f s", startup.max / 1e6);
    }
    std::printf("\n\nconstants:\n");

    suggest("LIDAR_SWEEP_US", LIDAR_SWEEP_US, std::round(per.p50 / 1000.0) * 1000.0, "median sweep period");
    suggest("LIDAR_STALE_SWEEPS", LIDAR_STALE_SWEEPS, std::ceil(per.max / per.p50) + 1.0, "longest gap in sweeps, plus one");
    suggest("LIDAR_MAX_SCAN_SAMPLES", LIDAR_MAX_SCAN_SAMPLES, std::ceil(2.0 * pts.max), "twice the most returns in a sweep");
    suggest("LidarConfig::minPoints", CFG_MIN_POINTS, std::floor(0.5 * pts.p05), "half the 5th percentile of returns");
    suggest("LidarConfig::timeoutUs", CFG_TIMEOUT_US, std::max(250000.0, std::ceil(3.0 * per.max / 1e4) * 1e4),
            "three of the longest periods, driver floor 250000");
    if (startup.n > 0) {
        suggest("LidarConfig::startupGraceUs", CFG_STARTUP_GRACE_US, std::ceil(2.0 * startup.max / 1e5) * 1e5,
                "twice the slowest start, keep >= timeoutUs");
    }
    suggest("LIDAR_SYNC_RESYNC_US", LIDAR_SYNC_RESYNC_US, LIDAR_SYNC_RESYNC_US,
            jit.p95 > LIDAR_SYNC_RESYNC_US ? "WARNING: p95 jitter is above it, sweeps will resync often"
                                            : "jitter is under it, ok");

    // if anything went wrong on the link say so
    if (totalErrors > 0) {
        std::printf("\nWARNING: %llu dropped sweeps, read, sync, UART errors or restarts. Check the cable, baud and USB adapter\n",
                    static_cast<unsigned long long>(totalErrors));
    }
    return 0;
}
