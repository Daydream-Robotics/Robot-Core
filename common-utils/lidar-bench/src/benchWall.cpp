#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>

#include "benchCommon.hpp"
#include "config/constants.h"
#include "utils/mathHelpers.hpp"

namespace {

/**
 * @brief One run's wall fits over every sweep.
 */
struct WallRun {
    std::vector<double> dist; ///< fitted distance per sweep (in)
    std::vector<double> foot; ///< fitted foot bearing per sweep (rad)
    std::vector<double> residual; ///< point spread about the line per sweep (in)
    std::vector<double> validFraction; ///< returns in the window over the returns expected
    std::vector<double> nearFraction; ///< returns closer than the wall over the returns expected
    std::vector<double> farFraction; ///< returns past the wall over the returns expected
    std::vector<double> windowRanges; ///< every range in the window before the gate (in)
    double temporalStd = 0.0; ///< median over bearing bins of the range spread across sweeps (in)
};

/**
 * @brief Where the wall should be, so returns off it can be left out of the fit.
 */
struct WallGate {
    double wallIn = 0.0; ///< taped perpendicular distance (in), 0 turns the gate off
    double footRad = 0.0; ///< bearing where the wall is square on (rad, CW+)
    double gateIn = 0.0; ///< returns further than this from the wall are left out (in)
};

/**
 * @brief Median gap between neighboring bearings in a sweep.
 *
 * @param sweep Recorded sweep.
 * @return double Gap (rad), 0 if the sweep has fewer than 2 returns.
 */
double bearingSpacing(const SweepRecord& sweep) {
    std::vector<double> bearings;
    bearings.reserve(sweep.points.size());
    for (const BenchPoint& p : sweep.points) {
        bearings.push_back(p.bearingRad);
    }
    std::sort(bearings.begin(), bearings.end());
    std::vector<double> gaps;
    for (std::size_t i = 1; i < bearings.size(); ++i) {
        gaps.push_back(bearings[i] - bearings[i - 1]);
    }
    return describe(gaps).p50;
}

/**
 * @brief Fits the wall in a bearing window in every sweep of a run.
 *
 * @param run The run.
 * @param aimRad Window center (rad, CW+).
 * @param halfWidthRad Half the window width (rad).
 * @param rMinIn Closer returns are dropped (in).
 * @param rMaxIn Farther returns are dropped (in).
 * @param gate Where the wall should be, returns off it are left out. A zero wallIn keeps every return.
 * @return WallRun The fits, sweeps with too few points left out.
 */
WallRun fitWall(const Run& run, double aimRad, double halfWidthRad, double rMinIn, double rMaxIn, const WallGate& gate = {}) {
    WallRun out;
    constexpr double BIN_RAD = 0.5 * utils::PI / 180.0;
    std::map<long, std::vector<double>> rangesByBin;

    // if the gate is on, sorts a return into near the sensor (-1), on the wall (0) or past it (1)
    auto side = [&gate](double rangeIn, double bearingRad) {
        if (gate.wallIn <= 0.0) {
            return 0;
        }
        const double c = std::cos(utils::wrapAngle(bearingRad - gate.footRad));
        if (c < 0.1) {
            return 1;
        }
        const double expected = gate.wallIn / c;
        if (rangeIn < expected - gate.gateIn) {
            return -1;
        }
        return rangeIn > expected + gate.gateIn ? 1 : 0;
    };

    for (const SweepRecord& sweep : run.sweeps) {
        // returns in the window on the wall, counting the ones in front of it and past it
        std::vector<Eigen::Vector2d> points;
        std::size_t nearCount = 0;
        std::size_t farCount = 0;
        for (const Eigen::Vector2d& p : windowPoints(sweep, aimRad, halfWidthRad, rMinIn, rMaxIn)) {
            const double range = p.norm();
            out.windowRanges.push_back(range);
            const int where = side(range, std::atan2(p.x(), p.y()));
            if (where < 0) {
                ++nearCount;
            }
            else if (where > 0) {
                ++farCount;
            }
            else {
                points.push_back(p);
            }
        }

        // how many returns there should be at this sweep's spacing
        const double spacing = bearingSpacing(sweep);
        if (spacing > 0.0) {
            const double expectedCount = 2.0 * halfWidthRad / spacing;
            out.validFraction.push_back(std::min(1.0, points.size() / expectedCount));
            out.nearFraction.push_back(std::min(1.0, nearCount / expectedCount));
            out.farFraction.push_back(std::min(1.0, farCount / expectedCount));
        }

        // if the line fits keep it, with the foot bearing kept next to the window center so averages don't wrap
        const LineFit fit = fitLine(points);
        if (fit.ok) {
            out.dist.push_back(fit.distIn);
            out.foot.push_back(aimRad + utils::wrapAngle(fit.footBearingRad - aimRad));
            out.residual.push_back(fit.residualStd);
        }

        // every range in the window by half-degree bearing bin, for the spread across sweeps
        for (const BenchPoint& p : sweep.points) {
            if (std::abs(utils::wrapAngle(p.bearingRad - aimRad)) <= halfWidthRad && p.rangeIn >= rMinIn && p.rangeIn <= rMaxIn &&
                side(p.rangeIn, p.bearingRad) == 0) {
                rangesByBin[std::lround(p.bearingRad / BIN_RAD)].push_back(p.rangeIn);
            }
        }
    }

    // spread of each bin with at least 10 ranges, then the median of those
    std::vector<double> binStds;
    for (const auto& [bin, ranges] : rangesByBin) {
        if (ranges.size() >= 10) {
            binStds.push_back(describe(ranges).std);
        }
    }
    out.temporalStd = describe(binStds).p50;
    return out;
}

}

int cmdRange(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    if (!runs) {
        return 1;
    }
    const double halfWidth = toRad(opts.number("window-deg", 10.0));
    const double rMin = opts.number("rmin", 0.0);
    const double rMax = opts.number("rmax", 400.0);

    const double gateFlag = opts.number("gate-in", 0.0);

    std::printf("%-18s %7s %6s %6s %8s %7s %7s %8s %8s %6s %6s %6s\n", "run", "wall in", "inc", "sweeps", "dist", "bias",
                "swp sd", "pt sd", "time sd", "valid", "near", "past");

    // per run wall distance and noise, for the fits after the table
    std::vector<double> fitRange;
    std::vector<double> fitNoise;
    std::vector<std::pair<double, double>> validByRange;

    for (const Run& run : *runs) {
        // if the run has no taped wall distance skip it
        const std::optional<double> wallIn = run.meta.number("wall_in");
        if (!wallIn) {
            std::printf("%-18s no wall_in in meta.txt, skipped\n", run.name().c_str());
            continue;
        }
        const double footRad = toRad(run.meta.number("wall_bearing_deg").value_or(0.0));
        const double aimRad = toRad(run.meta.number("aim_deg").value_or(toDeg(footRad)));

        // only returns within the gate of the taped wall go into the fit, 3 in or 5% of the distance by default
        WallGate gate;
        gate.wallIn = *wallIn;
        gate.footRad = footRad;
        gate.gateIn = gateFlag > 0.0 ? gateFlag : std::max(3.0, 0.05 * *wallIn);

        const WallRun wall = fitWall(run, aimRad, halfWidth, rMin, rMax, gate);
        const Stats dist = describe(wall.dist);
        const Stats foot = describe(wall.foot);
        const Stats resid = describe(wall.residual);
        const Stats valid = describe(wall.validFraction);
        const Stats nearSensor = describe(wall.nearFraction);
        const Stats pastWall = describe(wall.farFraction);

        // if no sweep had a wall print what was in the window instead
        if (dist.n == 0) {
            const Stats ranges = describe(wall.windowRanges);
            std::printf("%-18s no wall within %.1f in of %.1f in. Window had %.1f returns per sweep, ranges p05 %.1f, "
                        "median %.1f, p95 %.1f in\n",
                        run.name().c_str(), gate.gateIn, *wallIn,
                        run.sweeps.empty() ? 0.0 : static_cast<double>(ranges.n) / run.sweeps.size(), ranges.p05,
                        ranges.p50, ranges.p95);
            std::printf("  check the taped distance, that the sensor faces the wall (wall_bearing_deg), and that nothing "
                        "is in the beam. Look at the run in the UI's View tab.\n");
            continue;
        }

        // incidence is how far the window center is from the wall's square-on bearing
        const double incidence = std::abs(toDeg(utils::wrapAngle(aimRad - foot.mean)));
        std::printf("%-18s %7.1f %6.1f %6zu %8.3f %+7.3f %7.3f %8.3f %8.3f %5.0f%% %5.0f%% %5.0f%%\n", run.name().c_str(),
                    *wallIn, incidence, dist.n, dist.mean, dist.mean - *wallIn, dist.std, resid.p50, wall.temporalStd,
                    100.0 * valid.mean, 100.0 * nearSensor.mean, 100.0 * pastWall.mean);

        // if returns hit something in front of the wall warn, those were left out
        if (nearSensor.mean > 0.05) {
            std::printf("  WARNING: %.0f%% of the window hit something closer than the wall (left out). Clear the beam "
                        "or check the tape.\n",
                        100.0 * nearSensor.mean);
        }

        // if returns went past the wall warn
        if (pastWall.mean > 0.05) {
            std::printf("  WARNING: %.0f%% of the window went past the wall. Clear polycarbonate, a gap, or the scan "
                        "plane above the wall?\n",
                        100.0 * pastWall.mean);
        }

        // if less than half the expected returns hit the wall warn
        if (valid.mean < 0.5) {
            std::printf("  WARNING: only %.0f%% of the window returned from the wall. Too close, too far, or the beam "
                        "misses the wall\n",
                        100.0 * valid.mean);
        }

        validByRange.emplace_back(*wallIn, valid.mean);
        if (incidence < 5.0) {
            fitRange.push_back(*wallIn);
            fitNoise.push_back(resid.p50);
        }
    }

    // noise against range, sigma = a + b * r, by least squares over the square-on runs
    if (fitRange.size() >= 2) {
        const std::size_t n = fitRange.size();
        double sr = 0.0;
        double ss = 0.0;
        double srr = 0.0;
        double srs = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            sr += fitRange[i];
            ss += fitNoise[i];
            srr += fitRange[i] * fitRange[i];
            srs += fitRange[i] * fitNoise[i];
        }
        const double den = n * srr - sr * sr;
        const double b = den != 0.0 ? (n * srs - sr * ss) / den : 0.0;
        const double a = (ss - b * sr) / n;
        std::printf("\nrange noise model (square-on runs): sigma = %.4f + %.6f * r (in), median %.4f in\n", a, b,
                    describe(fitNoise).p50);
    }

    // closest and farthest wall that still returned 80% of its points
    double goodMin = 1e9;
    double goodMax = 0.0;
    for (const auto& [range, valid] : validByRange) {
        if (valid >= 0.8) {
            goodMin = std::min(goodMin, range);
            goodMax = std::max(goodMax, range);
        }
    }

    const Stats noise = describe(fitNoise);
    std::printf("\nconstants:\n");
    if (noise.n > 0) {
        std::printf("  %-34s %.4f in (simulator range noise, median point spread)\n", "SIM_LIDAR_RANGE_NOISE_IN", noise.p50);
        suggest("LIDAR_VOXEL_IN", LIDAR_VOXEL_IN, std::max(LIDAR_VOXEL_IN, 3.0 * noise.max),
                "keep above 3x the worst point spread");
        suggest("LIDAR_TAU_MIN", LIDAR_TAU_MIN, std::max(LIDAR_TAU_MIN, 6.0 * noise.max), "keep well above the point spread");
    }
    if (goodMax > 0.0) {
        suggest("LIDAR_R_MIN_IN", LIDAR_R_MIN_IN, goodMin, "closest wall with >= 80% returns, record closer to tighten it");
        suggest("LIDAR_R_MAX", LIDAR_R_MAX, goodMax, "farthest wall with >= 80% returns, record farther to widen it");
    }
    return 0;
}

int cmdBearing(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    if (!runs) {
        return 1;
    }
    const double halfWidth = toRad(opts.number("window-deg", 20.0));
    const double rMin = opts.number("rmin", 0.0);
    const double rMax = opts.number("rmax", 400.0);
    std::vector<double> runMeans;
    std::vector<std::string> runNames;

    for (const Run& run : *runs) {
        // if the run has no expected wall bearing skip it
        const std::optional<double> expectedDeg = run.meta.number("wall_bearing_deg");
        if (!expectedDeg) {
            std::printf("%s: no wall_bearing_deg in meta.txt, skipped\n", run.name().c_str());
            continue;
        }

        // the wall where it should be, and mirrored, to catch a bearing that runs counterclockwise
        // if the wall distance was taped only fit returns near it, loose enough for a sensor placed 5 deg off
        WallGate gate;
        WallGate mirroredGate;
        if (const std::optional<double> taped = run.meta.number("wall_in")) {
            gate.wallIn = *taped;
            gate.footRad = toRad(*expectedDeg);
            gate.gateIn = 3.0 + 0.1 * *taped;
            mirroredGate = gate;
            mirroredGate.footRad = -gate.footRad;
        }
        const WallRun wall = fitWall(run, toRad(*expectedDeg), halfWidth, rMin, rMax, gate);
        const WallRun mirrored = fitWall(run, toRad(-*expectedDeg), halfWidth, rMin, rMax, mirroredGate);
        const Stats foot = describe(wall.foot);
        const Stats dist = describe(wall.dist);
        if (foot.n == 0) {
            std::printf("%s: no wall in the window at %.0f deg\n", run.name().c_str(), *expectedDeg);
            continue;
        }

        // offset is expected minus measured, the amount to add to the sensor's yaw
        std::vector<double> runOffsets;
        for (const double f : wall.foot) {
            runOffsets.push_back(utils::wrapAngle(toRad(*expectedDeg) - f));
        }
        const Stats off = describe(runOffsets);
        std::printf("%s: wall at %.0f deg measured at %.2f deg (sd %.2f), offset %+.3f deg, distance %.2f in",
                    run.name().c_str(), *expectedDeg, toDeg(utils::wrapAngle(foot.mean)), toDeg(foot.std), toDeg(off.mean), dist.mean);
        if (const std::optional<double> wallIn = run.meta.number("wall_in")) {
            std::printf(" (taped %.2f)", *wallIn);
        }
        std::printf("\n");

        // if the mirrored side matches the taped distance better the bearings may run the wrong way
        // a wall straight ahead or behind mirrors onto itself, so it's only checked for side walls
        const std::optional<double> wallIn = run.meta.number("wall_in");
        const Stats mdist = describe(mirrored.dist);
        const bool sideWall = std::abs(*expectedDeg) > 30.0 && std::abs(*expectedDeg) < 150.0;
        if (sideWall && wallIn && mdist.n > 0 && std::abs(mdist.mean - *wallIn) < 0.5 * std::abs(dist.mean - *wallIn)) {
            std::printf("  WARNING: the wall matches better at %.0f deg. Bearings may run counterclockwise, or the wall is on the other side\n",
                        -*expectedDeg);
        }

        // second wall, for a corner, and the angle between the two
        if (const std::optional<double> second = run.meta.number("wall2_bearing_deg")) {
            const WallRun wall2 = fitWall(run, toRad(*second), halfWidth, rMin, rMax);
            const Stats foot2 = describe(wall2.foot);
            if (foot2.n > 0) {
                const double offset2 = utils::wrapAngle(toRad(*second) - foot2.mean);
                std::printf("  second wall at %.0f deg measured at %.2f deg, offset %+.3f deg, corner angle %.2f deg\n",
                            *second, toDeg(utils::wrapAngle(foot2.mean)), toDeg(offset2),
                            std::abs(toDeg(utils::wrapAngle(foot2.mean - foot.mean))));
                for (const double f : wall2.foot) {
                    runOffsets.push_back(utils::wrapAngle(toRad(*second) - f));
                }
            }
        }
        runMeans.push_back(describe(runOffsets).mean);
        runNames.push_back(run.name());
    }

    // one offset per run, the median of them so one bad run doesn't pull it
    const Stats off = describe(runMeans);
    if (off.n == 0) {
        return 1;
    }
    std::printf("\nC1 bearing zero offset: %+.3f deg (%+.5f rad), median of %zu runs, spread %.2f to %+.2f deg\n",
                toDeg(off.p50), off.p50, off.n, toDeg(off.min), toDeg(off.max));

    // if the runs disagree by more than 1 deg the sensor was placed differently each time
    if (toDeg(off.max - off.min) > 1.0) {
        std::printf("  WARNING: the runs disagree by %.1f deg, so they measure how square the sensor was placed, not the C1.\n"
                    "  Run bearing on the bearing run(s) only, with the C1 pressed flush against a straightedge.\n",
                    toDeg(off.max - off.min));
    }
    std::printf("LIDAR_n_PSI_RAD = mount yaw on the robot %+.5f rad (now LIDAR_0_PSI_RAD %.5f, LIDAR_1_PSI_RAD %.5f)\n",
                off.p50, LIDAR_0_PSI_RAD, LIDAR_1_PSI_RAD);
    std::printf("pass --psi-deg %.3f to icp, converge, timing and voxel\n", toDeg(off.p50));
    return 0;
}
