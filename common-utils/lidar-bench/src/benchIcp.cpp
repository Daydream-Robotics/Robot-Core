#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <tuple>

#include <sys/resource.h>

#include "benchCommon.hpp"
#include "config/constants.h"
#include "localization/ekf/se2.hpp"
#include "mapping/staticLayer.hpp"
#include "utils/mathHelpers.hpp"

#ifndef LIDAR_BENCH_DEFAULT_MAP
#define LIDAR_BENCH_DEFAULT_MAP LIDAR_STATIC_MAP_FILE
#endif

namespace {

/**
 * @brief Static maps by scan height, loaded once each, and the settings every ICP subcommand shares.
 */
class IcpBench {
public:
    /**
     * @brief Reads the shared flags.
     *
     * @param opts Parsed command line: --map, --venue, --height, --psi-deg, --rmin, --rmax, --mount-x, --mount-y,
     * --mount-psi-deg.
     */
    explicit IcpBench(const Options& opts)
        : m_mapFile(opts.text("map", LIDAR_BENCH_DEFAULT_MAP)),
          m_venueFile(opts.text("venue", LIDAR_STATIC_VENUE_FILE)),
          m_heightFlag(opts.has("height") ? std::optional<double>(opts.number("height", 0.0)) : std::nullopt),
          m_psiRad(toRad(opts.number("psi-deg", 0.0))),
          m_rMin(opts.number("rmin", LIDAR_R_MIN_IN)),
          m_rMax(opts.number("rmax", LIDAR_R_MAX)),
          m_mountX(opts.has("mount-x") ? std::optional<double>(opts.number("mount-x", 0.0)) : std::nullopt),
          m_mountY(opts.has("mount-y") ? std::optional<double>(opts.number("mount-y", 0.0)) : std::nullopt),
          m_mountPsi(opts.has("mount-psi-deg") ? std::optional<double>(toRad(opts.number("mount-psi-deg", 0.0))) : std::nullopt) {}

    /**
     * @brief The sensor's mount for a run: --mount-x, --mount-y and --mount-psi-deg where given, LIDAR_0_* or
     * LIDAR_1_* by the run's sensor id for the rest.
     *
     * @param run The run, its sensor key picks the constants.
     * @return Pose Sensor pose in the robot frame: x right, y forward (in), yaw CW+ (rad).
     */
    Pose mountFor(const Run& run) const {
        const bool second = run.meta.number("sensor").value_or(0.0) == 1.0;
        const Pose constants = second ? Pose{LIDAR_1_X_IN, LIDAR_1_Y_IN, LIDAR_1_PSI_RAD}
                                      : Pose{LIDAR_0_X_IN, LIDAR_0_Y_IN, LIDAR_0_PSI_RAD};
        return Pose{m_mountX.value_or(constants.x), m_mountY.value_or(constants.y), m_mountPsi.value_or(constants.theta)};
    }

    /**
     * @brief The sensor's taped field pose. For a robot-pose run it's the taped robot pose moved by mountFor().
     *
     * @param run The run.
     * @return std::optional<Pose> Nothing if the run has no taped pose.
     */
    std::optional<Pose> sensorTruth(const Run& run) const {
        const std::optional<Pose> taped = truthPose(run);
        if (!taped || !isRobotPose(run)) {
            return taped;
        }
        return se2::compose(*taped, mountFor(run));
    }

    /**
     * @brief Static-only ICP for a run's scan height, loading its map the first time.
     *
     * @param run The run, its height_in picks the slice unless --height was given.
     * @return const Icp* Nothing if the map didn't load.
     */
    const Icp* icpFor(const Run& run) {
        return entryFor(run).icp.get();
    }

    /**
     * @brief The static map slice for a run's scan height, loading it the first time.
     *
     * @param run The run, its height_in picks the slice unless --height was given.
     * @return const StaticLayer* Nothing if the map didn't load.
     */
    const StaticLayer* mapFor(const Run& run) {
        return entryFor(run).map.get();
    }

    /**
     * @brief A sweep's points as the pipeline's P_hat, with the constants.h voxel settings.
     *
     * @param run The run the sweep is from.
     * @param sweep Recorded sweep.
     * @return std::vector<Eigen::Vector2d> Points with the sensor at the origin (in).
     */
    std::vector<Eigen::Vector2d> frame(const Run& run, const SweepRecord& sweep) const {
        return icpCloud(raw(run, sweep), LIDAR_VOXEL_IN, LIDAR_VOXEL_ALPHA, LIDAR_VOXEL_BETA);
    }

    /**
     * @brief A sweep's points before downsampling, turned by --psi-deg, or not turned for a robot-pose run since
     * its mount's psi is in sensorTruth().
     *
     * @param run The run the sweep is from.
     * @param sweep Recorded sweep.
     * @return std::vector<Eigen::Vector2d> Points with the sensor at the origin (in).
     */
    std::vector<Eigen::Vector2d> raw(const Run& run, const SweepRecord& sweep) const {
        return sensorPoints(sweep, isRobotPose(run) ? 0.0 : m_psiRad, m_rMin, m_rMax);
    }

private:
    /**
     * @brief One loaded slice and the ICP that searches it.
     */
    struct Entry {
        std::unique_ptr<StaticLayer> map; ///< the slice, null if it didn't load
        std::unique_ptr<Icp> icp; ///< static-only ICP on it
    };

    /**
     * @brief The slice and ICP for a run's scan height, loading them the first time.
     *
     * @param run The run, its height_in picks the slice unless --height was given.
     * @return Entry& Its map and icp are null if the map didn't load.
     */
    Entry& entryFor(const Run& run) {
        const double height = m_heightFlag.value_or(run.meta.number("height_in").value_or(LIDAR_0_HEIGHT_IN));
        auto found = m_maps.find(height);
        if (found == m_maps.end()) {
            // load the slice at this height, or remember that it failed
            auto map = std::make_unique<StaticLayer>();
            if (!map->load(m_mapFile, m_venueFile, height, LIDAR_STATIC_VOXEL_IN, LIDAR_STATIC_SPACING_IN)) {
                std::fprintf(stderr, "couldn't load the map %s at height %.2f in\n", m_mapFile.c_str(), height);
                map.reset();
            }
            Entry entry;
            entry.map = std::move(map);
            if (entry.map) {
                entry.icp = std::make_unique<Icp>(entry.map.get(), nullptr, IcpMapMode::STATIC_ONLY);
            }
            found = m_maps.emplace(height, std::move(entry)).first;
        }
        return found->second;
    }

    std::string m_mapFile; ///< 3D field map
    std::string m_venueFile; ///< venue offsets, "" for none
    std::optional<double> m_heightFlag; ///< --height, overrides each run's height_in
    double m_psiRad; ///< sensor yaw, the C1 zero offset (rad)
    double m_rMin; ///< closer returns are dropped (in)
    double m_rMax; ///< farther returns are dropped (in)
    std::optional<double> m_mountX; ///< --mount-x, overrides LIDAR_n_X_IN (in)
    std::optional<double> m_mountY; ///< --mount-y, overrides LIDAR_n_Y_IN (in)
    std::optional<double> m_mountPsi; ///< --mount-psi-deg, overrides LIDAR_n_PSI_RAD (rad)
    std::map<double, Entry> m_maps; ///< slices by height
};

/**
 * @brief A settled fit: wide on the static layer to pull in, then refined, like the pipeline's warm-up.
 *
 * @param icp Static-only ICP.
 * @param points P_hat.
 * @param guess Starting pose.
 * @param tau Refine max correspondence distance (in), sigma is tau / 3.
 * @return IcpResult The refined fit.
 */
IcpResult settledFit(const Icp& icp, const std::vector<Eigen::Vector2d>& points, const Pose& guess, double tau) {
    const IcpResult wide = icp.align(points, guess, LIDAR_RELOC_TAU_IN, LIDAR_RELOC_SIGMA_IN);
    return icp.align(points, wide.pose, tau, tau / 3.0);
}

/**
 * @brief Indices of n sweeps spread evenly through a run.
 *
 * @param count Sweeps in the run.
 * @param n How many to pick, 0 for every sweep.
 * @return std::vector<std::size_t> Indices in order.
 */
std::vector<std::size_t> pickSweeps(std::size_t count, std::size_t n) {
    std::vector<std::size_t> picked;
    if (n == 0 || n >= count) {
        for (std::size_t i = 0; i < count; ++i) {
            picked.push_back(i);
        }
        return picked;
    }
    for (std::size_t k = 0; k < n; ++k) {
        picked.push_back((2 * k + 1) * count / (2 * n));
    }
    return picked;
}

/**
 * @brief Microseconds since an earlier time.
 *
 * @param start Earlier steady_clock time.
 * @return double Elapsed time (us).
 */
double microsSince(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
}

/**
 * @brief The runs that have a taped pose, with a note for the ones skipped.
 *
 * @param runs Every run read.
 * @return std::vector<const Run*> Runs with x_in, y_in and theta_deg.
 */
std::vector<const Run*> posedRuns(const std::vector<Run>& runs) {
    std::vector<const Run*> out;
    for (const Run& run : runs) {
        if (truthPose(run)) {
            out.push_back(&run);
        }
        else {
            std::printf("%s: no x_in, y_in, theta_deg in meta.txt, skipped\n", run.name().c_str());
        }
    }
    return out;
}

}

int cmdIcp(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    if (!runs) {
        return 1;
    }
    IcpBench bench(opts);
    const double tau = opts.number("tau", LIDAR_TAU_MIN);
    const std::size_t every = static_cast<std::size_t>(std::max(1.0, opts.number("every", 1.0)));

    // optional per sweep CSV
    std::FILE* csv = nullptr;
    if (opts.has("csv")) {
        csv = std::fopen(opts.text("csv", "").c_str(), "w");
        if (csv) {
            std::fprintf(csv, "run,sweep,dx,dy,dtheta,converged,iterations,correspondences,static,meanResidual,eigenRatio,"
                              "degenerate,sigmaX,sigmaY,sigmaTheta,nis\n");
        }
    }

    std::printf("%-16s %5s %5s %7s %7s %7s %6s %6s %6s %6s %6s %6s %8s %5s %6s\n", "run", "n", "conv", "bias x", "bias y",
                "bias th", "sd x", "sd y", "sd th", "pred x", "pred y", "stat", "eig min", "degen", "NIS");

    std::vector<double> allDx;
    std::vector<double> allDy;
    std::vector<double> allDth;
    std::vector<double> sdDx;
    std::vector<double> sdDy;
    std::vector<double> sdDth;
    std::vector<double> allStatic;
    std::vector<double> allNis;
    std::vector<double> allNisRaw;
    double minEigen = 1.0;

    for (const Run* run : posedRuns(*runs)) {
        const Icp* icp = bench.icpFor(*run);
        if (!icp) {
            return 1;
        }
        const Pose truth = *bench.sensorTruth(*run);

        std::vector<double> dx;
        std::vector<double> dy;
        std::vector<double> dth;
        std::vector<double> predX;
        std::vector<double> predY;
        std::vector<double> stat;
        std::vector<double> nis;
        std::vector<double> nisRaw;
        std::size_t converged = 0;
        std::size_t degenerateCount = 0;
        double runMinEigen = 1.0;

        for (std::size_t i = 0; i < run->sweeps.size(); i += every) {
            // settled fit from the taped pose and its error
            const IcpResult result = settledFit(*icp, bench.frame(*run, run->sweeps[i]), truth, tau);
            const Eigen::Vector3d e = poseError(result.pose, truth);
            dx.push_back(e.x());
            dy.push_back(e.y());
            dth.push_back(e.z());
            stat.push_back(result.staticCorrespondences);
            converged += result.converged ? 1 : 0;
            const double eigen = scaledEigenRatio(result);
            runMinEigen = std::min(runMinEigen, eigen);

            // the pipeline's covariance, unfloored for what ICP thinks and floored for what the EKF gets
            bool degenerate = false;
            const std::optional<Eigen::Matrix3d> raw = icpCovariance(result, tau / 3.0, false, degenerate);
            const std::optional<Eigen::Matrix3d> floored = icpCovariance(result, tau / 3.0, true, degenerate);
            degenerateCount += degenerate ? 1 : 0;
            double sx = 0.0;
            double sy = 0.0;
            double sth = 0.0;
            double n = -1.0;
            if (raw && floored) {
                sx = std::sqrt((*raw)(0, 0));
                sy = std::sqrt((*raw)(1, 1));
                sth = std::sqrt((*raw)(2, 2));
                predX.push_back(sx);
                predY.push_back(sy);
                n = e.dot(floored->ldlt().solve(e));
                nis.push_back(n);
                nisRaw.push_back(e.dot(raw->ldlt().solve(e)));
            }

            if (csv) {
                std::fprintf(csv, "%s,%llu,%.5f,%.5f,%.6f,%d,%d,%d,%d,%.5f,%.3g,%d,%.5f,%.5f,%.6f,%.4f\n", run->name().c_str(),
                             static_cast<unsigned long long>(run->sweeps[i].index), e.x(), e.y(), e.z(),
                             result.converged ? 1 : 0, result.iterations, result.correspondences,
                             result.staticCorrespondences, result.meanResidual, eigen, degenerate ? 1 : 0, sx, sy, sth, n);
            }
        }

        const Stats sx = describe(dx);
        const Stats sy = describe(dy);
        const Stats sth = describe(dth);
        const Stats st = describe(stat);
        std::printf("%-16s %5zu %4.0f%% %+7.3f %+7.3f %+7.3f %6.3f %6.3f %6.3f %6.3f %6.3f %6.0f %8.2g %5zu %6.2f\n",
                    run->name().c_str(), sx.n, 100.0 * converged / std::max<std::size_t>(1, sx.n), sx.mean, sy.mean,
                    toDeg(sth.mean), sx.std, sy.std, toDeg(sth.std), describe(predX).mean, describe(predY).mean, st.p50,
                    runMinEigen, degenerateCount, describe(nis).mean);

        // pooled errors about 0, and about each run's mean for the noise alone
        for (std::size_t k = 0; k < dx.size(); ++k) {
            allDx.push_back(dx[k]);
            allDy.push_back(dy[k]);
            allDth.push_back(dth[k]);
            sdDx.push_back(dx[k] - sx.mean);
            sdDy.push_back(dy[k] - sy.mean);
            sdDth.push_back(dth[k] - sth.mean);
        }
        allStatic.insert(allStatic.end(), stat.begin(), stat.end());
        allNis.insert(allNis.end(), nis.begin(), nis.end());
        allNisRaw.insert(allNisRaw.end(), nisRaw.begin(), nisRaw.end());
        minEigen = std::min(minEigen, runMinEigen);
    }
    if (csv) {
        std::fclose(csv);
    }

    const Stats ex = describe(allDx);
    const Stats ey = describe(allDy);
    const Stats eth = describe(allDth);
    if (ex.n == 0) {
        return 1;
    }
    const Stats nx = describe(sdDx);
    const Stats ny = describe(sdDy);
    const Stats nth = describe(sdDth);
    const Stats nisAll = describe(allNis);
    const Stats nisRawAll = describe(allNisRaw);
    const Stats statAll = describe(allStatic);

    std::printf("\nall runs: error rms x %.3f y %.3f in, theta %.3f deg (noise alone %.3f %.3f in, %.3f deg)\n", ex.rms,
                ey.rms, toDeg(eth.rms), nx.rms, ny.rms, toDeg(nth.rms));
    std::printf("mean bias x %+.3f y %+.3f in, theta %+.3f deg\n", ex.mean, ey.mean, toDeg(eth.mean));
    std::printf("NIS mean (consistent is 3, one per pose DOF): unfloored s2*H^-1 %.2f, floored as submitted %.2f\n",
                nisRawAll.mean, nisAll.mean);

    std::printf("\nconstants:\n");
    suggest("LIDAR_COV_FLOOR_XY_IN", LIDAR_COV_FLOOR_XY_IN, std::max(ex.rms, ey.rms),
            "rms error with taping bias, the noise-alone value is the lower bound");
    suggest("LIDAR_COV_FLOOR_RAD", LIDAR_COV_FLOOR_RAD, eth.rms, "rms heading error");
    std::printf("  %-34s keep at or below LIDAR_COV_FLOOR_XY_IN / _RAD (EKF branch)\n", "FULL_EKF_ICP_MIN_*");
    if (nisRawAll.n > 0) {
        std::printf("  %-34s %.2f  ICP's s2*H^-1 is this many times too small (unfloored NIS / 3), above 1 means the floors carry it\n",
                    "covariance scale", nisRawAll.mean / 3.0);
    }
    if (nisAll.n > 0 && nisAll.mean > 3.0) {
        std::printf("  WARNING: the floored covariance is still overconfident (NIS %.2f), raise the floors\n", nisAll.mean);
    }
    suggest("LIDAR_GATE_MIN_STATIC", LIDAR_GATE_MIN_STATIC, std::floor(0.5 * statAll.p05),
            "half the 5th percentile of static matches on good fits");
    suggest("LIDAR_GATE_MIN_EIGEN_RATIO", LIDAR_GATE_MIN_EIGEN_RATIO, std::min(LIDAR_GATE_MIN_EIGEN_RATIO, minEigen * 0.1),
            "keep under a tenth of the weakest good ratio, record a long-wall pose to find the weak end");
    std::printf("  %-34s now %-10.4g  weakest ratio seen %.3g, below it a direction gets inflated\n",
                "LIDAR_DEGENERATE_EIGEN_RATIO", LIDAR_DEGENERATE_EIGEN_RATIO, minEigen);

    // if every pose leans the same way the map or the venue walls may be off
    if (std::abs(ex.mean) > 2.0 * nx.rms + 0.25 || std::abs(ey.mean) > 2.0 * ny.rms + 0.25) {
        std::printf("\nNOTE: the poses share a bias. Recheck the tape, then the wall offsets in config/field_overrides/\n");
    }
    return 0;
}

int cmdConverge(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    if (!runs) {
        return 1;
    }
    IcpBench bench(opts);
    const std::size_t perRun = static_cast<std::size_t>(opts.number("sweeps-per-run", 5.0));
    const double maxIn = opts.number("max-in", 18.0);
    const double maxDeg = opts.number("max-deg", 30.0);
    const double tolIn = opts.number("tol-in", 1.0);
    const double tolRad = toRad(opts.number("tol-deg", 1.0));
    const double tau0 = opts.number("tau0", LIDAR_TAU_0);

    // offset grid: distances, heading sizes (both signs) and 8 directions
    std::vector<double> dists;
    for (const double d : {0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 15.0, 18.0, 24.0}) {
        if (d <= maxIn) {
            dists.push_back(d);
        }
    }
    std::vector<double> heads;
    for (const double h : {0.0, 5.0, 10.0, 15.0, 20.0, 30.0, 45.0}) {
        if (h <= maxDeg) {
            heads.push_back(h);
        }
    }

    // successes and wrong-but-converged counts per distance and heading, for both modes
    const std::size_t nd = dists.size();
    const std::size_t nh = heads.size();
    std::vector<int> trials(nd * nh, 0);
    std::vector<int> okTrack(nd * nh, 0);
    std::vector<int> okWarm(nd * nh, 0);
    std::vector<int> wrongTrack(nd * nh, 0);
    std::vector<int> wrongWarm(nd * nh, 0);

    for (const Run* run : posedRuns(*runs)) {
        const Icp* icp = bench.icpFor(*run);
        if (!icp) {
            return 1;
        }
        const Pose truth = *bench.sensorTruth(*run);

        for (const std::size_t s : pickSweeps(run->sweeps.size(), perRun)) {
            const std::vector<Eigen::Vector2d> points = bench.frame(*run, run->sweeps[s]);

            // the sweep's own answer from the taped pose, so tape error doesn't count as a miss
            const Pose ref = settledFit(*icp, points, truth, LIDAR_TAU_MIN).pose;
            const auto hit = [&](const IcpResult& r) {
                const Eigen::Vector3d e = poseError(r.pose, ref);
                return std::hypot(e.x(), e.y()) <= tolIn && std::abs(e.z()) <= tolRad;
            };

            for (std::size_t di = 0; di < nd; ++di) {
                for (std::size_t hi = 0; hi < nh; ++hi) {
                    const int dirs = dists[di] == 0.0 ? 1 : 8;
                    const int signs = heads[hi] == 0.0 ? 1 : 2;
                    for (int dir = 0; dir < dirs; ++dir) {
                        for (int sign = 0; sign < signs; ++sign) {
                            // guess moved by this distance in this direction and turned by this heading
                            const double a = dir * utils::PI / 4.0;
                            const double dh = toRad(heads[hi]) * (sign == 0 ? 1.0 : -1.0);
                            const Pose guess{ref.x + dists[di] * std::cos(a), ref.y + dists[di] * std::sin(a),
                                             utils::wrapAngle(ref.theta + dh)};

                            // first frame at tau0, and the warm-up's wide then refine
                            const IcpResult track = icp->align(points, guess, tau0, tau0 / 3.0);
                            const IcpResult warm = settledFit(*icp, points, guess, tau0);
                            const std::size_t k = di * nh + hi;
                            ++trials[k];
                            okTrack[k] += hit(track) ? 1 : 0;
                            okWarm[k] += hit(warm) ? 1 : 0;
                            wrongTrack[k] += (!hit(track) && track.converged) ? 1 : 0;
                            wrongWarm[k] += (!hit(warm) && warm.converged) ? 1 : 0;
                        }
                    }
                }
            }
        }
    }

    if (trials.empty() || trials[0] == 0) {
        return 1;
    }

    // one table of success percentages per mode, rows distance and columns heading
    const auto table = [&](const char* title, const std::vector<int>& ok, const std::vector<int>& wrong) {
        std::printf("\n%s: %% pulled in to within %.1f in and %.1f deg (wrong-but-converged %% in brackets)\n", title, tolIn,
                    toDeg(tolRad));
        std::printf("%8s", "in\\deg");
        for (const double h : heads) {
            std::printf(" %11.0f", h);
        }
        std::printf("\n");
        for (std::size_t di = 0; di < nd; ++di) {
            std::printf("%8.0f", dists[di]);
            for (std::size_t hi = 0; hi < nh; ++hi) {
                const std::size_t k = di * nh + hi;
                std::printf("   %3.0f [%3.0f]", 100.0 * ok[k] / trials[k], 100.0 * wrong[k] / trials[k]);
            }
            std::printf("\n");
        }
    };
    table("first frame (align at LIDAR_TAU_0)", okTrack, wrongTrack);
    table("warm-up (wide, then LIDAR_TAU_0)", okWarm, wrongWarm);

    // basin: the largest distance with no heading error, and largest heading with no distance error, at >= 95%
    const auto basin = [&](const std::vector<int>& ok) {
        double xy = 0.0;
        double th = 0.0;
        for (std::size_t di = 0; di < nd; ++di) {
            if (ok[di * nh] >= 0.95 * trials[di * nh]) {
                xy = dists[di];
            }
            else {
                break;
            }
        }
        for (std::size_t hi = 0; hi < nh; ++hi) {
            if (ok[hi] >= 0.95 * trials[hi]) {
                th = heads[hi];
            }
            else {
                break;
            }
        }
        return std::make_pair(xy, th);
    };
    const auto [trackXy, trackTh] = basin(okTrack);
    const auto [warmXy, warmTh] = basin(okWarm);
    std::printf("\nbasin at >= 95%%: first frame %.0f in / %.0f deg, warm-up %.0f in / %.0f deg\n", trackXy, trackTh, warmXy,
                warmTh);

    std::printf("\nconstants:\n");
    suggest("LIDAR_GATE_MAX_CORRECTION_IN", LIDAR_GATE_MAX_CORRECTION_IN, warmXy,
            "corrections past the warm-up basin are likely wrong fits");
    suggest("LIDAR_GATE_MAX_CORRECTION_RAD", LIDAR_GATE_MAX_CORRECTION_RAD, toRad(warmTh), "same for heading");
    suggest("LIDAR_RELOC_STEP_IN", LIDAR_RELOC_STEP_IN, warmXy * std::sqrt(2.0),
            "every point within the basin of a seed, basin * sqrt(2)");
    suggest("LIDAR_RELOC_STEP_RAD", LIDAR_RELOC_STEP_RAD, 2.0 * toRad(warmTh), "twice the heading basin");
    std::printf("  %-34s now %-10.4g  first-frame basin %.0f in, a guess further off than this needs the warm-up\n",
                "LIDAR_TAU_0", LIDAR_TAU_0, trackXy);
    return 0;
}

int cmdTiming(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    if (!runs) {
        return 1;
    }
    IcpBench bench(opts);
    const std::size_t perRun = static_cast<std::size_t>(opts.number("sweeps-per-run", 0.0));
    const double tau = LIDAR_TAU_MIN;

    std::vector<double> tVoxel;
    std::vector<double> tTrack;
    std::vector<double> tHeading;
    std::vector<double> tWide;
    std::vector<double> tSeed;
    std::vector<double> iterations;
    std::vector<double> pointsIn;

    for (const Run* run : posedRuns(*runs)) {
        const Icp* icp = bench.icpFor(*run);
        if (!icp) {
            return 1;
        }
        const Pose truth = *bench.sensorTruth(*run);

        for (const std::size_t s : pickSweeps(run->sweeps.size(), perRun)) {
            // conversion and both voxel passes
            auto start = std::chrono::steady_clock::now();
            const std::vector<Eigen::Vector2d> points = bench.frame(*run, run->sweeps[s]);
            tVoxel.push_back(microsSince(start));
            pointsIn.push_back(static_cast<double>(points.size()));

            // a normal frame's ICP from a close guess
            const Pose guess{truth.x + 1.0, truth.y - 1.0, utils::wrapAngle(truth.theta + 0.01)};
            start = std::chrono::steady_clock::now();
            const IcpResult result = icp->align(points, guess, tau, tau / 3.0);
            tTrack.push_back(microsSince(start));
            iterations.push_back(result.iterations);

            // heading check: the guess turned 90, 180 and 270 deg
            start = std::chrono::steady_clock::now();
            for (int k = 1; k <= 3; ++k) {
                icp->align(points, Pose{guess.x, guess.y, utils::wrapAngle(guess.theta + k * utils::PI / 2.0)}, tau, tau / 3.0);
            }
            tHeading.push_back(microsSince(start));

            // wide retry: wide, refine, and the anchored refine
            start = std::chrono::steady_clock::now();
            const Pose wide = icp->align(points, guess, LIDAR_RELOC_TAU_IN, LIDAR_RELOC_SIGMA_IN).pose;
            icp->align(points, wide, tau, tau / 3.0);
            icp->align(points, result.pose, tau, tau / 3.0);
            tWide.push_back(microsSince(start));

            // seed search: 26 seeds around the guess, each wide then refined
            start = std::chrono::steady_clock::now();
            for (int i = -1; i <= 1; ++i) {
                for (int j = -1; j <= 1; ++j) {
                    for (int k = -1; k <= 1; ++k) {
                        if (i == 0 && j == 0 && k == 0) {
                            continue;
                        }
                        const Pose seed{guess.x + i * LIDAR_RELOC_STEP_IN, guess.y + j * LIDAR_RELOC_STEP_IN,
                                        utils::wrapAngle(guess.theta + k * LIDAR_RELOC_STEP_RAD)};
                        const IcpResult coarse = icp->align(points, seed, LIDAR_RELOC_TAU_IN, LIDAR_RELOC_SIGMA_IN);
                        icp->align(points, coarse.pose, tau, tau / 3.0);
                    }
                }
            }
            tSeed.push_back(microsSince(start));
        }
    }

    if (tTrack.empty()) {
        return 1;
    }

    // one line per step in milliseconds
    const auto row = [](const char* name, const std::vector<double>& us) {
        const Stats s = describe(us);
        std::printf("%-26s %8.2f %8.2f %8.2f\n", name, s.p50 / 1000.0, s.p95 / 1000.0, s.max / 1000.0);
        return s;
    };
    std::printf("%zu frames, P_hat points p50 %.0f\n\n%-26s %8s %8s %8s\n", tTrack.size(), describe(pointsIn).p50, "step (ms)",
                "p50", "p95", "max");
    const Stats voxel = row("convert + voxel", tVoxel);
    const Stats track = row("ICP (normal frame)", tTrack);
    const Stats heading = row("heading check (3 ICP)", tHeading);
    const Stats wide = row("wide retry (3 ICP)", tWide);
    const Stats seed = row("seed search (52 ICP)", tSeed);
    const Stats iters = describe(iterations);

    // worst normal frame does every check at once
    const double worstFrame = voxel.max + track.max + heading.max + wide.max;
    struct rusage usage {};
    getrusage(RUSAGE_SELF, &usage);

    std::printf("\nworst normal frame (voxel + ICP + heading check + wide retry): %.1f ms of a %.0f ms sweep\n",
                worstFrame / 1000.0, LIDAR_SWEEP_US / 1000.0);
    std::printf("seed search max %.1f ms, about %.0f sweeps without frames while it runs\n", seed.max / 1000.0,
                std::ceil(seed.max / LIDAR_SWEEP_US));
    std::printf("ICP iterations p95 %.0f, max %.0f of LIDAR_ICP_MAX_ITERS %d\n", iters.p95, iters.max, LIDAR_ICP_MAX_ITERS);
    std::printf("peak memory %.1f MB\n", usage.ru_maxrss / 1024.0);

    std::printf("\nconstants:\n");
    if (worstFrame > LIDAR_SWEEP_US) {
        std::printf("  WARNING: the worst normal frame is longer than a sweep, frames will be skipped\n");
    }
    std::printf("  %-34s now %-10d  %s\n", "LIDAR_RELOC_ENABLED", LIDAR_RELOC_ENABLED ? 1 : 0,
                seed.max < 3.0 * LIDAR_SWEEP_US ? "search fits in 3 sweeps, ok to turn on" : "search is long, leave it off or shrink the seed grid");
    suggest("LIDAR_ICP_MAX_ITERS", LIDAR_ICP_MAX_ITERS, std::max(10.0, std::ceil(1.5 * iters.p95)),
            iters.max >= LIDAR_ICP_MAX_ITERS ? "some frames hit the cap" : "1.5x the p95 iterations");
    std::printf("\nrun this on the Nano for the real numbers, the desktop is several times faster\n");
    return 0;
}

int cmdVoxel(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    if (!runs) {
        return 1;
    }
    IcpBench bench(opts);
    const std::size_t perRun = static_cast<std::size_t>(opts.number("sweeps-per-run", 10.0));
    const double offsetIn = opts.number("offset-in", 2.0);
    const double offsetRad = toRad(opts.number("offset-deg", 2.0));

    // each setting's results
    struct Row {
        double v;
        double alpha;
        double beta;
        double rmsXy;
        double rmsTh;
        double fails;
        double points;
        double ms;
    };
    std::vector<Row> rows;
    const std::vector<const Run*> posed = posedRuns(*runs);

    for (const double v : {1.0, 1.5, 2.0, 2.5, 3.0}) {
        for (const double alpha : {0.5, 0.75, 1.0}) {
            for (const double beta : {1.0, 1.5, 2.0}) {
                double sumXy = 0.0;
                double sumTh = 0.0;
                double sumPoints = 0.0;
                double sumUs = 0.0;
                int fails = 0;
                int n = 0;

                for (const Run* run : posed) {
                    const Icp* icp = bench.icpFor(*run);
                    if (!icp) {
                        return 1;
                    }
                    const Pose truth = *bench.sensorTruth(*run);

                    for (const std::size_t s : pickSweeps(run->sweeps.size(), perRun)) {
                        // downsample with this setting and align from a guess a little off
                        auto start = std::chrono::steady_clock::now();
                        const std::vector<Eigen::Vector2d> points = icpCloud(bench.raw(*run, run->sweeps[s]), v, alpha, beta);
                        const Pose guess{truth.x + offsetIn / std::sqrt(2.0), truth.y + offsetIn / std::sqrt(2.0),
                                         utils::wrapAngle(truth.theta + offsetRad)};
                        const IcpResult r = icp->align(points, guess, LIDAR_TAU_0, LIDAR_TAU_0 / 3.0);
                        sumUs += microsSince(start);

                        const Eigen::Vector3d e = poseError(r.pose, truth);
                        const double exy = std::hypot(e.x(), e.y());
                        sumXy += exy * exy;
                        sumTh += e.z() * e.z();
                        sumPoints += points.size();
                        fails += exy > 3.0 ? 1 : 0;
                        ++n;
                    }
                }
                if (n == 0) {
                    return 1;
                }
                rows.push_back({v, alpha, beta, std::sqrt(sumXy / n), std::sqrt(sumTh / n), 100.0 * fails / n, sumPoints / n,
                                sumUs / n / 1000.0});
            }
        }
    }

    // fewest failures, then smallest error, then fastest
    std::sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) {
        return std::tie(a.fails, a.rmsXy, a.ms) < std::tie(b.fails, b.rmsXy, b.ms);
    });

    std::printf("%5s %6s %5s %8s %9s %7s %7s %8s\n", "v", "alpha", "beta", "rms xy", "rms deg", "fail%", "points", "ms");
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const Row& r = rows[i];
        const bool current = r.v == LIDAR_VOXEL_IN && r.alpha == LIDAR_VOXEL_ALPHA && r.beta == LIDAR_VOXEL_BETA;
        if (i < 12 || current) {
            std::printf("%5.2f %6.2f %5.2f %8.3f %9.3f %7.1f %7.0f %8.3f%s\n", r.v, r.alpha, r.beta, r.rmsXy, toDeg(r.rmsTh),
                        r.fails, r.points, r.ms, current ? "   <- constants.h now" : "");
        }
    }
    std::printf("\nstatic scans only, check the pick again on motion logs. LIDAR_VOXEL_BETA must stay in [1, 2]\n");
    return 0;
}

int cmdMount(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    if (!runs) {
        return 1;
    }
    IcpBench bench(opts);
    const std::size_t perRun = static_cast<std::size_t>(opts.number("sweeps-per-run", 10.0));
    const double tau = opts.number("tau", LIDAR_TAU_MIN);
    const int passes = std::max(1, static_cast<int>(opts.number("passes", 2.0)));

    // robot-pose runs with a taped pose, grouped by sensor id
    std::map<int, std::vector<const Run*>> bySensor;
    for (const Run* run : posedRuns(*runs)) {
        if (!isRobotPose(*run)) {
            std::printf("%s: taped at the sensor, not the robot (no robot_pose=1), skipped\n", run->name().c_str());
            continue;
        }
        bySensor[static_cast<int>(run->meta.number("sensor").value_or(0.0))].push_back(run);
    }
    if (bySensor.empty()) {
        std::fprintf(stderr, "no robot-pose runs, record them with robot_pose=1\n");
        return 1;
    }

    for (const auto& [sensor, sensorRuns] : bySensor) {
        // each run's mount, the median over its sweeps
        struct RunMount {
            const Run* run;
            std::size_t n;
            std::size_t converged;
            Pose mount;
        };
        std::vector<RunMount> perRunMounts;

        // start from the constants or the --mount-* flags, then again from the last pass's answer
        Pose mount = bench.mountFor(*sensorRuns.front());
        for (int pass = 0; pass < passes; ++pass) {
            perRunMounts.clear();
            for (const Run* run : sensorRuns) {
                const Icp* icp = bench.icpFor(*run);
                if (!icp) {
                    return 1;
                }
                const Pose robot = *truthPose(*run);
                const Pose guess = se2::compose(robot, mount);

                // the sensor's field pose by ICP, and the mount that puts it there from the taped robot pose
                std::vector<double> mx;
                std::vector<double> my;
                std::vector<double> mpsi;
                std::size_t n = 0;
                for (const std::size_t s : pickSweeps(run->sweeps.size(), perRun)) {
                    ++n;
                    const IcpResult result = settledFit(*icp, bench.frame(*run, run->sweeps[s]), guess, tau);
                    if (!result.converged) {
                        continue;
                    }
                    const Pose m = se2::between(robot, result.pose);
                    mx.push_back(m.x);
                    my.push_back(m.y);
                    // heading as an offset from the current mount so the median doesn't straddle ±180 deg
                    mpsi.push_back(utils::wrapAngle(m.theta - mount.theta));
                }
                if (mx.empty()) {
                    std::printf("%s: no sweep converged, skipped\n", run->name().c_str());
                    continue;
                }
                perRunMounts.push_back({run, n, mx.size(),
                                        Pose{describe(mx).p50, describe(my).p50, utils::wrapAngle(mount.theta + describe(mpsi).p50)}});
            }
            if (perRunMounts.empty()) {
                std::fprintf(stderr, "sensor %d: no run converged\n", sensor);
                return 1;
            }

            // the mount is the mean over runs, heading averaged as offsets from the current mount
            double sumX = 0.0;
            double sumY = 0.0;
            double sumPsi = 0.0;
            for (const RunMount& r : perRunMounts) {
                sumX += r.mount.x;
                sumY += r.mount.y;
                sumPsi += utils::wrapAngle(r.mount.theta - mount.theta);
            }
            const double count = static_cast<double>(perRunMounts.size());
            mount = Pose{sumX / count, sumY / count, utils::wrapAngle(mount.theta + sumPsi / count)};
        }

        // per run table, each run's mount and how far it is from the mean
        std::printf("\nsensor %d, %zu runs\n%-28s %4s %5s %8s %8s %8s %7s %7s %7s\n", sensor, perRunMounts.size(), "run", "n",
                    "conv", "x in", "y in", "psi deg", "dx", "dy", "dpsi");
        std::vector<double> dx;
        std::vector<double> dy;
        std::vector<double> dpsi;
        std::vector<int> headings;
        for (const RunMount& r : perRunMounts) {
            const double ex = r.mount.x - mount.x;
            const double ey = r.mount.y - mount.y;
            const double epsi = utils::wrapAngle(r.mount.theta - mount.theta);
            dx.push_back(ex);
            dy.push_back(ey);
            dpsi.push_back(epsi);
            std::printf("%-28s %4zu %4.0f%% %+8.3f %+8.3f %+8.3f %+7.3f %+7.3f %+7.3f\n", r.run->name().c_str(), r.n,
                        100.0 * r.converged / std::max<std::size_t>(1, r.n), r.mount.x, r.mount.y, toDeg(r.mount.theta), ex,
                        ey, toDeg(epsi));

            // taped headings to the nearest 45 deg
            const int heading = static_cast<int>(std::lround(toDeg(truthPose(*r.run)->theta) / 45.0)) % 8;
            if (std::find(headings.begin(), headings.end(), (heading + 8) % 8) == headings.end()) {
                headings.push_back((heading + 8) % 8);
            }
        }

        // spread between runs, and the standard error of the mean
        const Stats sx = describe(dx);
        const Stats sy = describe(dy);
        const Stats spsi = describe(dpsi);
        const double root = std::sqrt(static_cast<double>(perRunMounts.size()));
        std::printf("\nmount: x %+.3f in, y %+.3f in, psi %+.3f deg (%.5f rad)\n", mount.x, mount.y, toDeg(mount.theta),
                    mount.theta);
        std::printf("spread between runs: x %.3f in, y %.3f in, psi %.3f deg. standard error: x %.3f in, y %.3f in, psi %.3f deg\n",
                    sx.std, sy.std, toDeg(spsi.std), sx.std / root, sy.std / root, toDeg(spsi.std) / root);

        // if there are too few runs or headings, or the runs disagree, say so
        if (perRunMounts.size() < 3) {
            std::printf("WARNING: fewer than 3 runs, record more robot poses before trusting this\n");
        }
        if (headings.size() < 2) {
            std::printf("WARNING: every run has the same heading, so tape error in the robot pose looks like mount error. "
                        "record poses at 2 or more headings\n");
        }
        if (sx.std > 0.5 || sy.std > 0.5 || toDeg(spsi.std) > 0.5) {
            std::printf("WARNING: runs disagree by more than 0.5 in or 0.5 deg, recheck the tape on the runs with the largest dx, dy, dpsi\n");
        }

        std::printf("\nconstants:\n");
        const bool second = sensor == 1;
        suggest(second ? "LIDAR_1_X_IN" : "LIDAR_0_X_IN", second ? LIDAR_1_X_IN : LIDAR_0_X_IN, mount.x, "mean over runs");
        suggest(second ? "LIDAR_1_Y_IN" : "LIDAR_0_Y_IN", second ? LIDAR_1_Y_IN : LIDAR_0_Y_IN, mount.y, "mean over runs");
        suggest(second ? "LIDAR_1_PSI_RAD" : "LIDAR_0_PSI_RAD", second ? LIDAR_1_PSI_RAD : LIDAR_0_PSI_RAD, mount.theta,
                "mount yaw plus the C1 zero offset");
    }
    return 0;
}

namespace {

/**
 * @brief Text as a JSON string, quotes and control characters escaped.
 *
 * @param text Text to quote.
 * @return std::string The quoted string.
 */
std::string jsonString(const std::string& text) {
    std::string out = "\"";
    for (const char c : text) {
        if (c == '"' || c == '\\') {
            out += '\\';
            out += c;
        }
        else if (static_cast<unsigned char>(c) < 0x20) {
            char buf[8];
            std::snprintf(buf, sizeof(buf), "\\u%04x", c);
            out += buf;
        }
        else {
            out += c;
        }
    }
    return out + "\"";
}

/**
 * @brief Writes a pose as a JSON object.
 *
 * @param pose The pose.
 */
void printPose(const Pose& pose) {
    std::printf("{\"x\":%.3f,\"y\":%.3f,\"th\":%.6f", pose.x, pose.y, pose.theta);
}

}

int cmdView(const Options& opts) {
    // one run only
    if (opts.runs.size() != 1) {
        std::fprintf(stderr, "view takes one run folder\n");
        return 2;
    }
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    if (!runs) {
        return 1;
    }
    const Run& run = runs->front();
    IcpBench bench(opts);
    const std::size_t maxSweeps = static_cast<std::size_t>(opts.number("max-sweeps", 300.0));
    const std::optional<Pose> truth = bench.sensorTruth(run);

    // the map slice at the run's height
    const StaticLayer* map = bench.mapFor(run);
    const Icp* icp = bench.icpFor(run);

    std::printf("{\"run\":%s,\"meta\":{", jsonString(run.name()).c_str());
    bool first = true;
    for (const auto& [key, value] : run.meta.values) {
        std::printf("%s%s:%s", first ? "" : ",", jsonString(key).c_str(), jsonString(value).c_str());
        first = false;
    }
    std::printf("},\"totalSweeps\":%zu,\"truth\":", run.sweeps.size());
    if (truth) {
        printPose(*truth);
        std::printf("}");
    }
    else {
        std::printf("null");
    }

    // map points, field frame
    std::printf(",\"map\":[");
    if (map) {
        const std::vector<Eigen::Vector2d>& points = map->points();
        for (std::size_t i = 0; i < points.size(); ++i) {
            std::printf("%s[%.2f,%.2f]", i ? "," : "", points[i].x(), points[i].y());
        }
    }

    // each picked sweep: its points with the sensor at the origin, and the settled ICP fit from the taped pose
    std::printf("],\"sweeps\":[");
    const std::vector<std::size_t> picked = pickSweeps(run.sweeps.size(), maxSweeps);
    for (std::size_t k = 0; k < picked.size(); ++k) {
        const SweepRecord& sweep = run.sweeps[picked[k]];
        std::printf("%s{\"i\":%llu,\"t\":%llu,\"pts\":[", k ? "," : "", static_cast<unsigned long long>(sweep.index),
                    static_cast<unsigned long long>(sweep.tStartUs));
        const std::vector<Eigen::Vector2d> points = bench.raw(run, sweep);
        for (std::size_t i = 0; i < points.size(); ++i) {
            std::printf("%s[%.2f,%.2f]", i ? "," : "", points[i].x(), points[i].y());
        }
        std::printf("],\"icp\":");

        // if there's a taped pose and a map fit from it
        if (truth && icp) {
            const IcpResult r = settledFit(*icp, bench.frame(run, sweep), *truth, LIDAR_TAU_MIN);
            printPose(r.pose);
            std::printf(",\"conv\":%s,\"stat\":%d,\"corr\":%d,\"res\":%.4f}", r.converged ? "true" : "false",
                        r.staticCorrespondences, r.correspondences, r.meanResidual);
        }
        else {
            std::printf("null");
        }
        std::printf("}");
    }
    std::printf("]}\n");
    return 0;
}
