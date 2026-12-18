#pragma once

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "benchCommon.hpp"
#include "config/constants/lidarConstants.hpp"
#include "localization/ekf/se2.hpp"
#include "mapping/staticLayer.hpp"
#include "perception/lidar/icp.hpp"

#ifndef LIDAR_BENCH_DEFAULT_MAP
#define LIDAR_BENCH_DEFAULT_MAP LIDAR_STATIC_MAP_FILE
#endif

/**
 * @brief Static maps by scan height, loaded once each, and the settings every ICP subcommand shares.
 */
class IcpBench {
public:
    /**
     * @brief Reads the shared flags.
     *
     * @param opts Parsed command line: --map, --venue, --height, --psi-deg, --rmin, --rmax, --mount-x, --mount-y,
     * --mount-psi-deg, --mount-a, --mount-b, --masks-deg, --masks-deg-1, --footprint, --footprint-margin.
     */
    explicit IcpBench(const Options& opts)
        : m_mapFile(opts.text("map", LIDAR_BENCH_DEFAULT_MAP)),
          m_venueFile(opts.text("venue", LIDAR_STATIC_VENUE_FILE)),
          m_height(opts.maybe("height")),
          m_psiRad(toRad(opts.number("psi-deg", 0.0))),
          m_rMin(opts.number("rmin", LIDAR_R_MIN_IN)),
          m_rMax(opts.number("rmax", LIDAR_R_MAX)),
          m_mountX(opts.maybe("mount-x")),
          m_mountY(opts.maybe("mount-y")),
          m_mountPsiDeg(opts.maybe("mount-psi-deg")),
          m_mountA(mountFlag(opts, "mount-a")),
          m_mountB(mountFlag(opts, "mount-b")),
          m_masks(parseMasks(opts.text("masks-deg", ""))),
          m_masks1(opts.has("masks-deg-1") ? parseMasks(opts.text("masks-deg-1", "")) : m_masks),
          m_footprint(footprintFrom(opts)) {}

    /**
     * @brief The bearing masks for a run's sensor: --masks-deg-1 for sensor B if given, --masks-deg otherwise.
     *
     * @param run The run, its sensor key picks the masks.
     * @return const std::vector<BearingMask>& The masks, empty if none were given.
     */
    const std::vector<BearingMask>& masksFor(const Run& run) const {
        return run.sensor() == 1 ? m_masks1 : m_masks;
    }

    /**
     * @brief The footprint from --footprint or LIDAR_FOOTPRINT_*.
     *
     * @return const Footprint& The footprint.
     */
    const Footprint& footprint() const {
        return m_footprint;
    }

    /**
     * @brief Whether the robot's self-filter drops a return: a masked bearing or a point inside the footprint.
     *
     * @param run The run, its sensor key picks the masks.
     * @param point The return.
     * @return bool true if it's dropped.
     */
    bool selfHit(const Run& run, const BenchPoint& point) const {
        for (const BearingMask& mask : masksFor(run)) {
            if (inMask(point.bearingRad, mask)) {
                return true;
            }
        }
        return insideFootprint(m_footprint, robotPoint(mountFor(run), point));
    }

    /**
     * @brief Whether a return is inside the range limits, the check sensorPoints() makes.
     *
     * @param point The return.
     * @return bool true if it's kept.
     */
    bool inRange(const BenchPoint& point) const {
        return std::isfinite(point.rangeIn) && point.rangeIn >= m_rMin && point.rangeIn <= m_rMax;
    }

    /**
     * @brief For each point of unfiltered(), whether the self-filter drops it.
     *
     * @param run The run the sweep is from.
     * @param sweep Recorded sweep.
     * @return std::vector<bool> One entry per point, all false if the sensor wasn't on the robot.
     */
    std::vector<bool> selfFlags(const Run& run, const SweepRecord& sweep) const {
        std::vector<bool> flags;
        for (const BenchPoint& p : sweep.points) {
            if (inRange(p)) {
                flags.push_back(isOnRobot(run) && selfHit(run, p));
            }
        }
        return flags;
    }

    /**
     * @brief The sensor's mount for a run: --mount-a or --mount-b for its sensor if given, else --mount-x, --mount-y
     * and --mount-psi-deg where given, LIDAR_0_* or LIDAR_1_* by the run's sensor (A or B) for the rest.
     *
     * @param run The run, its sensor key picks the constants.
     * @return Pose Sensor pose in the robot frame: x right, y forward (in), yaw CW+ (rad).
     */
    Pose mountFor(const Run& run) const {
        const bool second = run.sensor() == 1;
        // if this sensor has its own --mount-a or --mount-b use it whole
        const std::optional<Pose>& perSensor = second ? m_mountB : m_mountA;
        if (perSensor) {
            return *perSensor;
        }
        return Pose{m_mountX.value_or(second ? LIDAR_1_X_IN : LIDAR_0_X_IN),
                    m_mountY.value_or(second ? LIDAR_1_Y_IN : LIDAR_0_Y_IN),
                    m_mountPsiDeg ? toRad(*m_mountPsiDeg) : (second ? LIDAR_1_PSI_RAD : LIDAR_0_PSI_RAD)};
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
     * @brief Static-only ICP on the slice at a height, loading it the first time.
     *
     * @param height Scan height (in).
     * @return const Icp* Nothing if the map didn't load.
     */
    const Icp* icpAt(double height) {
        return sliceAt(height).icp.get();
    }

    /**
     * @brief The static map slice at a height, loading it the first time.
     *
     * @param height Scan height (in).
     * @return const StaticLayer* Nothing if the map didn't load.
     */
    const StaticLayer* mapAt(double height) {
        return sliceAt(height).map.get();
    }

    /**
     * @brief icpAt() for a run's scan height: --height, else the run's height_in, else LIDAR_0_HEIGHT_IN for sensor A
     * or LIDAR_1_HEIGHT_IN for B.
     *
     * @param run The run.
     * @return const Icp* Nothing if the map didn't load.
     */
    const Icp* icpFor(const Run& run) {
        return icpAt(heightFor(run));
    }

    /**
     * @brief mapAt() for a run's scan height, picked like icpFor().
     *
     * @param run The run.
     * @return const StaticLayer* Nothing if the map didn't load.
     */
    const StaticLayer* mapFor(const Run& run) {
        return mapAt(heightFor(run));
    }

    /**
     * @brief A sweep's points as the pipeline's P_hat, with the lidarConstants.hpp voxel settings.
     *
     * @param run The run the sweep is from.
     * @param sweep Recorded sweep.
     * @return std::vector<Eigen::Vector2d> Points with the sensor at the origin (in).
     */
    std::vector<Eigen::Vector2d> frame(const Run& run, const SweepRecord& sweep) const {
        return icpCloud(raw(run, sweep), LIDAR_VOXEL_IN, LIDAR_VOXEL_ALPHA, LIDAR_VOXEL_BETA);
    }

    /**
     * @brief unfiltered() less the returns the robot's self-filter drops, if the sensor was on the robot.
     *
     * @param run The run the sweep is from.
     * @param sweep Recorded sweep.
     * @return std::vector<Eigen::Vector2d> Points with the sensor at the origin (in).
     */
    std::vector<Eigen::Vector2d> raw(const Run& run, const SweepRecord& sweep) const {
        const std::vector<bool> self = selfFlags(run, sweep);
        const std::vector<Eigen::Vector2d> all = unfiltered(run, sweep);
        std::vector<Eigen::Vector2d> kept;
        for (std::size_t i = 0; i < all.size(); ++i) {
            if (!self[i]) {
                kept.push_back(all[i]);
            }
        }
        return kept;
    }

    /**
     * @brief A sweep's points before downsampling, turned by --psi-deg. If the sensor was on the robot they aren't
     * turned, since the mount's psi is in sensorTruth().
     *
     * @param run The run the sweep is from.
     * @param sweep Recorded sweep.
     * @return std::vector<Eigen::Vector2d> Points with the sensor at the origin (in).
     */
    std::vector<Eigen::Vector2d> unfiltered(const Run& run, const SweepRecord& sweep) const {
        return sensorPoints(sweep, isOnRobot(run) ? 0.0 : m_psiRad, m_rMin, m_rMax);
    }

private:
    /**
     * @brief Reads a per-sensor mount flag written as "x,y,deg".
     *
     * @param opts Parsed command line.
     * @param key Flag name without the dashes.
     * @return std::optional<Pose> Nothing if the flag is missing. If it isn't three numbers the program stops with
     * exit code 2, a wrong first guess would otherwise run on silently.
     */
    static std::optional<Pose> mountFlag(const Options& opts, const std::string& key) {
        if (!opts.has(key)) {
            return std::nullopt;
        }

        // x and y in inches, psi in degrees turned to radians
        double v[3] = {};
        char extra = 0;
        const std::string text = opts.text(key, "");
        if (std::sscanf(text.c_str(), "%lf,%lf,%lf%c", &v[0], &v[1], &v[2], &extra) != 3) {
            std::fprintf(stderr, "--%s is x,y,deg, got \"%s\"\n", key.c_str(), text.c_str());
            std::exit(2);
        }
        return Pose{v[0], v[1], toRad(v[2])};
    }

    /**
     * @brief One loaded slice and the ICP that searches it.
     */
    struct Slice {
        std::unique_ptr<StaticLayer> map; ///< the slice, null if it didn't load
        std::unique_ptr<Icp> icp; ///< static-only ICP on it
    };

    /**
     * @brief The scan height a run is fitted at.
     *
     * @param run The run.
     * @return double --height, else the run's height_in, else LIDAR_0_HEIGHT_IN for sensor A or LIDAR_1_HEIGHT_IN
     *         for B (in).
     */
    double heightFor(const Run& run) const {
        const double sensorHeight = run.sensor() == 1 ? LIDAR_1_HEIGHT_IN : LIDAR_0_HEIGHT_IN;
        return m_height.value_or(run.meta.number("height_in").value_or(sensorHeight));
    }

    /**
     * @brief The slice and ICP at a height, loading them the first time.
     *
     * @param height Scan height (in).
     * @return Slice& Its map and icp are null if the map didn't load.
     */
    Slice& sliceAt(double height) {
        if (m_slices.count(height)) {
            return m_slices[height];
        }
        Slice& slice = m_slices[height];
        auto map = std::make_unique<StaticLayer>();
        if (map->load(m_mapFile, m_venueFile, height, LIDAR_STATIC_VOXEL_IN, LIDAR_STATIC_SPACING_IN)) {
            slice.map = std::move(map);
            slice.icp = std::make_unique<Icp>(slice.map.get(), nullptr, IcpMapMode::STATIC_ONLY);
        }
        else {
            std::fprintf(stderr, "couldn't load the map %s at height %.2f in\n", m_mapFile.c_str(), height);
        }
        return slice;
    }

    std::string m_mapFile; ///< 3D field map
    std::string m_venueFile; ///< venue offsets, "" for none
    std::optional<double> m_height; ///< --height, overrides each run's height_in (in)
    double m_psiRad; ///< sensor yaw, the C1 zero offset (rad)
    double m_rMin; ///< closer returns are dropped (in)
    double m_rMax; ///< farther returns are dropped (in)
    std::optional<double> m_mountX; ///< --mount-x, overrides LIDAR_n_X_IN (in)
    std::optional<double> m_mountY; ///< --mount-y, overrides LIDAR_n_Y_IN (in)
    std::optional<double> m_mountPsiDeg; ///< --mount-psi-deg, overrides LIDAR_n_PSI_RAD (deg)
    std::optional<Pose> m_mountA; ///< --mount-a, sensor A's whole mount, overrides the flags above and LIDAR_0_*
    std::optional<Pose> m_mountB; ///< --mount-b, sensor B's whole mount, overrides the flags above and LIDAR_1_*
    std::vector<BearingMask> m_masks; ///< --masks-deg, bearings the self-filter drops
    std::vector<BearingMask> m_masks1; ///< --masks-deg-1, sensor B's masks, --masks-deg if not given
    Footprint m_footprint; ///< --footprint or LIDAR_FOOTPRINT_*, points inside are dropped
    std::map<double, Slice> m_slices; ///< slices by height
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
IcpResult settledFit(const Icp& icp, const std::vector<Eigen::Vector2d>& points, const Pose& guess, double tau);

/**
 * @brief Indices of n sweeps spread evenly through a run.
 *
 * @param count Sweeps in the run.
 * @param n How many to pick, 0 for every sweep.
 * @return std::vector<std::size_t> Indices in order.
 */
std::vector<std::size_t> pickSweeps(std::size_t count, std::size_t n);

/**
 * @brief Microseconds since an earlier time.
 *
 * @param start Earlier steady_clock time.
 * @return double Elapsed time (us).
 */
double microsSince(std::chrono::steady_clock::time_point start);

/**
 * @brief The runs that have a taped pose, with a note for the ones skipped.
 *
 * @param runs Every run read.
 * @return std::vector<const Run*> Runs with x_in, y_in and theta_deg.
 */
std::vector<const Run*> posedRuns(const std::vector<Run>& runs);
