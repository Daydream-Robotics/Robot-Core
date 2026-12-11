#pragma once

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "localization/odometry.hpp"
#include "perception/lidar/icp.hpp"
#include "runFiles.hpp"

/**
 * @brief Command line of one subcommand: --key value flags and the run folders.
 */
struct Options {
    std::map<std::string, std::string> flags; ///< --key value pairs, without the dashes
    std::vector<std::string> runs; ///< every argument that isn't a flag

    /**
     * @brief A flag as a number.
     *
     * @param key Flag name without the dashes.
     * @param fallback Returned if the flag is missing.
     * @return double The value, or fallback.
     */
    double number(const std::string& key, double fallback) const;

    /**
     * @brief A flag as text.
     *
     * @param key Flag name without the dashes.
     * @param fallback Returned if the flag is missing.
     * @return std::string The value, or fallback.
     */
    std::string text(const std::string& key, const std::string& fallback) const;

    /**
     * @brief Whether a flag was given.
     *
     * @param key Flag name without the dashes.
     * @return bool true if it was given.
     */
    bool has(const std::string& key) const;
};

/**
 * @brief Splits the arguments after the subcommand into flags and run folders.
 *
 * @param argc From main().
 * @param argv From main().
 * @param first Index of the first argument after the subcommand.
 * @return Options Every flag takes the argument after it as its value.
 */
Options parseOptions(int argc, char** argv, int first);

/**
 * @brief Summary of a list of numbers.
 */
struct Stats {
    std::size_t n = 0; ///< how many
    double mean = 0.0; ///< mean
    double std = 0.0; ///< sample standard deviation, 0 for fewer than 2
    double rms = 0.0; ///< root mean square about 0
    double min = 0.0; ///< smallest
    double p05 = 0.0; ///< 5th percentile
    double p50 = 0.0; ///< median
    double p95 = 0.0; ///< 95th percentile
    double max = 0.0; ///< largest
};

/**
 * @brief Summarizes a list of numbers.
 *
 * @param values The numbers, any order.
 * @return Stats All zeros if values is empty.
 */
Stats describe(std::vector<double> values);

/**
 * @brief Degrees to radians.
 *
 * @param deg Angle (deg).
 * @return double Angle (rad).
 */
double toRad(double deg);

/**
 * @brief Radians to degrees.
 *
 * @param rad Angle (rad).
 * @return double Angle (deg).
 */
double toDeg(double rad);

/**
 * @brief Reads every run folder in opts.runs.
 *
 * @param opts Parsed command line.
 * @param withSweeps false skips sweeps.csv.
 * @return std::optional<std::vector<Run>> Nothing if there are no runs or one doesn't read.
 */
std::optional<std::vector<Run>> readRuns(const Options& opts, bool withSweeps);

/**
 * @brief A sweep's returns as points with the sensor at the origin, the same math as LidarTransform::toRobotFrame().
 *
 * @param sweep Recorded sweep.
 * @param psiRad Sensor yaw added to every bearing, the C1 zero offset for a bare sensor (rad, CW+).
 * @param rMinIn Closer returns are dropped (in).
 * @param rMaxIn Farther returns are dropped (in).
 * @return std::vector<Eigen::Vector2d> Points, +x right and +y forward of the sensor (in).
 */
std::vector<Eigen::Vector2d> sensorPoints(const SweepRecord& sweep, double psiRad, double rMinIn, double rMaxIn);

/**
 * @brief Keeps the first point in each square cell, like VoxelDownsampler but with any cell size.
 *
 * @param points Points in order.
 * @param cellIn Cell size (in).
 * @return std::vector<Eigen::Vector2d> Kept points, original coordinates.
 */
std::vector<Eigen::Vector2d> voxelThin(const std::vector<Eigen::Vector2d>& points, double cellIn);

/**
 * @brief P_hat for ICP: thinned at alpha * v, then at beta * v, like VoxelDownsampler::doubleDownsample().
 *
 * @param points Points in order.
 * @param voxelIn Voxel size v (in).
 * @param alpha P_merge cell is alpha * v.
 * @param beta P_hat cell is beta * v.
 * @return std::vector<Eigen::Vector2d> P_hat.
 */
std::vector<Eigen::Vector2d> icpCloud(const std::vector<Eigen::Vector2d>& points, double voxelIn, double alpha, double beta);

/**
 * @brief A straight line fitted through points.
 */
struct LineFit {
    bool ok = false; ///< false if there were fewer than 5 points
    std::size_t n = 0; ///< points kept after outliers were dropped
    double distIn = 0.0; ///< perpendicular distance from the sensor to the line (in)
    double footBearingRad = 0.0; ///< bearing of the line's closest point to the sensor (rad, CW+, 0 forward)
    double residualStd = 0.0; ///< standard deviation of the points about the line (in)
};

/**
 * @brief Total least squares line fit, three passes dropping points past 3 standard deviations.
 *
 * @param points Points, +x right and +y forward of the sensor (in).
 * @return LineFit The line, ok false if there are too few points.
 */
LineFit fitLine(std::vector<Eigen::Vector2d> points);

/**
 * @brief Points whose bearing is within a window of a center bearing.
 *
 * @param sweep Recorded sweep.
 * @param centerRad Window center (rad, CW+).
 * @param halfWidthRad Half the window width (rad).
 * @param rMinIn Closer returns are dropped (in).
 * @param rMaxIn Farther returns are dropped (in).
 * @return std::vector<Eigen::Vector2d> Points with the sensor at the origin (in).
 */
std::vector<Eigen::Vector2d> windowPoints(const SweepRecord& sweep, double centerRad, double halfWidthRad, double rMinIn, double rMaxIn);

/**
 * @brief The run's taped pose from meta.txt: x_in, y_in and theta_deg.
 *
 * @param run The run.
 * @return std::optional<Pose> Nothing if any of the three is missing.
 */
std::optional<Pose> truthPose(const Run& run);

/**
 * @brief Whether the run's taped pose is the robot's EKF origin rather than the sensor's spin axis, from
 * robot_pose=1 in meta.txt.
 *
 * @param run The run.
 * @return bool true for a robot pose.
 */
bool isRobotPose(const Run& run);

/**
 * @brief Whether the sensor was on the robot, from robot_pose=1 or on_robot=1 in meta.txt. These runs get the
 * robot's self-filter and no --psi-deg.
 *
 * @param run The run.
 * @return bool true if the sensor was on the robot.
 */
bool isOnRobot(const Run& run);

/**
 * @brief A blocked bearing range in the sensor frame, clockwise from startRad to endRad, like LidarBearingMask.
 */
struct BearingMask {
    double startRad = 0.0; ///< start of the blocked range (rad, CW+)
    double endRad = 0.0; ///< end of the blocked range (rad, CW+)
};

/**
 * @brief Reads masks written as "start:end,start:end" in degrees, the same form mask prints.
 *
 * @param text The list, "" for none.
 * @return std::vector<BearingMask> The masks, bad entries are left out with a message.
 */
std::vector<BearingMask> parseMasks(const std::string& text);

/**
 * @brief Checks a bearing against one mask the way LidarTransform::masked() does.
 *
 * @param bearingRad Bearing in the sensor frame (rad, CW+).
 * @param mask The mask.
 * @return bool true if the bearing is inside it.
 */
bool inMask(double bearingRad, const BearingMask& mask);

/**
 * @brief Robot footprint around the EKF origin, like LidarRobotFootprint (in).
 */
struct Footprint {
    double frontIn = 0.0; ///< origin to the front edge (in)
    double rearIn = 0.0; ///< origin to the rear edge (in)
    double leftIn = 0.0; ///< origin to the left edge (in)
    double rightIn = 0.0; ///< origin to the right edge (in)
    double marginIn = 0.0; ///< extra clearance on every side (in)
};

/**
 * @brief The footprint from --footprint "front,rear,left,right" and --footprint-margin, LIDAR_FOOTPRINT_* for the rest.
 *
 * @param opts Parsed command line.
 * @return Footprint The footprint.
 */
Footprint footprintFrom(const Options& opts);

/**
 * @brief Checks a robot-frame point against the footprint plus margin, like LidarTransform::insideFootprint().
 *
 * @param footprint The footprint.
 * @param point Robot frame point, x right and y forward (in).
 * @return bool true if inside.
 */
bool insideFootprint(const Footprint& footprint, const Eigen::Vector2d& point);

/**
 * @brief One return in the robot frame, the same math as LidarTransform::toRobotFrame().
 *
 * @param mount Sensor pose in the robot frame (in, rad CW+).
 * @param point The return.
 * @return Eigen::Vector2d Robot frame point, x right and y forward (in).
 */
Eigen::Vector2d robotPoint(const Pose& mount, const BenchPoint& point);

/**
 * @brief Pose error, estimate minus truth, with the heading wrapped.
 *
 * @param estimate Estimated pose.
 * @param truth True pose.
 * @return Eigen::Vector3d dx (in), dy (in), dtheta (rad).
 */
Eigen::Vector3d poseError(const Pose& estimate, const Pose& truth);

/**
 * @brief The pipeline's measurement covariance, a copy of LidarPipeline::covariance() so it can run unfloored.
 *
 * @param result ICP result.
 * @param sigma The sigma ICP used (in).
 * @param floored true applies LIDAR_COV_FLOOR_XY_IN and LIDAR_COV_FLOOR_RAD like the pipeline.
 * @param degenerate Set true if a direction was weaker than LIDAR_DEGENERATE_EIGEN_RATIO.
 * @return std::optional<Eigen::Matrix3d> Nothing where the pipeline would reject the frame as SINGULAR.
 */
std::optional<Eigen::Matrix3d> icpCovariance(const IcpResult& result, double sigma, bool floored, bool& degenerate);

/**
 * @brief Smallest over largest eigenvalue of H scaled to a unit diagonal, what the eigen gates compare.
 *
 * @param result ICP result.
 * @return double The ratio, 0 if H is unusable.
 */
double scaledEigenRatio(const IcpResult& result);

/**
 * @brief The pipeline's fit score, inlier ratio minus LIDAR_AMBIGUITY_RESIDUAL_WEIGHT per inch of residual.
 *
 * @param result ICP result.
 * @return double Higher is better.
 */
double fitScore(const IcpResult& result);

/**
 * @brief Prints a suggested value next to the current one.
 *
 * @param name Constant name.
 * @param current Its value in constants.h now.
 * @param suggested What the data points to.
 * @param note Short reason, printed after.
 */
void suggest(const char* name, double current, double suggested, const char* note);

/// @brief subcommands, each returns the process exit code
int cmdHealth(const Options& opts);
int cmdRange(const Options& opts);
int cmdBearing(const Options& opts);
int cmdIcp(const Options& opts);
int cmdConverge(const Options& opts);
int cmdTiming(const Options& opts);
int cmdVoxel(const Options& opts);
int cmdMount(const Options& opts);
int cmdCross(const Options& opts);
int cmdHeight(const Options& opts);
int cmdMask(const Options& opts);
int cmdView(const Options& opts);
