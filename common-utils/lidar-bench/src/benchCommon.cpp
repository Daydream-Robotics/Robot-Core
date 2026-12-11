#include "benchCommon.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <unordered_set>

#include "config/constants.h"
#include "perception/lidar/voxelDownsample.hpp"
#include "utils/mathHelpers.hpp"

double Options::number(const std::string& key, double fallback) const {
    const auto found = flags.find(key);
    return found == flags.end() ? fallback : std::atof(found->second.c_str());
}

std::string Options::text(const std::string& key, const std::string& fallback) const {
    const auto found = flags.find(key);
    return found == flags.end() ? fallback : found->second;
}

std::optional<double> Options::maybe(const std::string& key) const {
    return has(key) ? std::optional<double>(number(key, 0.0)) : std::nullopt;
}

bool Options::has(const std::string& key) const {
    return flags.count(key) != 0;
}

Options parseOptions(int argc, char** argv, int first) {
    Options opts;
    for (int i = first; i < argc; ++i) {
        const std::string arg = argv[i];

        // if it starts with -- it's a flag and the next argument is its value
        if (arg.rfind("--", 0) == 0) {
            const std::string key = arg.substr(2);
            opts.flags[key] = (i + 1 < argc) ? argv[++i] : "";
        }
        else {
            opts.runs.push_back(arg);
        }
    }
    return opts;
}

Stats describe(std::vector<double> values) {
    Stats s;
    s.n = values.size();
    if (values.empty()) {
        return s;
    }
    std::sort(values.begin(), values.end());

    // mean and root mean square
    double sum = 0.0;
    double sumSq = 0.0;
    for (const double v : values) {
        sum += v;
        sumSq += v * v;
    }
    s.mean = sum / s.n;
    s.rms = std::sqrt(sumSq / s.n);

    // sample standard deviation about the mean
    if (s.n > 1) {
        double dev = 0.0;
        for (const double v : values) {
            dev += (v - s.mean) * (v - s.mean);
        }
        s.std = std::sqrt(dev / (s.n - 1));
    }

    // nearest-rank percentiles
    const auto at = [&](double q) {
        const std::size_t i = static_cast<std::size_t>(std::lround(q * (s.n - 1)));
        return values[std::min(i, s.n - 1)];
    };
    s.min = values.front();
    s.p05 = at(0.05);
    s.p50 = at(0.50);
    s.p95 = at(0.95);
    s.max = values.back();
    return s;
}

double toRad(double deg) {
    return deg * utils::PI / 180.0;
}

double toDeg(double rad) {
    return rad * 180.0 / utils::PI;
}

std::optional<std::vector<Run>> readRuns(const Options& opts, bool withSweeps) {
    if (opts.runs.empty()) {
        std::fprintf(stderr, "give at least one run folder\n");
        return std::nullopt;
    }
    std::vector<Run> runs;
    for (const std::string& dir : opts.runs) {
        std::optional<Run> run = readRun(dir, withSweeps);
        if (!run) {
            return std::nullopt;
        }
        runs.push_back(std::move(*run));
    }
    return runs;
}

std::vector<Eigen::Vector2d> sensorPoints(const SweepRecord& sweep, double psiRad, double rMinIn, double rMaxIn) {
    std::vector<Eigen::Vector2d> points;
    for (const BenchPoint& p : sweep.points) {
        if (std::isfinite(p.rangeIn) && p.rangeIn >= rMinIn && p.rangeIn <= rMaxIn) {
            points.push_back(robotPoint(Pose{0.0, 0.0, psiRad}, p));
        }
    }
    return points;
}

std::vector<Eigen::Vector2d> icpCloud(std::vector<Eigen::Vector2d> points, double voxelIn, double alpha, double beta) {
    // keep the first point in each cell, at alpha * v then at beta * v
    for (const double cellIn : {alpha * voxelIn, beta * voxelIn}) {
        std::unordered_set<uint64_t> seen;
        std::vector<Eigen::Vector2d> kept;
        for (const Eigen::Vector2d& p : points) {
            if (seen.insert(VoxelDownsampler::cellKey(p.x(), p.y(), cellIn)).second) {
                kept.push_back(p);
            }
        }
        points.swap(kept);
    }
    return points;
}

LineFit fitLine(std::vector<Eigen::Vector2d> points) {
    LineFit fit;
    Eigen::Vector2d normal = Eigen::Vector2d::Zero();
    double dist = 0.0;

    // fit, drop points past 3 std devs, fit again, three times
    for (int pass = 0; pass < 3; ++pass) {
        if (points.size() < 5) {
            return LineFit{};
        }

        // centroid and scatter matrix
        Eigen::Vector2d centroid = Eigen::Vector2d::Zero();
        for (const Eigen::Vector2d& p : points) {
            centroid += p;
        }
        centroid /= static_cast<double>(points.size());
        Eigen::Matrix2d scatter = Eigen::Matrix2d::Zero();
        for (const Eigen::Vector2d& p : points) {
            scatter += (p - centroid) * (p - centroid).transpose();
        }

        // the normal is the direction of least spread, pointed away from the sensor
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(scatter);
        normal = eig.eigenvectors().col(0);
        dist = normal.dot(centroid);
        if (dist < 0.0) {
            normal = -normal;
            dist = -dist;
        }

        // spread of the points about the line
        double sumSq = 0.0;
        for (const Eigen::Vector2d& p : points) {
            const double e = normal.dot(p) - dist;
            sumSq += e * e;
        }
        const double sd = std::sqrt(sumSq / (points.size() - 1));
        fit.residualStd = sd;

        // if this was the last pass stop before dropping
        if (pass == 2) {
            break;
        }

        // drop points past 3 std devs, with a small floor so a near-perfect line keeps its points
        const double limit = 3.0 * std::max(sd, 0.02);
        std::vector<Eigen::Vector2d> kept;
        for (const Eigen::Vector2d& p : points) {
            if (std::abs(normal.dot(p) - dist) <= limit) {
                kept.push_back(p);
            }
        }
        points.swap(kept);
    }

    fit.ok = true;
    fit.n = points.size();
    fit.distIn = dist;
    fit.footBearingRad = std::atan2(normal.x(), normal.y());
    return fit;
}

std::optional<Pose> truthPose(const Run& run) {
    const std::optional<double> x = run.meta.number("x_in");
    const std::optional<double> y = run.meta.number("y_in");
    const std::optional<double> theta = run.meta.number("theta_deg");
    if (!x || !y || !theta) {
        return std::nullopt;
    }
    return Pose{*x, *y, utils::wrapAngle(toRad(*theta))};
}

bool isRobotPose(const Run& run) {
    return run.meta.number("robot_pose").value_or(0.0) == 1.0;
}

bool isOnRobot(const Run& run) {
    return isRobotPose(run) || run.meta.number("on_robot").value_or(0.0) == 1.0;
}

std::vector<BearingMask> parseMasks(const std::string& text) {
    std::vector<BearingMask> masks;
    std::stringstream list(text);
    for (std::string entry; std::getline(list, entry, ',');) {
        // start:end in degrees, both in [-180, 180] and not equal
        double a = 0.0;
        double b = 0.0;
        char extra = 0;
        if (std::sscanf(entry.c_str(), "%lf:%lf%c", &a, &b, &extra) != 2 || std::abs(a) > 180.0 || std::abs(b) > 180.0 ||
            a == b) {
            std::fprintf(stderr, "bad mask \"%s\", write start:end in degrees, left out\n", entry.c_str());
            continue;
        }
        masks.push_back({toRad(a), toRad(b)});
    }
    return masks;
}

bool inMask(double bearingRad, const BearingMask& mask) {
    // a -180 to 180 mask blocks the whole circle
    if (std::abs(mask.startRad) == utils::PI && std::abs(mask.endRad) == utils::PI && mask.startRad != mask.endRad) {
        return true;
    }
    const double angle = utils::wrapAngle(bearingRad);
    const double begin = utils::wrapAngle(mask.startRad);
    const double end = utils::wrapAngle(mask.endRad);
    if (begin <= end) {
        return angle >= begin - LIDAR_MASK_EPSILON_RAD && angle <= end + LIDAR_MASK_EPSILON_RAD;
    }
    // wraps across +/-pi
    return angle >= begin - LIDAR_MASK_EPSILON_RAD || angle <= end + LIDAR_MASK_EPSILON_RAD;
}

Footprint footprintFrom(const Options& opts) {
    Footprint f{LIDAR_FOOTPRINT_FRONT_IN, LIDAR_FOOTPRINT_REAR_IN, LIDAR_FOOTPRINT_LEFT_IN, LIDAR_FOOTPRINT_RIGHT_IN,
                opts.number("footprint-margin", LIDAR_FOOTPRINT_MARGIN_IN)};
    if (opts.has("footprint")) {
        // front,rear,left,right in inches
        double v[4] = {};
        const std::string text = opts.text("footprint", "");
        if (std::sscanf(text.c_str(), "%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3]) == 4) {
            f.frontIn = v[0];
            f.rearIn = v[1];
            f.leftIn = v[2];
            f.rightIn = v[3];
        }
        else {
            std::fprintf(stderr, "bad --footprint \"%s\", write front,rear,left,right in inches, using LIDAR_FOOTPRINT_*\n",
                         text.c_str());
        }
    }
    return f;
}

bool insideFootprint(const Footprint& footprint, const Eigen::Vector2d& point) {
    const Footprint& f = footprint;
    return point.x() >= -f.leftIn - f.marginIn && point.x() <= f.rightIn + f.marginIn &&
           point.y() >= -f.rearIn - f.marginIn && point.y() <= f.frontIn + f.marginIn;
}

Eigen::Vector2d robotPoint(const Pose& mount, const BenchPoint& point) {
    const double sx = point.rangeIn * std::sin(point.bearingRad);
    const double sy = point.rangeIn * std::cos(point.bearingRad);
    const double c = std::cos(mount.theta);
    const double s = std::sin(mount.theta);
    return Eigen::Vector2d(mount.x + c * sx + s * sy, mount.y - s * sx + c * sy);
}

Eigen::Vector3d poseError(const Pose& estimate, const Pose& truth) {
    return Eigen::Vector3d(estimate.x - truth.x, estimate.y - truth.y, utils::wrapAngle(estimate.theta - truth.theta));
}

namespace {

/**
 * @brief H scaled to a unit diagonal, solved for its eigenvalues, smallest first.
 *
 * @param result ICP result.
 * @param d Set to the scaling, 1 / sqrt of H's diagonal.
 * @return std::optional<Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>> Nothing if H's diagonal isn't positive and
 * finite or the largest eigenvalue isn't positive.
 */
std::optional<Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>> scaledEigen(const IcpResult& result, Eigen::Vector3d& d) {
    const Eigen::Vector3d diag = result.hessian.diagonal();
    if (!diag.allFinite() || (diag.array() <= 0.0).any()) {
        return std::nullopt;
    }
    d = diag.cwiseSqrt().cwiseInverse();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(d.asDiagonal() * result.hessian * d.asDiagonal());
    if (eig.info() != Eigen::Success || eig.eigenvalues()(2) <= 0.0) {
        return std::nullopt;
    }
    return eig;
}

}

std::optional<Eigen::Matrix3d> icpCovariance(const IcpResult& result, double sigma, bool floored, bool& degenerate) {
    // same kernel scale ICP used (in²)
    const double kappa = (sigma / 3.0) * (sigma / 3.0);

    // if the weakest direction is below LIDAR_GATE_MIN_EIGEN_RATIO the pipeline rejects it as SINGULAR
    Eigen::Vector3d d;
    const auto eig = scaledEigen(result, d);
    if (!eig || eig->eigenvalues()(0) < LIDAR_GATE_MIN_EIGEN_RATIO * eig->eigenvalues()(2)) {
        return std::nullopt;
    }
    const Eigen::Vector3d lambda = eig->eigenvalues();
    const Eigen::Matrix3d vecs = eig->eigenvectors();

    // s² over kappa per direction, weak directions inflated to LIDAR_DEGENERATE_SIGMA_IN
    const double s2 = result.meanResidual * result.meanResidual;
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (Eigen::Index i = 0; i < 3; ++i) {
        const Eigen::Vector3d u = d.asDiagonal() * vecs.col(i);
        if (lambda(i) < LIDAR_DEGENERATE_EIGEN_RATIO * lambda(2)) {
            degenerate = true;
            const Eigen::Vector3d dir = u.normalized();
            cov += LIDAR_DEGENERATE_SIGMA_IN * LIDAR_DEGENERATE_SIGMA_IN * dir * dir.transpose();
        }
        else {
            cov += (s2 / (kappa * lambda(i))) * u * u.transpose();
        }
    }

    // if floored raise x, y and heading to the LiDAR floors
    if (floored) {
        cov(0, 0) = std::max(cov(0, 0), LIDAR_COV_FLOOR_XY_IN * LIDAR_COV_FLOOR_XY_IN);
        cov(1, 1) = std::max(cov(1, 1), LIDAR_COV_FLOOR_XY_IN * LIDAR_COV_FLOOR_XY_IN);
        cov(2, 2) = std::max(cov(2, 2), LIDAR_COV_FLOOR_RAD * LIDAR_COV_FLOOR_RAD);
    }
    return cov;
}

double scaledEigenRatio(const IcpResult& result) {
    Eigen::Vector3d d;
    const auto eig = scaledEigen(result, d);
    return eig ? eig->eigenvalues()(0) / eig->eigenvalues()(2) : 0.0;
}

double fitScore(const IcpResult& result) {
    return result.inlierRatio - LIDAR_AMBIGUITY_RESIDUAL_WEIGHT * result.meanResidual;
}

void suggest(const char* name, double current, double suggested, const char* note) {
    std::printf("  %-34s now %-10.4g  data says %-10.4g  %s\n", name, current, suggested, note);
}
