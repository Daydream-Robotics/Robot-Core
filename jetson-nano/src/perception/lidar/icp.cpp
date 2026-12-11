#include "perception/lidar/icp.hpp"

#include "config/constants.h"
#include "utils/mathHelpers.hpp"

#include <algorithm>
#include <cmath>

namespace {

struct LinearSystem {
    Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero();
    Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
    double weightSum = 0.0;
    double weightedResidualSum = 0.0;
    double weightedSquaredResidualSum = 0.0;
    int correspondences = 0;
    int staticCorrespondences = 0;
};

bool solve(const LinearSystem& system, Eigen::Vector3d& delta, bool& degenerate) {
    degenerate = false;

    if (system.correspondences < LIDAR_ICP_MIN_CORRESPONDENCES ||
        !system.hessian.allFinite() || !system.gradient.allFinite() ||
        (system.hessian.diagonal().array() < 0.0).any()) {
        return false;
    }

    // Normalize positive diagonals before comparing eigenvalues across units.
    Eigen::Vector3d scale = Eigen::Vector3d::Ones();
    for (Eigen::Index axis = 0; axis < scale.size(); ++axis) {
        const double diagonal = system.hessian(axis, axis);
        if (diagonal > 0.0) {
            scale(axis) = 1.0 / std::sqrt(diagonal);
        }
    }

    const Eigen::Matrix3d scaledHessian =
        scale.asDiagonal() * system.hessian * scale.asDiagonal();
    const Eigen::Vector3d scaledGradient = scale.asDiagonal() * system.gradient;
    if (!scaledHessian.allFinite() || !scaledGradient.allFinite()) {
        return false;
    }

    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> decomposition(scaledHessian);
    if (decomposition.info() != Eigen::Success ||
        !decomposition.eigenvalues().allFinite() ||
        !decomposition.eigenvectors().allFinite()) {
        return false;
    }

    const auto& eigenvalues = decomposition.eigenvalues();
    const double cutoff = LIDAR_ICP_MIN_RELATIVE_PIVOT * eigenvalues.maxCoeff();

    // Project the update onto the observed directions of the scaled system.
    Eigen::Vector3d scaledStep = Eigen::Vector3d::Zero();
    Eigen::Index retainedDirections = 0;
    for (Eigen::Index i = 0; i < eigenvalues.size(); ++i) {
        const double eigenvalue = eigenvalues(i);
        if (eigenvalue <= 0.0 || eigenvalue <= cutoff) {
            continue;
        }

        const Eigen::Vector3d direction = decomposition.eigenvectors().col(i);
        scaledStep -= direction * (direction.dot(scaledGradient) / eigenvalue);
        ++retainedDirections;
    }

    degenerate = retainedDirections < eigenvalues.size();
    const Eigen::Vector3d step = scale.asDiagonal() * scaledStep;
    if (retainedDirections == 0 || !step.allFinite()) {
        return false;
    }

    delta = step;
    return true;
}

Pose applyIncrement(const Pose& pose, const Eigen::Vector3d& delta) {
    return Pose{pose.x + delta.x(), pose.y + delta.y(),
                utils::wrapAngle(pose.theta + delta.z())};
}
} // namespace

Icp::Icp(const MapLayer* staticMap, const MapLayer* localMap, IcpMapMode mode)
    : m_staticMap(staticMap), m_localMap(localMap), m_mode(mode)
{
}

IcpResult Icp::align(const std::vector<Eigen::Vector2d>& points,
                     const Pose& tInit, double tau, double sigma) const {
    IcpResult result;
    result.pose = tInit;
    // kernel scale (in²), so kappa + e^2 adds two squared lengths
    const double kappa = kernelScale(sigma);
    if (points.size() < LIDAR_ICP_MIN_CORRESPONDENCES ||
        !std::isfinite(tInit.x) || !std::isfinite(tInit.y) || !std::isfinite(tInit.theta) ||
        !std::isfinite(tau) || tau <= 0.0 ||
        !std::isfinite(kappa) || kappa <= 0.0) {
        return result;
    }

    auto buildSystem = [&](const Pose& pose) {
        LinearSystem system;
        const Eigen::Vector2d translation(pose.x, pose.y);
        const double cosine = std::cos(pose.theta);
        const double sine = std::sin(pose.theta);
        for (const auto& point : points) {
            if (!point.allFinite()) {
                continue;
            }
            // s - t is the clockwise-rotated point relative to the robot origin.
            const Eigen::Vector2d offset(cosine * point.x() + sine * point.y(),
                                         -sine * point.x() + cosine * point.y());
            const Eigen::Vector2d source = offset + translation;
            if (!source.allFinite()) {
                continue;
            }

            const auto target = match(source, tau);
            if (!target) {
                continue;
            }
            const Eigen::Vector2d residual = source - target->p;

            Eigen::Matrix<double, 2, 3> jacobian;
            jacobian << 1.0, 0.0, offset.y(),
                        0.0, 1.0, -offset.x();

            const double error = target->hasNormal
                ? target->normal.dot(residual)
                : std::hypot(residual.x(), residual.y());
            const double w = weight(error, kappa);
            if (w <= 0.0) {
                continue;
            }

            if (target->hasNormal) {
                const Eigen::RowVector3d lineJacobian = target->normal.transpose() * jacobian;
                system.hessian.noalias() += w * lineJacobian.transpose() * lineJacobian;
                system.gradient.noalias() += w * lineJacobian.transpose() * error;
            }
            else {
                system.hessian.noalias() += w * jacobian.transpose() * jacobian;
                system.gradient.noalias() += w * jacobian.transpose() * residual;
            }
            system.weightSum += w;
            system.weightedResidualSum += w * std::abs(error);
            system.weightedSquaredResidualSum += w * error * error;
            ++system.correspondences;
            if (target->isStatic) {
                ++system.staticCorrespondences;
            }
        }
        return system;
    };

    result.pose.theta = utils::wrapAngle(result.pose.theta);
    LinearSystem system = buildSystem(result.pose);
    for (;;) {
        Eigen::Vector3d delta;
        // Classify the final Hessian even when the step budget is exhausted.
        if (!solve(system, delta, result.degenerate) ||
            result.iterations == LIDAR_ICP_MAX_ITERS) {
            break;
        }

        if (delta.norm() < LIDAR_ICP_CONVERGENCE) {
            result.converged = true;
            break;
        }

        // cap the x, y move at a fraction of tau, scaling the whole step so its direction is kept, so one step can't
        // carry every point past its match and change all the correspondences at once
        const double stepIn = std::hypot(delta.x(), delta.y());
        const double maxStepIn = LIDAR_ICP_MAX_STEP_FRACTION * tau;
        if (stepIn > maxStepIn) {
            delta *= maxStepIn / stepIn;
        }

        const Pose updated = applyIncrement(result.pose, delta);
        if (!std::isfinite(updated.x) || !std::isfinite(updated.y) ||
            !std::isfinite(updated.theta)) {
            break;
        }
        result.pose = updated;
        ++result.iterations;
        system = buildSystem(result.pose);
    }

    result.hessian = system.hessian;
    result.correspondences = system.correspondences;
    result.staticCorrespondences = system.staticCorrespondences;
    result.inlierRatio = system.correspondences / static_cast<double>(points.size());
    if (system.weightSum > 0.0) {
        result.meanResidual = system.weightedResidualSum / system.weightSum;
        result.residualRms = std::sqrt(system.weightedSquaredResidualSum / system.weightSum);
    }
    return result;
}

double Icp::kernelScale(double sigma) {
    // sigma / 3 as in KISS-ICP, but never narrower than the sensor's noise, or ordinary noise gets almost no weight
    const double width = std::max(sigma / 3.0, LIDAR_ICP_KERNEL_MIN_IN);
    return width * width;
}

std::optional<MapPoint> Icp::match(const Eigen::Vector2d& source, double tau) const {
    std::optional<MapPoint> best;
    double bestDistance = tau;
    auto consider = [&](const MapLayer* layer, bool isStatic) {
        if (!layer) {
            return;
        }
        auto candidate = layer->nearest(source, tau);
        if (!candidate || !candidate->p.allFinite()) {
            return;
        }
        const Eigen::Vector2d difference = source - candidate->p;
        const double distance = std::hypot(difference.x(), difference.y());
        // Static matches win exact distance ties.
        if (!std::isfinite(distance) || distance > tau ||
            (best && distance >= bestDistance)) {
            return;
        }
        if (candidate->hasNormal) {
            const double length = std::hypot(candidate->normal.x(), candidate->normal.y());
            if (!std::isfinite(length) || length <= 0.0) {
                return;
            }
            candidate->normal /= length;
        }
        candidate->isStatic = isStatic;
        bestDistance = distance;
        best = candidate;
    };

    switch (m_mode) {
    case IcpMapMode::STATIC_ONLY:
        consider(m_staticMap, true);
        break;
    case IcpMapMode::STATIC_PLUS_LOCAL:
        consider(m_staticMap, true);
        consider(m_localMap, false);
        break;
    case IcpMapMode::LOCAL_ONLY:
        consider(m_localMap, false);
        break;
    }
    return best;
}

double Icp::weight(double error, double kappa) {
    // if the error or kappa isn't usable, give the point no weight
    if (!std::isfinite(error) || !std::isfinite(kappa) || kappa <= 0.0) {
        return 0.0;
    }

    // Geman–McClure IRLS weight, rho'(e) / e = kappa / (kappa + e^2)^2
    const double denom = kappa + error * error;
    return kappa / (denom * denom);
}
