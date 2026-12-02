#include "perception/lidar/icp.hpp"
#include "config/constants.h"

#include <cmath> // sin, cos, hypot, remainder and finite-value checks

// Helpers in this unnamed namespace are private to this source file.
// ICP settings live in config/constants.h under the LIDAR_ICP_ prefix.
namespace {

// Accumulated weighted least-squares equations for one ICP iteration:
//     H * delta = -g
// delta = (dx, dy, dtheta), with translation in inches and rotation in radians.
struct LinearSystem {
    Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero(); // H = sum(w * J^T * J)
    Eigen::Vector3d gradient = Eigen::Vector3d::Zero(); // g = sum(w * J^T * residual)
    int correspondences = 0;       // scan-to-map pairs that contributed to H and g
    int staticCorrespondences = 0; // contributing pairs from the static map
};

// Scale before testing rank: inches and radians have different units.
// A single wall, for example, cannot constrain translation along the wall.
// Reject such geometry rather than adding damping and treating it as observed.

bool solve(const LinearSystem& system, Eigen::Vector3d& delta) {
    // Positive diagonal entries are necessary, but do not guarantee full rank.
    // The pivot check below also detects dependencies between the variables.
    if (system.correspondences < LIDAR_ICP_MIN_CORRESPONDENCES ||
        !system.hessian.allFinite() || !system.gradient.allFinite() ||
        (system.hessian.diagonal().array() <= 0.0).any()) {
        return false;
    }

    // S = diag(1 / sqrt(H_ii)) gives S*H*S a unit diagonal. inverse() here
    // takes element-wise reciprocals; it does not invert the Hessian matrix.
    const Eigen::Vector3d scale =
        system.hessian.diagonal().array().sqrt().inverse().matrix();
    const Eigen::Matrix3d scaledHessian =
        scale.asDiagonal() * system.hessian * scale.asDiagonal();
    // LDLT factorizes the small symmetric system so it can be solved without
    // explicitly forming H^-1. Eigen handles the factorization's pivoting.
    const Eigen::LDLT<Eigen::Matrix3d> decomposition(scaledHessian);
    if (decomposition.info() != Eigen::Success) return false;

    // vectorD() contains the diagonal pivots of the LDLT factorization.
    // A non-positive or very small relative pivot signals a singular or
    // numerically ill-conditioned system; its pose update is not trusted.
    const Eigen::Vector3d pivots = decomposition.vectorD();
    if (!pivots.allFinite() ||
        pivots.minCoeff() <= LIDAR_ICP_MIN_RELATIVE_PIVOT * pivots.maxCoeff()) {
        return false;
    }

    // Solve (S*H*S)*z = -S*g, then recover the original variables: delta = S*z.
    delta = scale.asDiagonal() *
            decomposition.solve(-(scale.asDiagonal() * system.gradient));
    return decomposition.info() == Eigen::Success && delta.allFinite();
}

double wrapHeading(double theta) {
    // remainder gives [-PI, PI]; map the +PI endpoint to -PI for [-PI, PI).
    const double wrapped = std::remainder(theta, TWO_PI);
    return wrapped >= PI ? wrapped - TWO_PI : wrapped;
}

// Apply exp(delta) on the left of the absolute SE(2) pose. Map the twist's
// translation through V; adding it directly is only a first-order update.
// SE(2) represents a rotation and a translation in the 2D plane.
Pose applyIncrement(const Pose& pose, const Eigen::Vector3d& delta) {
    const double angle = delta.z(); // third vector component is dtheta, not height
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    // The exponential's translation matrix is V = [a -b; b a], where
    // a = sin(angle)/angle and b = (1 - cos(angle))/angle.
    double a;
    double b;
    if (std::abs(angle) < 1e-8) {
        // Taylor expansions avoid division by zero and cancellation near zero.
        // This small-angle cutoff is an implementation detail, not a tuneable
        // sensor threshold; the two branches compute the same mathematical map.
        const double angle2 = angle * angle;
        a = 1.0 - angle2 / 6.0;
        b = angle * (0.5 - angle2 / 24.0);
    } else {
        a = sine / angle;
        // 1 - cos(angle) = 2*sin(angle/2)^2 is more stable for small angles.
        const double halfSine = std::sin(angle / 2.0);
        b = 2.0 * halfSine * halfSine / angle;
    }

    // Left composition: T_new = exp(delta) * T_current.
    // This rotates the existing translation before adding V*(dx, dy), because
    // delta acts in the field frame. It is not a robot-frame displacement.
    Pose updated = pose;
    updated.x = cosine * pose.x - sine * pose.y + a * delta.x() - b * delta.y();
    updated.y = sine * pose.x + cosine * pose.y + b * delta.x() + a * delta.y();
    updated.theta = wrapHeading(pose.theta + angle);
    return updated;
}
} // namespace

Icp::Icp(const MapLayer* staticMap, const MapLayer* localMap, IcpMapMode mode)
    // Borrow map pointers. Their owner must keep them alive and stable during align().
    : m_staticMap(staticMap), m_localMap(localMap), m_mode(mode) {}

IcpResult Icp::align(const std::vector<Eigen::Vector2d>& points,
                     const Pose& tInit, double tau, double sigma) const {
    IcpResult result;
    result.pose = tInit; // return the initial guess if no update is possible
    const double kappa = sigma / 3.0; // robust residual distance scale, in inches
    // Reject unusable input before transforming points or dividing by scales.
    // IcpResult defaults to converged=false, so early returns report failure.
    if (points.size() < LIDAR_ICP_MIN_CORRESPONDENCES ||
        !std::isfinite(tInit.x) || !std::isfinite(tInit.y) || !std::isfinite(tInit.theta) ||
        !std::isfinite(tau) || tau <= 0.0 ||
        !std::isfinite(kappa) || kappa <= 0.0) {
        return result;
    }

    // Relinearize at the current pose rather than repeatedly transforming the
    // scan. Diagnostics and Hessian are evaluated at the returned pose.
    auto buildSystem = [&](const Pose& pose) {
        LinearSystem system;
        // Compute this pose's rotation once for the entire scan.
        const double cosine = std::cos(pose.theta);
        const double sine = std::sin(pose.theta);
        for (const auto& point : points) {
            if (!point.allFinite()) continue;
            // Input is already in the robot frame. Transform it to the field
            // frame, where the static and local maps store their points.
            const Eigen::Vector2d source(
                cosine * point.x() - sine * point.y() + pose.x,
                sine * point.x() + cosine * point.y() + pose.y);
            if (!source.allFinite()) continue;

            // Reassociate on every iteration: the nearest map point can change
            // as the estimated pose improves. tau is the Euclidean match gate.
            const auto target = match(source, tau);
            if (!target) continue;
            const Eigen::Vector2d residual = source - target->p; // predicted minus mapped point

            // Left perturbation of a field-frame point by (dx, dy, dtheta).
            // Translation changes x/y directly; a small CCW rotation changes
            // the point by (-source.y, source.x) * dtheta.
            Eigen::Matrix<double, 2, 3> jacobian;
            jacobian << 1.0, 0.0, -source.y(),
                        0.0, 1.0,  source.x();

            if (target->hasNormal) {
                // Point-to-line: keep the error perpendicular to the wall.
                // match() returns a unit normal, so error is a distance in inches.
                const double error = target->normal.dot(residual);
                // Project the 2-row point Jacobian onto that same normal.
                const Eigen::RowVector3d lineJacobian = target->normal.transpose() * jacobian;
                const double w = weight(error, kappa);
                if (w <= 0.0) continue;
                // Accumulate this scalar residual's contribution to H and g.
                // noalias() tells Eigen that the destination is not an input.
                system.hessian.noalias() += w * lineJacobian.transpose() * lineJacobian;
                system.gradient.noalias() += w * lineJacobian.transpose() * error;
            } else {
                // Point-to-point: use both x and y residuals. Give both rows
                // one robust weight based on their combined Euclidean error.
                const double w = weight(std::hypot(residual.x(), residual.y()), kappa);
                if (w <= 0.0) continue;
                system.hessian.noalias() += w * jacobian.transpose() * jacobian;
                system.gradient.noalias() += w * jacobian.transpose() * residual;
            }
            // Count matches, not scalar residual rows: a point-to-point pair
            // contributes two rows but is still only one correspondence.
            ++system.correspondences;
            if (target->isStatic) ++system.staticCorrespondences;
        }
        return system;
    };

    result.pose.theta = wrapHeading(result.pose.theta);
    // The final pass refreshes diagnostics after the last permitted update;
    // it does not perform an additional ICP iteration.
    for (int iteration = 0; iteration <= LIDAR_ICP_MAX_ITERS; ++iteration) {
        const LinearSystem system = buildSystem(result.pose);
        // Export diagnostics for this exact pose. The matrix is a weighted
        // Gauss-Newton information approximation, not a covariance matrix.
        result.hessian = system.hessian;
        result.correspondences = system.correspondences;
        result.staticCorrespondences = system.staticCorrespondences;
        if (iteration == LIDAR_ICP_MAX_ITERS) break;

        result.iterations = iteration + 1;
        Eigen::Vector3d delta;
        if (!solve(system, delta)) break;

        if (delta.norm() < LIDAR_ICP_CONVERGENCE) {
            // The correction is negligible. Keep this pose and its matching
            // Hessian; do not apply another step after collecting diagnostics.
            // This configured numerical norm combines inches and radians.
            result.converged = true;
            break;
        }

        const Pose updated = applyIncrement(result.pose, delta);
        // Retain the last finite estimate if a numerical update overflows.
        if (!std::isfinite(updated.x) || !std::isfinite(updated.y) ||
            !std::isfinite(updated.theta)) {
            break;
        }
        result.pose = updated;
    }
    // Only the convergence branch marks success. Failed solves and exhausting
    // the iteration budget leave converged=false; callers must check it.
    return result;
}

std::optional<MapPoint> Icp::match(const Eigen::Vector2d& source, double tau) const {
    std::optional<MapPoint> best;
    double bestDistance = tau;
    // Check a permitted layer's nearest candidate against the current best.
    // A null layer is allowed; the other enabled layer may still supply matches.
    auto consider = [&](const MapLayer* layer, bool isStatic) {
        if (!layer) return;
        auto candidate = layer->nearest(source, tau);
        if (!candidate || !candidate->p.allFinite()) return;
        const Eigen::Vector2d difference = source - candidate->p;
        const double distance = std::hypot(difference.x(), difference.y());
        // Enforce tau here as well as in MapLayer::nearest, and reject ties
        // after a best match exists. Static is considered first in mixed mode.
        if (!std::isfinite(distance) || distance > tau ||
            (best && distance >= bestDistance)) {
            return;
        }
        if (candidate->hasNormal) {
            // A zero, NaN or infinite normal cannot define a wall direction.
            // Normalize a valid one so its magnitude cannot change the fit.
            const double length = std::hypot(candidate->normal.x(), candidate->normal.y());
            if (!std::isfinite(length) || length <= 0.0) return;
            candidate->normal /= length;
        }
        // Layer identity is authoritative even if isStatic was left at its
        // default. Static matches win exact distance ties.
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
    if (!std::isfinite(error) || !std::isfinite(kappa) || kappa <= 0.0) return 0.0;
    // Geman-McClure, with kappa a distance scale (inches), as in the adaptive
    // threshold interface: w = [kappa^2 / (kappa^2 + error^2)]^2.
    // hypot avoids overflow from squaring a large residual or scale.
    // At zero error w=1; at |error|=kappa w=1/4; large errors have small weights.
    // The code computes (kappa / sqrt(kappa^2 + error^2))^4, the same formula.
    const double ratio = kappa / std::hypot(kappa, error);
    const double ratio2 = ratio * ratio;
    return ratio2 * ratio2;
}
