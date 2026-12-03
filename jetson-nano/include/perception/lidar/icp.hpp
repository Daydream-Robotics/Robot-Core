#pragma once

#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "config/constants.h"
#include "localization/odometry.hpp"

/**
 * @brief One point of a map layer.
 */
struct MapPoint {
    Eigen::Vector2d p = Eigen::Vector2d::Zero(); ///< field frame (in)
    Eigen::Vector2d normal = Eigen::Vector2d::Zero(); ///< wall normal, if hasNormal
    bool hasNormal = false; ///< true if normal is set, then the match is point-to-line
    bool isStatic = false; ///< true if it came from the static map (#144)
};

/**
 * @brief A map ICP can search, implemented by the static map (#144) and local map (#145).
 */
class MapLayer {
public:
    virtual ~MapLayer() = default;

    /**
     * @brief Nearest map point to q within maxDist.
     *
     * @param q Query point, field frame (in).
     * @param maxDist Search radius (in).
     * @return std::optional<MapPoint> Nothing if no point is within maxDist.
     */
    virtual std::optional<MapPoint> nearest(const Eigen::Vector2d& q, double maxDist) const = 0;
};

/**
 * @brief Which map layers ICP matches against.
 */
enum class IcpMapMode { STATIC_ONLY, STATIC_PLUS_LOCAL, LOCAL_ONLY };

/**
 * @brief Result of one ICP alignment, with the health outputs #151 uses.
 */
struct IcpResult {
    Pose pose{0.0, 0.0, 0.0}; ///< absolute field pose
    Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero(); ///< H = Σ wJᵀJ about the robot's pose, for #151
    int correspondences = 0; ///< matched points, both layers
    int staticCorrespondences = 0; ///< matched points against the static layer only
    double inlierRatio = 0.0; ///< correspondences over source points
    double meanResidual = 0.0; ///< weighted mean residual of the final iteration (in)
    int iterations = 0; ///< Gauss–Newton iterations run
    bool converged = false; ///< true if ‖Δ‖ < LIDAR_ICP_CONVERGENCE before LIDAR_ICP_MAX_ITERS
    bool degenerate = false; ///< true if a direction of H was too weak to solve, e.g. along a single wall
};

/**
 * @brief Robust ICP in SE(2) (#148). Point-to-line where a normal exists, point-to-point otherwise.
 */
class Icp {
public:
    /**
     * @brief Sets up ICP against the given layers. Either layer may be nullptr if the mode doesn't use it.
     *
     * @param staticMap Static field map (#144).
     * @param localMap Local map (#145).
     * @param mode Which layers to match against.
     */
    Icp(const MapLayer* staticMap, const MapLayer* localMap, IcpMapMode mode = IcpMapMode::STATIC_PLUS_LOCAL);

    /**
     * @brief Aligns robot-frame points to the map, starting from tInit.
     *
     * @param points Downsampled scan points P̂, robot frame (in).
     * @param tInit Initial field pose from the EKF.
     * @param tau Max correspondence distance τ_t (in), from #147.
     * @param sigma Adaptive threshold σ_t (in), from #147, kappa = (sigma / 3)^2.
     * @return IcpResult Absolute field pose and health outputs.
     */
    IcpResult align(const std::vector<Eigen::Vector2d>& points, const Pose& tInit, double tau, double sigma) const;

private:
    /**
     * @brief Nearer match from the layers the mode allows.
     *
     * @param s Source point, field frame (in).
     * @param tau Max correspondence distance (in).
     * @return std::optional<MapPoint> Nothing if no layer has a point within tau.
     */
    std::optional<MapPoint> match(const Eigen::Vector2d& s, double tau) const;

    /**
     * @brief Geman–McClure IRLS weight.
     *
     * @param e Residual (in).
     * @param kappa Kernel scale (in²).
     * @return double kappa / (kappa + e^2)^2, 0 if e or kappa isn't usable.
     */
    static double weight(double e, double kappa);

    const MapLayer* m_staticMap = nullptr; ///< static map (#144)
    const MapLayer* m_localMap = nullptr; ///< local map (#145)
    IcpMapMode m_mode; ///< which layers to match against
};
