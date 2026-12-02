#pragma once

#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "config/constants.h"
#include "localization/odometry.hpp"

struct MapPoint {
    Eigen::Vector2d p = Eigen::Vector2d::Zero(); // field frame (in)
    Eigen::Vector2d normal = Eigen::Vector2d::Zero(); // wall normal, if hasNormal
    bool hasNormal = false;
    bool isStatic = false;
};

// implemented by the static map (#144) and local map (#145)
class MapLayer {
public:
    virtual ~MapLayer() = default;
    virtual std::optional<MapPoint> nearest(const Eigen::Vector2d& q, double maxDist) const = 0;
};

enum class IcpMapMode { STATIC_ONLY, STATIC_PLUS_LOCAL, LOCAL_ONLY };

struct IcpResult {
    Pose pose{0.0, 0.0, 0.0}; // absolute field pose
    Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero(); // for #151
    int correspondences = 0;
    int staticCorrespondences = 0;
    int iterations = 0;
    bool converged = false;
};

/**
 * @brief Robust ICP in SE(2) (#148). Point-to-line where a normal exists, point-to-point otherwise.
 */
class Icp {
public:
    Icp(const MapLayer* staticMap, const MapLayer* localMap, IcpMapMode mode = IcpMapMode::STATIC_PLUS_LOCAL);

    IcpResult align(const std::vector<Eigen::Vector2d>& points, const Pose& tInit, double tau, double sigma) const;

private:
    std::optional<MapPoint> match(const Eigen::Vector2d& s, double tau) const;
    static double weight(double e, double kappa);

    const MapLayer* m_staticMap = nullptr;
    const MapLayer* m_localMap = nullptr;
    IcpMapMode m_mode;
};