#include "mapping/dynamicLayer.hpp"

#include <cmath>
#include <algorithm>

#include "localization/ekf/se2.hpp"
#include "perception/lidar/voxelDownsample.hpp"

DynamicLayer::DynamicLayer(const MapLayer* staticLayer): m_static(staticLayer) {}

void DynamicLayer::update(const std::vector<DeskewedPoint>& merge, const Pose& pose, uint64_t tUs) {
    // static layer search radius for the near-wall skip
    const double skipDistIn = LIDAR_DYN_STATIC_SKIP_MULT * LIDAR_VOXEL_IN;

    for (const DeskewedPoint& point : merge) {
        // robot frame to field frame, same convention as deskew
        const Pose field = se2::compose(pose, Pose{point.xIn, point.yIn, 0.0});

        // walls are already in the static layer, don't duplicate them
        if (m_static != nullptr && m_static->nearest(Eigen::Vector2d(field.x, field.y), skipDistIn).has_value()) {
            continue;
        }

        // creates the voxel if it's new
        Voxel& voxel = m_voxels[VoxelDownsampler::cellKey(field.x, field.y, LIDAR_VOXEL_IN)];

        // re-observed even if full, so it isn't pruned by the TTL
        voxel.lastSeenUs = tUs;

        // full voxels ignore new points
        if (voxel.points.size() < LIDAR_DYN_MAX_PER_VOXEL) {
            voxel.points.emplace_back(field.x, field.y);
            m_pointCount++;
        }
    }
}

void DynamicLayer::pruneOutside(const Pose& pose, double rangeMaxIn) {
    const double rangeMaxSq = rangeMaxIn * rangeMaxIn;

    for (auto it = m_voxels.begin(); it != m_voxels.end();) {
        const Voxel& voxel = it->second;

        // distance from the robot to the first point in the voxel, squared, as in KISS §III-C
        const double dx = voxel.points[0].x() - pose.x;
        const double dy = voxel.points[0].y() - pose.y;
        const double distSq = dx * dx + dy * dy;

        // outside the max range
        if (distSq > rangeMaxSq) {
            m_pointCount -= voxel.points.size();
            it = m_voxels.erase(it);
        }
        else {
            ++it;
        }
    }
}

void DynamicLayer::expire(uint64_t tUs) {
    for (auto it = m_voxels.begin(); it != m_voxels.end();) {
        const Voxel& voxel = it->second;

        // not re-observed recently, likely a robot or game piece that moved
        const bool expired = tUs > voxel.lastSeenUs && tUs - voxel.lastSeenUs > LIDAR_DYN_TTL_US;

        if (expired) {
            m_pointCount -= voxel.points.size();
            it = m_voxels.erase(it);
        }
        else {
            ++it;
        }
    }
}

std::optional<MapPoint> DynamicLayer::nearest(const Eigen::Vector2d& q, double maxDist) const {
    if (m_voxels.empty() || !(maxDist > 0.0)) {
        return std::nullopt;
    }

    // q's cell, and how many cells out a point within maxDist can be (3×3 when maxDist <= v)
    const int64_t cx = static_cast<int64_t>(std::floor(q.x() / LIDAR_VOXEL_IN));
    const int64_t cy = static_cast<int64_t>(std::floor(q.y() / LIDAR_VOXEL_IN));
    const int64_t r = std::max<int64_t>(1, static_cast<int64_t>(std::ceil(maxDist / LIDAR_VOXEL_IN)));

    double bestDistSq = maxDist * maxDist;
    const Eigen::Vector2d* best = nullptr;

    for (int64_t i = cx - r; i <= cx + r; ++i) {
        for (int64_t j = cy - r; j <= cy + r; ++j) {
            // cell center, so cellKey lands in cell (i, j)
            const double centerX = (static_cast<double>(i) + 0.5) * LIDAR_VOXEL_IN;
            const double centerY = (static_cast<double>(j) + 0.5) * LIDAR_VOXEL_IN;

            const auto found = m_voxels.find(VoxelDownsampler::cellKey(centerX, centerY, LIDAR_VOXEL_IN));
            if (found == m_voxels.end()) {
                continue;
            }

            for (const Eigen::Vector2d& p : found->second.points) {
                const double dx = p.x() - q.x();
                const double dy = p.y() - q.y();
                const double distSq = dx * dx + dy * dy;
                if (distSq <= bestDistSq) {
                    bestDistSq = distSq;
                    best = &p;
                }
            }
        }
    }

    if (best == nullptr) {
        return std::nullopt;
    }

    // loose points have no normal, so ICP matches them point-to-point
    MapPoint match;
    match.p = *best;
    return match;
}

void DynamicLayer::reset() {
    m_voxels.clear();
    m_pointCount = 0;
}

std::size_t DynamicLayer::voxelCount() const {
    return m_voxels.size();
}

std::size_t DynamicLayer::pointCount() const {
    return m_pointCount;
}