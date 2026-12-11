#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>

#include "config/constants.h"
#include "localization/odometry.hpp"
#include "perception/lidar/deskew.hpp"
#include "perception/lidar/icp.hpp"

/**
 * @brief Dynamic local map: a 2D voxel hash grid for geometry the field file doesn't include (KISS-ICP §III-C, in 2D).
 *
 * Holds robots, game pieces and other non-field returns. Voxels farther than r_max or not re-observed
 * within LIDAR_DYN_TTL_US are pruned. Owned by the registration thread, so not thread-safe.
 */
class DynamicLayer : public MapLayer {
public:
    /**
     * @brief Sets up an empty map that skips points near the static layer.
     *
     * @param staticLayer Static field map layer (StaticLayer) or a stand-in, not owned. nullptr turns off the near-wall skip.
     */
    explicit DynamicLayer(const MapLayer* staticLayer);

    /**
     * @brief Adds a registered cloud to the map.
     *
     * Each point goes to the field frame through pose. Points within LIDAR_DYN_STATIC_SKIP_MULT * v of
     * the static layer are skipped. A voxel hit by a point is marked seen at tUs, even if it is full.
     *
     * @param merge P_merge from VoxelDownsampler::doubleDownsample(), robot frame (in).
     * @param pose Field pose T_t from ICP.
     * @param tUs Reference time of the cloud (us).
     */
    void update(const std::vector<DeskewedPoint>& merge, const Pose& pose, uint64_t tUs);

    /**
     * @brief Drops voxels farther than rangeMaxIn from the robot. Needs a trusted pose, so call it only after a frame
     * passes. The TTL is enforced separately by expire().
     *
     * @param pose Current field pose of the robot.
     * @param rangeMaxIn r_max, max distance from the robot to keep a voxel (in).
     */
    void pruneOutside(const Pose& pose, double rangeMaxIn);

    /**
     * @brief Drops voxels not seen for LIDAR_DYN_TTL_US. Needs no pose, so call it every frame before ICP, so
     * rejected or warm-up frames can't leave stale voxels (moved robots or game pieces) in the map.
     *
     * @param tUs Current time (us).
     */
    void expire(uint64_t tUs);

    /**
     * @brief Nearest map point to q within maxDist, searching the cells around q.
     *
     * @param q Query point, field frame (in).
     * @param maxDist Search radius (in).
     * @return std::optional<MapPoint> Nothing if no point is within maxDist. Never has a normal or isStatic.
     */
    std::optional<MapPoint> nearest(const Eigen::Vector2d& q, double maxDist) const override;

    /**
     * @brief Clears every voxel (call on pose reset, A10, or after repeated ICP health failures).
     */
    void reset();

    /**
     * @brief Number of voxels in the map.
     *
     * @return std::size_t Voxel count.
     */
    std::size_t voxelCount() const;

    /**
     * @brief Number of points across all voxels.
     *
     * @return std::size_t Point count.
     */
    std::size_t pointCount() const;

private:
    /**
     * @brief One cell of the hash grid.
     */
    struct Voxel {
        std::vector<Eigen::Vector2d> points; ///< field frame (in), at most LIDAR_DYN_MAX_PER_VOXEL
        uint64_t lastSeenUs = 0; ///< last update() that hit this voxel (us)
    };

    std::unordered_map<uint64_t, Voxel> m_voxels; ///< keyed by VoxelDownsampler::cellKey with cell size v
    const MapLayer* m_static = nullptr; ///< for the near-wall skip, not owned, may be nullptr
    std::size_t m_pointCount = 0; ///< running total so pointCount() is O(1)
};
