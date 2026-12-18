#pragma once

#include <cstdint>
#include <unordered_set>
#include <vector>

#include "config/constants/lidarConstants.hpp"
#include "perception/lidar/deskew.hpp"

// the voxel constants must be in range, checked at compile time
static_assert(LIDAR_VOXEL_IN > 0.0, "LIDAR_VOXEL_IN must be positive");
static_assert(LIDAR_VOXEL_ALPHA > 0.0 && LIDAR_VOXEL_ALPHA <= 1.0, "LIDAR_VOXEL_ALPHA must be in (0, 1]");
static_assert(LIDAR_VOXEL_BETA >= 1.0 && LIDAR_VOXEL_BETA <= 2.0, "LIDAR_VOXEL_BETA must be in [1, 2]");

/**
 * @brief The two downsampled point sets from one deskewed cloud (KISS-ICP §III-B, in 2D).
 */
struct DownsampledCloud {
    uint64_t tRefUs = 0; ///< reference time of the deskewed cloud (us)
    std::vector<DeskewedPoint> merge; ///< P_merge, cell size alpha * v, updates the dynamic map
    std::vector<DeskewedPoint> icp; ///< P_hat, cell size beta * v from P_merge, registered by ICP
};

/**
 * @brief Double voxel downsampling: keeps the first point in each 2D cell, with its original coordinates.
 *
 * One instance per registration thread. The cell set is reused between frames, so not thread-safe.
 */
class VoxelDownsampler {
public:
    static constexpr double MERGE_CELL_IN = LIDAR_VOXEL_ALPHA * LIDAR_VOXEL_IN; ///< P_merge cell size, alpha * v (in)
    static constexpr double ICP_CELL_IN = LIDAR_VOXEL_BETA * LIDAR_VOXEL_IN; ///< P_hat cell size, beta * v (in)

    /**
     * @brief Constructs the downsampler with the cell sizes from lidarConstants.hpp.
     */
    VoxelDownsampler();

    /**
     * @brief Builds P_merge from the cloud, then P_hat from P_merge, so P_hat is a subset of P_merge is a subset of the cloud.
     *
     * @param cloud Deskewed cloud from ScanMerger::build().
     * @return DownsampledCloud Both point sets, with the cloud's reference time.
     */
    DownsampledCloud doubleDownsample(const DeskewedCloud& cloud);

    /**
     * @brief Packs a point's cell (floor(x / s), floor(y / s)) into one key.
     *
     * @param xIn Point x (in).
     * @param yIn Point y (in).
     * @param cellIn Cell size s (in).
     * @return uint64_t Cell key, unique per (cell x, cell y).
     */
    static uint64_t cellKey(double xIn, double yIn, double cellIn);
    
private:
    /**
     * @brief One voxel downsample pass: keeps the first point that lands in each cell of size cellIn.
     *
     * @param points Points to downsample, kept in their input order.
     * @param cellIn Cell size (in).
     * @return std::vector<DeskewedPoint> The kept points, original coordinates.
     */
    std::vector<DeskewedPoint> downsample(const std::vector<DeskewedPoint>& points, double cellIn);

    std::unordered_set<uint64_t> m_seen; ///< cells already taken this pass, cleared and reused every pass
};
