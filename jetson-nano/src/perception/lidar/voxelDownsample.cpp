#include "perception/lidar/voxelDownsample.hpp"

#include <cmath>

VoxelDownsampler::VoxelDownsampler() {
    // TODO: reserve m_seen for about one cloud's worth of cells
}

DownsampledCloud VoxelDownsampler::doubleDownsample(const DeskewedCloud& cloud) {
    DownsampledCloud result;
    // same reference time as deskewed cloud
    result.tRefUs = cloud.tRefUs;
    // P_merge, fine grid, for the map
    result.merge = downsample(cloud.points, MERGE_CELL_IN);
    // P_hat from P_merge, coarse grid, for ICP
    result.icp = downsample(result.merge, ICP_CELL_IN);

    return result;
}

std::vector<DeskewedPoint> VoxelDownsampler::downsample(const std::vector<DeskewedPoint>& points, double cellIn) {
    m_seen.clear();

    std::vector<DeskewedPoint> kept;
    kept.reserve(points.size());

    for (const DeskewedPoint& point : points) {
        // first point in its cell, keep it with its original coordinates
        if (m_seen.insert(cellKey(point.xIn, point.yIn, cellIn)).second) {
            kept.push_back(point);
        }
    }

    return kept;
}

uint64_t VoxelDownsampler::cellKey(double xIn, double yIn, double cellIn) {
    // cell column and row
    const int32_t cx = static_cast<int32_t>(std::floor(xIn / cellIn));
    const int32_t cy = static_cast<int32_t>(std::floor(yIn / cellIn));
    // column in the top 32 bits, row in the bottom 32
    return (static_cast<uint64_t>(static_cast<uint32_t>(cx)) << 32) | static_cast<uint32_t>(cy);
}
