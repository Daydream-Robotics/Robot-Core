#include "perception/lidar/voxelDownsample.hpp"

#include <cmath>

VoxelDownsampler::VoxelDownsampler() {
    // TODO: reserve m_seen for about one cloud's worth of cells
}

DownsampledCloud VoxelDownsampler::downsample(const DeskewedCloud& cloud) {
    // TODO: result.tRefUs = cloud.tRefUs
    // TODO: result.merge = keepFirstPerCell(cloud.points, MERGE_CELL_IN)
    // TODO: result.icp = keepFirstPerCell(result.merge, ICP_CELL_IN)
    (void)cloud;
    return DownsampledCloud{};
}

std::vector<DeskewedPoint> VoxelDownsampler::keepFirstPerCell(const std::vector<DeskewedPoint>& points, double cellIn) {
    // TODO: clear m_seen, reserve the output for points.size()
    // TODO: for each point, keep it only if m_seen.insert(cellKey(...)).second is true
    (void)points;
    (void)cellIn;
    return {};
}

uint64_t VoxelDownsampler::cellKey(double xIn, double yIn, double cellIn) {
    // TODO: cx = floor(xIn / cellIn), cy = floor(yIn / cellIn) as int32_t
    // TODO: key = (uint64_t(uint32_t(cx)) << 32) | uint32_t(cy)
    (void)xIn;
    (void)yIn;
    (void)cellIn;
    return 0;
}
