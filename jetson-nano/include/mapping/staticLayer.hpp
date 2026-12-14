#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>
#include <cstdint>

#include <Eigen/Dense>

#include "perception/lidar/icp.hpp"

/**
 * @class StaticLayer
 * @brief Static field map: the walls and fixed elements from the field YAML, sampled into points on a dense grid.
 *
 * Loaded once from the file field_map_tool slice writes, plus an optional per-venue offsets file.
 * Doesn't change while the robot runs, so load() also builds a table of each cell's distance to its nearest point,
 * which lets nearest() skip queries with no point in reach and search only as far as the nearest point can be.
 */
class StaticLayer : public MapLayer {
public:
    /**
     * @brief Loads the field slice at one scan height, applies the venue offsets and samples every shape.
     *
     * The current map is only replaced if the whole slice loads. If it doesn't load the reason is logged to stderr.
     *
     * @param fieldFile 3D field YAML from field_map_tool build, or a single 2D map from slice (height is then unused).
     * @param overrideFile Venue offsets YAML, or "" for none. Offsets move walls only, a name that isn't a wall of
     * the slice fails the load.
     * @param scanHeightIn Scan plane height above the tiles (in), picks the slice with z_min <= height < z_max.
     * @param voxelSizeIn Grid cell size (in).
     * @param spacingIn Largest gap between samples (in), at most voxelSizeIn / 2.
     * @return bool true if the map loaded, false if the file is bad or no slice holds the height.
     */
    bool load(const std::string& fieldFile, const std::string& overrideFile, double scanHeightIn, double voxelSizeIn, double spacingIn);

    /**
     * @brief Loads the robot's map at one scan height, using the LIDAR_STATIC_ file, venue, voxel and spacing settings.
     *
     * A relative file is looked for from where the program runs, then in the program's folder and each folder above it.
     *
     * @param scanHeightIn Scan plane height above the tiles (in), e.g. LIDAR_0_HEIGHT_IN.
     * @return bool true if the map loaded.
     */
    bool load(double scanHeightIn);

    /**
     * @brief Nearest map point to q within maxDist, searching the cells around q out to where the nearest point can be,
     * from the nearest-distance table. If two points are at exactly the same distance, either may be returned.
     *
     * @param q Query point, field frame (in).
     * @param maxDist Search radius (in).
     * @return std::optional<MapPoint> Nothing if no point is within maxDist. isStatic is always set, normal is the
     * surface normal at the point and hasNormal is true if that normal isn't zero.
     */
    std::optional<MapPoint> nearest(const Eigen::Vector2d& q, double maxDist) const override;

    /**
     * @brief Every sampled point.
     *
     * @return const std::vector<Eigen::Vector2d>& Field frame points (in).
     */
    const std::vector<Eigen::Vector2d>& points() const;

    /**
     * @brief Name of the wall or element a point was sampled from.
     *
     * @param pointIndex Index into points().
     * @return std::string_view The shape's name. Throws std::out_of_range if the index is past the end.
     */
    std::string_view sourceName(size_t pointIndex) const;

private:
    std::vector<Eigen::Vector2d> m_points; ///< sampled points, field frame (in)
    std::vector<std::string> m_sourceNames; ///< shape name of each point, same order as m_points
    std::vector<Eigen::Vector2d> m_normals; ///< unit normal of each point, zero if none, same order as m_points
    double m_voxelSizeIn = 1.0; ///< grid cell size (in)

    /**
     * @brief Adds evenly spaced points from start to end, both ends included.
     *
     * Each point gets the segment's unit perpendicular as its normal, or zero if start and end are the same.
     *
     * @param start First end of the segment, field frame (in).
     * @param end Second end of the segment, field frame (in).
     * @param spacing Largest gap between samples (in).
     * @param sourceName Name stored with each point.
     */
    void sampleSegment(const Eigen::Vector2d& start, const Eigen::Vector2d& end, double spacing, const std::string& sourceName);

    /**
     * @brief Adds evenly spaced points around a circle, at least 3.
     *
     * Each point gets the unit vector from the center out to it as its normal.
     *
     * @param center Circle center, field frame (in).
     * @param radius Circle radius (in).
     * @param spacing Largest gap between samples (in).
     * @param sourceName Name stored with each point.
     */
    void sampleCircle(const Eigen::Vector2d& center, double radius, double spacing, const std::string& sourceName);

    /**
     * @brief Samples every edge of a closed polygon, last vertex back to the first.
     *
     * @param vertices Polygon vertices in order, at least 3.
     * @param spacing Largest gap between samples (in).
     * @param sourceName Name stored with each point.
     */
    void samplePolygon(const std::vector<Eigen::Vector2d>& vertices, double spacing, const std::string& sourceName);

    /**
     * @brief A cell of the grid.
     */
    struct CellKey {
        int64_t x; ///< cell column
        int64_t y; ///< cell row

        bool operator==(const CellKey& other) const { return x == other.x && y == other.y; }
    };

    CellKey m_gridOrigin{0, 0}; ///< first cell of the dense grid, the points' bounding box minus the margin and a cell
    int64_t m_gridWidth = 0; ///< grid columns
    int64_t m_gridHeight = 0; ///< grid rows
    double m_gridMarginIn = 0.0; ///< distance past which m_cellNearestIn isn't known, a whole number of cells past the widest search radius (in)
    std::vector<uint32_t> m_cellStart; ///< start of each cell's points in m_cellPoints, row by row, plus one past the last
    std::vector<uint32_t> m_cellPoints; ///< indices into m_points, grouped by cell
    std::vector<float> m_cellNearestIn; ///< distance from each cell's center to its nearest point (in), infinity past m_gridMarginIn

    /**
     * @brief Grid cell that holds a point.
     *
     * @param point Field frame point (in).
     * @return CellKey The cell.
     */
    CellKey cellForPoint(const Eigen::Vector2d& point) const;

    /**
     * @brief Index of a cell in the dense grid.
     *
     * @param cell Grid cell.
     * @return std::optional<size_t> Its index, nothing if it's outside the grid.
     */
    std::optional<size_t> cellIndex(const CellKey& cell) const;

    /**
     * @brief Rebuilds the dense grid and m_cellNearestIn from m_points.
     *
     * @return bool false if the grid would have more than LIDAR_STATIC_MAX_GRID_CELLS cells.
     */
    bool buildGrid();

    /**
     * @brief nearest() by checking every point, for a query past the table's margin.
     *
     * @param q Query point, field frame (in).
     * @param maxDist Search radius (in).
     * @return std::optional<MapPoint> Nothing if no point is within maxDist.
     */
    std::optional<MapPoint> nearestBruteForce(const Eigen::Vector2d& q, double maxDist) const;
};
