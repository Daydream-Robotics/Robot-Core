#include "mapping/staticLayer.hpp"

#include <stdexcept>
#include <cmath>
#include <algorithm>
#include <filesystem>
#include <iostream>
#include <limits>
#include <system_error>
#include <unordered_map>
#include <yaml-cpp/yaml.h>
#include <utility>

#include "config/constants/lidarConstants.hpp"
#include "config/constants/mathConstants.hpp"

namespace {


/**
 * @brief Finds a relative data file from where the program runs, then from the program's folder and each folder above it.
 *
 * @param path File path from lidarConstants.hpp, "" for none.
 * @return std::string The first path that exists, or path unchanged if it's empty, absolute, found from where the
 * program runs or not found anywhere.
 */
std::string resolveDataPath(const std::string& path) {
    namespace fs = std::filesystem;
    std::error_code ec;

    // if there's no path, it's absolute or it's there from where the program runs use it as is
    if (path.empty() || fs::path(path).is_absolute() || fs::exists(path, ec)) {
        return path;
    }

    // the running program's own file, on Linux only, elsewhere the path stays as is
    const fs::path exe = fs::read_symlink("/proc/self/exe", ec);
    if (ec) {
        return path;
    }

    // look in the program's folder, then each folder above it, build/MPCController finds jetson-nano/config/
    for (fs::path dir = exe.parent_path(); !dir.empty(); dir = dir.parent_path()) {
        const fs::path candidate = dir / path;
        if (fs::exists(candidate, ec)) {
            return candidate.string();
        }
        if (dir == dir.root_path()) {
            break;
        }
    }
    return path;
}

/**
 * @brief Reads a [x, y] pair from the YAML.
 *
 * @param node YAML sequence of two numbers.
 * @return Eigen::Vector2d The point (in). Throws std::invalid_argument if it isn't a finite pair within
 * LIDAR_STATIC_MAX_COORD_IN.
 */
Eigen::Vector2d readPoint(const YAML::Node& node) {
    if (!node || !node.IsSequence() || node.size() != 2) {
        throw std::invalid_argument("expected an [x, y] pair");
    }
    const Eigen::Vector2d point(node[0].as<double>(), node[1].as<double>());
    if (!point.allFinite() || point.cwiseAbs().maxCoeff() > LIDAR_STATIC_MAX_COORD_IN) {
        throw std::invalid_argument("field coordinate out of range");
    }
    return point;
}

/**
 * @brief Reads the venue offsets file into a map of shape name to offset.
 *
 * @param file Offsets YAML with an overrides: list of name, dx, dy.
 * @return std::unordered_map<std::string, Eigen::Vector2d> Offset per shape name (in). Throws
 * std::invalid_argument on a missing list, an empty name, a non-finite offset or a repeated name.
 */
std::unordered_map<std::string, Eigen::Vector2d> readOffsets(const std::string& file) {
    const YAML::Node entries = YAML::LoadFile(file)["overrides"];
    if (!entries || !entries.IsSequence()) {
        throw std::invalid_argument("offsets file has no overrides list");
    }

    std::unordered_map<std::string, Eigen::Vector2d> offsets;
    for (const auto& entry : entries) {
        const std::string name = entry["name"].as<std::string>();
        const Eigen::Vector2d offset(entry["dx"].as<double>(), entry["dy"].as<double>());
        if (name.empty() || !offset.allFinite() || !offsets.emplace(name, offset).second) {
            throw std::invalid_argument("bad or repeated offset");
        }
    }
    return offsets;
}

/**
 * @brief Picks the slice of a 3D field map that holds a scan height.
 *
 * @param file Parsed field YAML, either a 3D map with a slices: list or a single 2D map.
 * @param scanHeightIn Scan plane height above the tiles (in).
 * @return YAML::Node The slice with z_min <= scanHeightIn < z_max, or the file itself if it has no slices.
 * Throws std::invalid_argument if no slice holds the height.
 */
YAML::Node sliceAt(const YAML::Node& file, double scanHeightIn) {
    const YAML::Node slices = file["slices"];
    if (!slices) {
        return file;
    }
    for (const auto& slice : slices) {
        const double zMin = slice["z_min"].as<double>();
        const double zMax = slice["z_max"].as<double>();
        if (zMin <= scanHeightIn && scanHeightIn < zMax) {
            // the bottom edge only counts if there is a slice below it, under z = 0 is the floor
            const double edgeIn = zMin > 0.0 ? std::min(scanHeightIn - zMin, zMax - scanHeightIn) : zMax - scanHeightIn;

            // if the height is within LIDAR_STATIC_EDGE_WARN_IN of an edge warn that mount height error may see the
            // next slice
            if (edgeIn < LIDAR_STATIC_EDGE_WARN_IN) {
                std::cerr << "Static map: scan height " << scanHeightIn << " in is " << edgeIn << " in from its slice edge ("
                          << zMin << " to " << zMax << " in), mount height error may see the next slice\n";
            }

            // if a scan plane tilted by LIDAR_STATIC_TILT_WARN_DEG leaves the slice within LIDAR_R_MAX warn with the
            // range where it does
            const double tiltRangeIn = edgeIn / std::tan(LIDAR_STATIC_TILT_WARN_DEG * RAD_PER_DEG);
            if (tiltRangeIn < LIDAR_R_MAX) {
                std::cerr << "Static map: a scan plane tilted " << LIDAR_STATIC_TILT_WARN_DEG << " deg leaves its slice ("
                          << zMin << " to " << zMax << " in) past " << tiltRangeIn << " in, farther returns may hit "
                          << "shapes the map doesn't have at this height\n";
            }
            return slice;
        }
    }
    throw std::invalid_argument("no slice holds the scan height");
}

/**
 * @brief Checks that sampling a length doesn't go past LIDAR_STATIC_MAX_SAMPLES.
 *
 * @param lengthIn Length to sample (in).
 * @param spacingIn Largest gap between samples (in).
 * Throws std::invalid_argument if the length isn't finite or needs too many samples.
 */
void checkSampleCount(double lengthIn, double spacingIn) {
    if (!std::isfinite(lengthIn) || lengthIn / spacingIn > LIDAR_STATIC_MAX_SAMPLES) {
        throw std::invalid_argument("shape needs too many samples");
    }
}

}

/**
 * @brief Returns all sampled points in the
 * static field map.
 */
const std::vector<Eigen::Vector2d>& StaticLayer::points() const {
    return m_points;
}

/**
 * @brief Returns the name of the field element that
 * generated a point.
 */
std::string_view StaticLayer::sourceName(size_t pointIndex) const {
    if (pointIndex >= m_sourceNames.size()) {
        throw std::out_of_range("Invalid static map point index");
    }
    return m_sourceNames[pointIndex];
}

/**
 * @brief Loads field geometry from a YAML configuration.
 */
bool StaticLayer::load(const std::string& fieldFile, const std::string& overrideFile, double scanHeightIn, double voxelSizeIn, double spacingIn) {
    // if the grid or spacing is bad, return false so the current map is kept
    if (!std::isfinite(voxelSizeIn) || voxelSizeIn <= 0.0 || !std::isfinite(spacingIn) || spacingIn <= 0.0 ||
        spacingIn > voxelSizeIn / 2.0) {
        std::cerr << "Static map: voxel size " << voxelSizeIn << " in and spacing " << spacingIn
                  << " in need 0 < spacing <= voxel / 2\n";
        return false;
    }

    try {
        const YAML::Node config = sliceAt(YAML::LoadFile(fieldFile), scanHeightIn);
        const YAML::Node walls = config["walls"];
        if (!walls || !walls.IsSequence()) {
            throw std::invalid_argument("no walls list");
        }

        // venue offsets move walls only, element names change between slices
        auto offsets = overrideFile.empty() ? std::unordered_map<std::string, Eigen::Vector2d>{}
                                            : readOffsets(overrideFile);

        // fills a separate map so a failed load leaves this one as it was
        StaticLayer newMap;
        newMap.m_voxelSizeIn = voxelSizeIn;

        // walls are segments only
        for (const auto& wall : walls) {
            const std::string name = wall["name"].as<std::string>();
            if (wall["type"].as<std::string>() != "segment") {
                throw std::invalid_argument("wall " + name + " isn't a segment");
            }
            Eigen::Vector2d start = readPoint(wall["from"]);
            Eigen::Vector2d end = readPoint(wall["to"]);
            const auto offset = offsets.find(name);
            if (offset != offsets.end()) {
                start += offset->second;
                end += offset->second;
                offsets.erase(offset);
            }
            checkSampleCount((end - start).norm(), spacingIn);
            newMap.sampleSegment(start, end, spacingIn, name);
        }

        // if a venue offset names no wall of this slice fail so a typo doesn't go unnoticed
        if (!offsets.empty()) {
            throw std::invalid_argument("venue offset " + offsets.begin()->first + " in " + overrideFile +
                                        " matches no wall (south_wall, east_wall, north_wall, west_wall)");
        }

        // elements are optional, each a circle or a polygon
        const YAML::Node elements = config["elements"];
        if (elements && !elements.IsSequence()) {
            throw std::invalid_argument("elements isn't a list");
        }
        for (const auto& element : elements) {
            const std::string name = element["name"].as<std::string>();
            const std::string type = element["type"].as<std::string>();

            if (type == "circle") {
                const double radius = element["radius"].as<double>();
                if (!std::isfinite(radius) || radius <= 0.0 || radius > LIDAR_STATIC_MAX_COORD_IN) {
                    throw std::invalid_argument("element " + name + " has a bad radius");
                }
                checkSampleCount(TWO_PI * radius, spacingIn);
                newMap.sampleCircle(readPoint(element["center"]), radius, spacingIn, name);
            }
            else if (type == "polygon") {
                const YAML::Node points = element["points"];
                if (!points || !points.IsSequence() || points.size() < 3) {
                    throw std::invalid_argument("element " + name + " needs at least 3 points");
                }
                std::vector<Eigen::Vector2d> vertices;
                vertices.reserve(points.size());
                for (const auto& coordinate : points) {
                    vertices.push_back(readPoint(coordinate));
                }

                double perimeter = 0.0;
                for (size_t i = 0; i < vertices.size(); ++i) {
                    perimeter += (vertices[(i + 1) % vertices.size()] - vertices[i]).norm();
                }
                checkSampleCount(perimeter, spacingIn);
                newMap.samplePolygon(vertices, spacingIn, name);
            }
            else {
                throw std::invalid_argument("element " + name + " has unknown type " + type);
            }
        }

        if (!newMap.buildGrid()) {
            return false; // buildGrid logs why
        }
        *this = std::move(newMap);
        return true;
    }
    catch (const std::exception& e) {
        // if the YAML is malformed or a shape is bad log why and return false so the current map is kept
        std::cerr << "Static map: can't load " << fieldFile << " at z = " << scanHeightIn << " in: " << e.what() << '\n';
        return false;
    }
}

/**
 * @brief Loads the robot's map at one scan height from the LIDAR_STATIC_ settings.
 */
bool StaticLayer::load(double scanHeightIn) {
    // relative files are found from where the program runs or from the program's folder up
    return load(resolveDataPath(LIDAR_STATIC_MAP_FILE), resolveDataPath(LIDAR_STATIC_VENUE_FILE), scanHeightIn,
                LIDAR_STATIC_VOXEL_IN, LIDAR_STATIC_SPACING_IN);
}

/**
 * @brief Samples evenly spaced points along a line segment.
 */
void StaticLayer::sampleSegment(const Eigen::Vector2d& start, const Eigen::Vector2d& end, double spacing, const std::string& sourceName) {
    if (!std::isfinite(spacing) || spacing <= 0.0) {
        throw std::invalid_argument("sample spacing must be positive and finite");
    }

    // at least one interval, so a zero-length segment still adds both ends
    const Eigen::Vector2d delta = end - start;
    const double length = delta.norm();
    const size_t intervals = std::max<size_t>(1, static_cast<size_t>(std::ceil(length / spacing)));

    // normal is the segment turned 90 degrees and scaled to length 1, zero if start and end are the same point
    const Eigen::Vector2d normal =
        length > 0.0 ? Eigen::Vector2d(-delta.y() / length, delta.x() / length) : Eigen::Vector2d(0.0, 0.0);

    for (size_t i = 0; i <= intervals; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(intervals);
        m_points.push_back(start + t * delta);
        m_sourceNames.push_back(sourceName);
        m_normals.push_back(normal);
    }
}

/**
 * @brief Samples points along a circle's circumference.
 */
void StaticLayer::sampleCircle(const Eigen::Vector2d& center, double radius, double spacing, const std::string& sourceName) {
    if (!center.allFinite() || !std::isfinite(radius) || radius <= 0.0 || !std::isfinite(spacing) ||
        spacing <= 0.0) {
        throw std::invalid_argument("circle needs a finite center and positive radius and spacing");
    }

    const size_t count = std::max<size_t>(3, static_cast<size_t>(std::ceil(TWO_PI * radius / spacing)));

    for (size_t i = 0; i < count; ++i) {
        const double angle = TWO_PI * static_cast<double>(i) / static_cast<double>(count);
        const Eigen::Vector2d radial(std::cos(angle), std::sin(angle));
        m_points.push_back(center + radius * radial);
        m_sourceNames.push_back(sourceName);
        m_normals.push_back(radial);
    }
}

/**
 * @brief Samples every edge of a closed polygon
 */
void StaticLayer::samplePolygon(const std::vector<Eigen::Vector2d>& vertices, double spacing, const std::string& sourceName) {
    if (vertices.size() < 3) {
        throw std::invalid_argument("polygon needs at least 3 vertices");
    }

    // the last edge goes from the last vertex back to the first
    for (size_t i = 0; i < vertices.size(); ++i) {
        sampleSegment(vertices[i], vertices[(i + 1) % vertices.size()], spacing, sourceName);
    }
}

/**
 * @brief Converts a field coordinate into a grid cell.
 */
StaticLayer::CellKey StaticLayer::cellForPoint(const Eigen::Vector2d& point) const {
    return {static_cast<int64_t>(std::floor(point.x() / m_voxelSizeIn)),
            static_cast<int64_t>(std::floor(point.y() / m_voxelSizeIn))};
}

/**
 * @brief Builds the dense grid and the nearest-point distance of each cell from the sampled points.
 */
bool StaticLayer::buildGrid() {
    m_cellStart.clear();
    m_cellPoints.clear();
    m_cellNearestIn.clear();
    m_gridWidth = 0;
    m_gridHeight = 0;
    if (m_points.empty()) {
        return true;
    }

    // the nearest-distance table is exact out to the margin, a whole number of cells past the widest search radius
    const int64_t reachCells = static_cast<int64_t>(std::ceil(std::max(LIDAR_TAU_MAX, LIDAR_RELOC_TAU_IN) / m_voxelSizeIn)) + 1;
    m_gridMarginIn = static_cast<double>(reachCells) * m_voxelSizeIn;

    // the points' bounding box plus the margin and a cell, so every cell within the margin of a point is in the grid
    Eigen::Vector2d lo = m_points[0];
    Eigen::Vector2d hi = m_points[0];
    for (const Eigen::Vector2d& p : m_points) {
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
    }
    const Eigen::Vector2d margin(m_gridMarginIn + m_voxelSizeIn, m_gridMarginIn + m_voxelSizeIn);
    m_gridOrigin = cellForPoint(lo - margin);
    const CellKey last = cellForPoint(hi + margin);
    m_gridWidth = last.x - m_gridOrigin.x + 1;
    m_gridHeight = last.y - m_gridOrigin.y + 1;

    // if the points spread too far for the grid, fail the load instead of allocating it
    if (m_gridWidth * m_gridHeight > LIDAR_STATIC_MAX_GRID_CELLS) {
        std::cerr << "Static map: points span " << (hi - lo).x() << " by " << (hi - lo).y() << " in, a " << m_gridWidth << " by "
                  << m_gridHeight << " cell grid is over LIDAR_STATIC_MAX_GRID_CELLS (" << LIDAR_STATIC_MAX_GRID_CELLS
                  << "). Check the map and venue file for a point far off the field\n";
        m_gridWidth = 0;
        m_gridHeight = 0;
        return false;
    }
    const size_t cellCount = static_cast<size_t>(m_gridWidth * m_gridHeight);

    // point indices grouped by cell: count each cell's points, turn the counts into start offsets, then fill
    m_cellStart.assign(cellCount + 1, 0);
    for (const Eigen::Vector2d& p : m_points) {
        ++m_cellStart[*cellIndex(cellForPoint(p)) + 1];
    }
    for (size_t c = 0; c < cellCount; ++c) {
        m_cellStart[c + 1] += m_cellStart[c];
    }
    m_cellPoints.resize(m_points.size());
    std::vector<uint32_t> fill(m_cellStart.begin(), m_cellStart.end() - 1);
    for (size_t i = 0; i < m_points.size(); ++i) {
        m_cellPoints[fill[*cellIndex(cellForPoint(m_points[i]))]++] = static_cast<uint32_t>(i);
    }

    // distance from each cell's center to its nearest point. a point within the margin of a center is at most reachCells
    // cells from it, so checking those cells for every point gives the exact distance up to the margin
    m_cellNearestIn.assign(cellCount, std::numeric_limits<float>::infinity());
    for (const Eigen::Vector2d& p : m_points) {
        const CellKey home = cellForPoint(p);
        for (int64_t x = home.x - reachCells; x <= home.x + reachCells; ++x) {
            for (int64_t y = home.y - reachCells; y <= home.y + reachCells; ++y) {
                const std::optional<size_t> c = cellIndex({x, y});
                if (!c) {
                    continue;
                }
                const Eigen::Vector2d center((static_cast<double>(x) + 0.5) * m_voxelSizeIn, (static_cast<double>(y) + 0.5) * m_voxelSizeIn);
                m_cellNearestIn[*c] = std::min(m_cellNearestIn[*c], static_cast<float>((p - center).norm()));
            }
        }
    }

    // past the margin a point outside those cells could be nearer, so the distance isn't known there
    for (float& d : m_cellNearestIn) {
        if (d > m_gridMarginIn) {
            d = std::numeric_limits<float>::infinity();
        }
    }
    return true;
}

/**
 * @brief Index of a cell in the dense grid.
 */
std::optional<size_t> StaticLayer::cellIndex(const CellKey& cell) const {
    const int64_t x = cell.x - m_gridOrigin.x;
    const int64_t y = cell.y - m_gridOrigin.y;
    if (x < 0 || y < 0 || x >= m_gridWidth || y >= m_gridHeight) {
        return std::nullopt;
    }
    return static_cast<size_t>(y * m_gridWidth + x);
}

/**
 * @brief Finds the closest static map point within maxDist.
 */
std::optional<MapPoint> StaticLayer::nearest(const Eigen::Vector2d& q, double maxDist) const {
    if (!q.allFinite() || !std::isfinite(maxDist) || maxDist < 0.0 || m_points.empty()) {
        return std::nullopt;
    }

    // q's nearest point is within halfDiag of its cell's nearest distance, either way
    const double halfDiag = m_voxelSizeIn * std::sqrt(0.5);
    const CellKey home = cellForPoint(q);
    const std::optional<size_t> homeIndex = cellIndex(home);
    const double cellNearest = homeIndex ? static_cast<double>(m_cellNearestIn[*homeIndex]) : std::numeric_limits<double>::infinity();

    // if q is outside the grid or its cell has no point within the margin, the nearest point is over the margin from
    // the cell's center, so over the margin minus halfDiag from q
    if (!std::isfinite(cellNearest)) {
        if (maxDist <= m_gridMarginIn - halfDiag) {
            return std::nullopt;
        }
        return nearestBruteForce(q, maxDist);
    }

    // if even the closest a point could be is past maxDist, return nothing
    if (cellNearest - halfDiag > maxDist) {
        return std::nullopt;
    }

    // search out to the nearest point's furthest possible distance (with a little slack for the float table), ring by
    // ring around q's cell, and stop once no point in the next ring can beat the best so far
    const double searchIn = std::min(maxDist, cellNearest + halfDiag + 1e-3);
    const int64_t rings = static_cast<int64_t>(std::ceil(searchIn / m_voxelSizeIn));
    std::optional<size_t> nearestIndex = std::nullopt;
    double bestDistSquared = maxDist * maxDist;

    auto searchCell = [&](int64_t x, int64_t y) {
        const std::optional<size_t> c = cellIndex({x, y});
        if (!c) {
            return;
        }
        for (uint32_t k = m_cellStart[*c]; k < m_cellStart[*c + 1]; ++k) {
            const size_t index = m_cellPoints[k];
            const double distSquared = (m_points[index] - q).squaredNorm();
            if (distSquared <= bestDistSquared) {
                bestDistSquared = distSquared;
                nearestIndex = index;
            }
        }
    };

    for (int64_t ring = 0; ring <= rings; ++ring) {
        // cells whose larger offset from q's cell is exactly ring
        if (ring == 0) {
            searchCell(home.x, home.y);
        }
        else {
            for (int64_t d = -ring; d <= ring; ++d) {
                searchCell(home.x + d, home.y - ring);
                searchCell(home.x + d, home.y + ring);
            }
            for (int64_t d = -ring + 1; d <= ring - 1; ++d) {
                searchCell(home.x - ring, home.y + d);
                searchCell(home.x + ring, home.y + d);
            }
        }

        // points in the next ring are at least ring cells away from q
        const double nextRingIn = static_cast<double>(ring) * m_voxelSizeIn;
        if (nearestIndex && bestDistSquared <= nextRingIn * nextRingIn) {
            break;
        }
    }

    // if nothing was within maxDist, return nothing
    if (!nearestIndex) {
        return std::nullopt;
    }

    MapPoint match;
    match.p = m_points[*nearestIndex];
    match.normal = m_normals[*nearestIndex];
    match.hasNormal = !match.normal.isZero();
    match.isStatic = true;

    return match;
}

/**
 * @brief Finds the closest static map point within maxDist by checking every point.
 */
std::optional<MapPoint> StaticLayer::nearestBruteForce(const Eigen::Vector2d& q, double maxDist) const {
    std::optional<size_t> nearestIndex = std::nullopt;
    double bestDistSquared = maxDist * maxDist;
    for (size_t index = 0; index < m_points.size(); ++index) {
        const double distSquared = (m_points[index] - q).squaredNorm();
        if (distSquared <= bestDistSquared) {
            bestDistSquared = distSquared;
            nearestIndex = index;
        }
    }

    // if nothing was within maxDist, return nothing
    if (!nearestIndex) {
        return std::nullopt;
    }

    MapPoint match;
    match.p = m_points[*nearestIndex];
    match.normal = m_normals[*nearestIndex];
    match.hasNormal = !match.normal.isZero();
    match.isStatic = true;

    return match;
}
