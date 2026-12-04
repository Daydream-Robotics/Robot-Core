#include "mapping/staticLayer.hpp"

#include <stdexcept>
#include <cmath>
#include <algorithm>
#include <iostream>
#include <yaml-cpp/yaml.h>
#include <utility>

#include "config/constants.h"

namespace {

constexpr double TWO_PI = 2.0 * M_PI;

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
            // if the height is within LIDAR_STATIC_EDGE_WARN_IN of an edge, warn since mount tilt may see the next slice
            const double edgeIn = std::min(scanHeightIn - zMin, zMax - scanHeightIn);
            if (edgeIn < LIDAR_STATIC_EDGE_WARN_IN) {
                std::cerr << "Static map: scan height " << scanHeightIn << " in is " << edgeIn << " in from its slice edge ("
                          << zMin << " to " << zMax << " in), mount tilt may see the next slice\n";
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
        return false;
    }

    try {
        const YAML::Node config = sliceAt(YAML::LoadFile(fieldFile), scanHeightIn);
        const YAML::Node walls = config["walls"];
        if (!walls || !walls.IsSequence()) {
            return false;
        }

        const auto offsets = overrideFile.empty() ? std::unordered_map<std::string, Eigen::Vector2d>{}
                                                  : readOffsets(overrideFile);

        // shifts a point by its shape's venue offset, if it has one
        auto applyOffset = [&](Eigen::Vector2d point, const std::string& name) {
            const auto it = offsets.find(name);
            if (it != offsets.end()) {
                point += it->second;
            }
            return point;
        };

        // fills a separate map so a failed load leaves this one as it was
        StaticLayer newMap;
        newMap.m_voxelSizeIn = voxelSizeIn;

        // walls are segments only
        for (const auto& wall : walls) {
            const std::string name = wall["name"].as<std::string>();
            if (wall["type"].as<std::string>() != "segment") {
                return false;
            }
            const Eigen::Vector2d start = applyOffset(readPoint(wall["from"]), name);
            const Eigen::Vector2d end = applyOffset(readPoint(wall["to"]), name);
            checkSampleCount((end - start).norm(), spacingIn);
            newMap.sampleSegment(start, end, spacingIn, name);
        }

        // elements are optional, each a circle or a polygon
        const YAML::Node elements = config["elements"];
        if (elements && !elements.IsSequence()) {
            return false;
        }
        for (const auto& element : elements) {
            const std::string name = element["name"].as<std::string>();
            const std::string type = element["type"].as<std::string>();

            if (type == "circle") {
                const double radius = element["radius"].as<double>();
                if (!std::isfinite(radius) || radius <= 0.0 || radius > LIDAR_STATIC_MAX_COORD_IN) {
                    return false;
                }
                checkSampleCount(TWO_PI * radius, spacingIn);
                newMap.sampleCircle(applyOffset(readPoint(element["center"]), name), radius, spacingIn, name);
            }
            else if (type == "polygon") {
                const YAML::Node points = element["points"];
                if (!points || !points.IsSequence() || points.size() < 3) {
                    return false;
                }
                std::vector<Eigen::Vector2d> vertices;
                vertices.reserve(points.size());
                for (const auto& coordinate : points) {
                    vertices.push_back(applyOffset(readPoint(coordinate), name));
                }

                double perimeter = 0.0;
                for (size_t i = 0; i < vertices.size(); ++i) {
                    perimeter += (vertices[(i + 1) % vertices.size()] - vertices[i]).norm();
                }
                checkSampleCount(perimeter, spacingIn);
                newMap.samplePolygon(vertices, spacingIn, name);
            }
            else {
                return false;
            }
        }

        newMap.buildGrid();
        *this = std::move(newMap);
        return true;
    }
    catch (const std::exception&) {
        // if the YAML is malformed or a shape is bad, return false so the current map is kept
        return false;
    }
}

/**
 * @brief Loads the robot's map at one scan height from the LIDAR_STATIC_ settings.
 */
bool StaticLayer::load(double scanHeightIn) {
    return load(LIDAR_STATIC_MAP_FILE, LIDAR_STATIC_VENUE_FILE, scanHeightIn, LIDAR_STATIC_VOXEL_IN, LIDAR_STATIC_SPACING_IN);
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
 * @brief Builds the spatial hash grid from sampled points.
 */
void StaticLayer::buildGrid() {
    m_grid.clear();
    for (size_t i = 0; i < m_points.size(); ++i) {
        m_grid[cellForPoint(m_points[i])].push_back(i);
    }
}

/**
 * @brief Finds the closest static map point within maxDist.
 */
std::optional<MapPoint> StaticLayer::nearest(const Eigen::Vector2d& q, double maxDist) const {
    if (!q.allFinite() || !std::isfinite(maxDist) || maxDist < 0.0 || m_grid.empty()) {
        return std::nullopt;
    }

    // cells covering the square of side 2 * maxDist around q
    const Eigen::Vector2d reach(maxDist, maxDist);
    const CellKey minCell = cellForPoint(q - reach);
    const CellKey maxCell = cellForPoint(q + reach);

    std::optional<size_t> nearestIndex = std::nullopt;
    double bestDistSquared = maxDist * maxDist;

    for (int64_t x = minCell.x; x <= maxCell.x; ++x) {
        for (int64_t y = minCell.y; y <= maxCell.y; ++y) {
            const auto it = m_grid.find({x, y});
            if (it == m_grid.end()) {
                continue;
            }
            for (const size_t index : it->second) {
                const double distSquared = (m_points[index] - q).squaredNorm();
                if (distSquared <= bestDistSquared) {
                    bestDistSquared = distSquared;
                    nearestIndex = index;
                }
            }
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
