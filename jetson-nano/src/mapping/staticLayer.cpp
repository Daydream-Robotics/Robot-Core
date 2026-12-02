#include "mapping/staticLayer.hpp"

#include <stdexcept>
#include <cmath>
#include <algorithm>
#include <yaml-cpp/yaml.h>
#include <utility>

/** 
 * @brief Returns all sampled points in the 
 * static field map. 
 */
const std::vector<Point>& StaticLayer::points() const {
    return m_points; 
}

/**
 * @brief Returns the name of the field element that 
 * generated a point. 
 */
std::string_view StaticLayer::sourceName(size_t pointIndex)
const {
    if (pointIndex >= m_sourceNames.size()) {
        throw std::out_of_range("Invalid static map point index"); 
    } 
    return m_sourceNames[pointIndex]; 
}

/**
 * @brief Loads field geometry from a YAML configuration. 
 */
bool StaticLayer::load(
    const std::string& fieldFile,
    const std::string& overrideFile,
    double voxelSizeIn, 
    double spacingIn
) {
    // Check that the map configuration is valid
    if (!std::isfinite(voxelSizeIn) || voxelSizeIn <= 0.0 ||
        !std::isfinite(spacingIn) || spacingIn <= 0.0 ||
        spacingIn > voxelSizeIn / 2.0) {
            return false; 
    }



    try {
        // Open and parse the YAML configuration
        YAML::Node config = YAML::LoadFile(fieldFile); 

        // Access the list of walls
        YAML::Node walls = config["walls"]; 

        if (!walls || !walls.IsSequence()) {
            return false; 
        }

        // Store field-specific offsets by shape name. 
        std::unordered_map<std::string, Point> offsets; 

        // Only load overrides if a file was provided. 
        if (!overrideFile.empty()) {
            const YAML::Node overrideConfig = 
                YAML::LoadFile(overrideFile); 

            const YAML::Node entries = 
                overrideConfig["overrides"]; 

            if (!entries || !entries.IsSequence()) {
                return false; 
            }

            for (const auto& entry : entries) {
                const std::string name =
                    entry["name"].as<std::string>(); 

                const double dx =
                    entry["dx"].as<double>(); 

                const double dy = 
                    entry["dy"].as<double>(); 

                // Reject invalid or duplicate offsets. 
                if (name.empty() ||
                    !std::isfinite(dx) ||
                    !std::isfinite(dy) ||
                    !offsets.emplace(
                        name, Point{dx, dy}
                    ).second) {
                    return false; 
                }
            }
        }

        // Apply an offset to a coordinate if one exists. 
        auto applyOffset = [&](Point point, 
                                const std::string& name) {

            const auto it = offsets.find(name); 

            if (it != offsets.end()) {
                point.x += it->second.x; 
                point.y += it->second.y; 
            }

            if (!std::isfinite(point.x) ||
                !std::isfinite(point.y)) {
                throw std::invalid_argument(
                    "Invalid coordinate after field offset"
                ); 
            }

            return point; 
        };

        // Build the replacement map separately
        StaticLayer newMap; 
        newMap.m_voxelSizeIn = voxelSizeIn; 

        // Read every wall from the YAML file 
        for (const auto& wall : walls) {
            const std::string name =
                wall["name"].as<std::string>(); 

            const std::string type =
                wall["type"].as<std::string>(); 

            if (type != "segment") {
                return false; 
            }

            const YAML:: Node from = wall["from"];
            const YAML:: Node to = wall["to"]; 

            if (!from.IsSequence() || from.size() != 2 ||
                !to.IsSequence() || to.size() != 2) {
                return false; 
            }

            const Point start{
                from[0].as<double>(), 
                from[1].as<double>()
            }; 

            const Point end{
                to[0].as<double>(), 
                to[1].as<double>()
            }; 

            // Reject invalid coordinates
            if (!std::isfinite(start.x) ||
                !std::isfinite(start.y) ||
                !std::isfinite(end.x) ||
                !std::isfinite(end.y)) {

                return false; 
            }

            // Limit the number of generated samples
            const double length = std::hypot(
                end.x - start.x, 
                end.y - start.y
            ); 

            if (!std::isfinite(length) ||
                length / spacingIn > 100000.0) {
                return false; 
            }

            newMap.sampleSegment(
                applyOffset(start, name), 
                applyOffset(end, name), 
                spacingIn,
                name
            ); 
        }

        // Read fixed field elements, if present
        const YAML::Node elements = config["elements"]; 

        if (elements) {
            if (!elements.IsSequence()) {
                return false; 
            }

            // Convert a YAML coordinate pair into a Point
            auto readPoint = [](const YAML::Node& node) -> Point {
                if (!node || !node.IsSequence() || node.size() != 2) {
                    throw std::invalid_argument(
                        "Expected a 2D coordinate pair"
                    ); 
                }

                Point point{
                    node[0].as<double>(), 
                    node[1].as<double>()
                }; 

                if (!std::isfinite(point.x) ||
                    !std::isfinite(point.y) ||
                    std::abs(point.x) > 10000.0 ||
                    std::abs(point.y) > 10000.0) {
                        throw std::invalid_argument(
                            "Invalid field coordinate"
                    );
                }

                return point; 
            };

            // Process each fixed field element
            for (const auto& element : elements) {
                const std::string name =
                    element["name"].as<std::string>(); 

                const std::string type = 
                    element["type"].as<std::string>(); 

                if (type == "circle") {

                    const Point center =
                        readPoint(element["center"]); 

                    const double radius =
                        element["radius"].as<double>(); 

                    if (!std::isfinite(radius) ||
                        radius <= 0.0 ||
                        radius > 10000.0 ||
                        (2.0 * std::acos(-1.0) * radius)
                            / spacingIn > 100000.0) {
                        return false; 
                    }

                    newMap.sampleCircle(
                        applyOffset(center, name),
                        radius,
                        spacingIn, 
                        name
                    ); 

                } else if (type == "polygon") {

                    const YAML::Node points = 
                        element["points"]; 

                    if (!points || !points.IsSequence() ||
                        points.size() < 3 ||
                        points.size() > 10000) {
                        return false; 
                    }

                    std::vector<Point> vertices; 

                    for (const auto& coordinate : points) {
                        vertices.push_back(
                            applyOffset(readPoint(coordinate), name)
                        ); 
                    }

                    // Limit the total samples generated
                    double perimeter = 0.0; 

                    for (size_t i = 0; i < vertices.size(); ++i) {
                        const Point& a = vertices[i]; 
                        const Point& b =
                            vertices[(i+1) % vertices.size()]; 

                        perimeter += std::hypot(
                            b.x - a.x, b.y - a.y
                        ); 
                    }

                    if (!std::isfinite(perimeter) ||
                        perimeter / spacingIn +
                            2.0 * vertices.size() > 100000.0) {
                        return false; 
                    }

                    newMap.samplePolygon(
                        vertices, spacingIn, name
                    ); 

                } else {
                    // Unknown geometry type
                    return false; 
                }
            }
        }

        // Build the new grid only after sampling succeeds
        newMap.buildGrid(); 

        // Replace the old map with the completed one 
        *this = std::move(newMap); 

        return true; 
    }
    catch (const std::exception&) {
        return false; 
    }
} 

/**
 * @brief Samples evenly spaced points along a line segment. 
 */
void StaticLayer::sampleSegment(
    const Point& start, 
    const Point& end, 
    double spacing, 
    const std::string& sourceName
) {
    // Calculate the difference between the endpoints
    const double dx = end.x - start.x; 
    const double dy = end.y - start.y; 

    // Calculate the total length of the segment
    const double length = std::hypot(dx, dy);

    // Ensure spacing is valid
    if (!std::isfinite(spacing) || spacing <= 0.0) {
        throw std::invalid_argument(
            "Sampling spacing must be positive and finite"
        ); 
    }

    // Determine the number of intervals
    const size_t intervals = std::max(
        static_cast<size_t>(1), 
        static_cast<size_t>(std::ceil(length / spacing))
    ); 

    // Generate points along the segment
    for (size_t i = 0; i <= intervals; ++i) {

        // Interpolation factor between 0 and 1
        const double t =
            static_cast<double>(i) /
            static_cast<double>(intervals); 

        Point point{
            start.x + t * dx, 
            start.y + t * dy
        }; 

        // Store the point and its source
        m_points.push_back(point); 
        m_sourceNames.push_back(sourceName); 
    }
}

/** 
 * @brief Samples points along a circle's circumference. 
 */
void StaticLayer::sampleCircle(
    const Point& center, 
    double radius, 
    double spacing, 
    const std::string& sourceName
) {
    // Validate the radius and spacing
    if (!std::isfinite(radius) || radius <= 0.0 ||
        !std::isfinite(spacing) || spacing <= 0.0) {
        throw std::invalid_argument(
            "Circle radius and spacing must be positive and finite"
        ); 
    }

    if (!std::isfinite(center.x) || !std::isfinite(center.y)) {
        throw std::invalid_argument(
            "Circle center coordinates must be finite"
        ); 
    }

    // Calculate the circumference: 2 * pi *r
    const double circumference = 2.0 * std::acos(-1.0) * radius; 

    // Find the number of points needed
    const size_t count = std::max(
        static_cast<size_t>(3), 
        static_cast<size_t>(std::ceil(circumference / spacing))
    ); 

    // Generate points around the circumference
    for (size_t i = 0; i < count; ++i) {

        const double angle =
            2.0 * std::acos(-1.0) *
            static_cast<double>(i) /
            static_cast<double>(count); 

        Point point{
            center.x + radius * std::cos(angle), 
            center.y + radius * std::sin(angle)
        };

        m_points.push_back(point); 
        m_sourceNames.push_back(sourceName); 
    }
}

/**
 * @brief Samples every edge of a closed polygon
 */
void StaticLayer::samplePolygon(
    const std::vector<Point>& vertices, 
    double spacing, 
    const std::string& sourceName
) {
    // A polygon requires at least 3 vertices
    if (vertices.size() < 3) {
        throw std::invalid_argument(
            "A polygon requires at least three vertices"
        ); 
    }

    // Generate points along each polygon edge
    for (size_t i = 0; i < vertices.size(); ++i) {

        const Point& start = vertices[i]; 

        // Wrap back to the first vertex at the last edge 
        const Point& end =
            vertices[(i+1) % vertices.size()]; 

        sampleSegment(start, end, spacing, sourceName); 
    }
}

/**
 * @brief Converts a field coordinate into a grid cell. 
 */
StaticLayer::CellKey StaticLayer::cellForPoint(
    const Point& point
) const {
    return {
        static_cast<int64_t>(
            std::floor(point.x / m_voxelSizeIn)
        ), 
        static_cast<int64_t>(
            std::floor(point.y / m_voxelSizeIn)
        )
    }; 
}

/**
 * @brief Builds the spatial hash grid from sampled points. 
 */
void StaticLayer::buildGrid() {

    // Clear any previously stored grid data
    m_grid.clear(); 

    // Insert each sampled point into its corresponding cell
    for (const Point& point : m_points) {

        const CellKey cell = cellForPoint(point); 

        m_grid[cell].push_back(point); 
    }
}

/** 
 * @brief Finds the closest static map point within maxDist. 
 */
std::optional<Point> StaticLayer::nearest(
    const Point& q, 
    double maxDist
) const {

    // Validate the query and search distance 
    if (!std::isfinite(q.x) || !std::isfinite(q.y) ||
        !std::isfinite(maxDist) || maxDist < 0.0 ||
        !std::isfinite(m_voxelSizeIn) || m_voxelSizeIn <= 0.0) {
            return std::nullopt; 
    }

    // Nothing to search if the grid is empty
    if (m_grid.empty()) {
        return std::nullopt; 
    }

    // Determine the cells intersecting the search area
    const CellKey minCell = cellForPoint({
        q.x - maxDist, 
        q.y - maxDist
    }); 

    const CellKey maxCell = cellForPoint({
        q.x + maxDist, 
        q.y + maxDist
    }); 

    // Store the closest match found so far
    std::optional<Point> nearestPoint = std::nullopt; 
    double bestDistSquared = maxDist * maxDist; 

    // Search grid cells within the bounding area 
    for (int64_t x = minCell.x; x <= maxCell.x; ++x) {
        for (int64_t y = minCell.y; y <= maxCell.y; ++y) {
            
            const CellKey cell {x, y}; 

            // Skip cells that contain no points 
            auto it = m_grid.find(cell); 

            if (it == m_grid.end()) {
                continue; 
            }

            // Check every point in this cell 
            for (const Point& point : it->second) {

                const double dx = point.x - q.x; 
                const double dy = point.y - q.y; 

                const double distSquared = 
                    dx * dx + dy * dy; 

                if (distSquared <= bestDistSquared) {
                    bestDistSquared = distSquared; 
                    nearestPoint = point; 
                }
            }
        }
    }

    return nearestPoint; 
}