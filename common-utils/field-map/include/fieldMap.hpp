#pragma once

/**
 * @file fieldMap.hpp
 * @brief Offline static field map: field CAD -> height-banded 3D map -> pre-sliced 2D YAML for StaticLayer.
 *
 * Host-only tooling, nothing here runs on the Nano. See ../README.md.
 */

#include <string>
#include <vector>

/**
 * @brief A 2D position in the field frame (in).
 */
struct Vec2 {
    double x;
    double y;
};

/**
 * @brief A 3D position in the field frame (in), z up from the tile surface.
 */
struct Vec3 {
    double x;
    double y;
    double z;
};

/**
 * @brief One mesh triangle in the field frame (in).
 */
struct Triangle {
    Vec3 a;
    Vec3 b;
    Vec3 c;
};

/**
 * @brief CAD frame to field frame (docs/FIELD_FRAME.md), applied in this order: scale, up axis, rotate, translate.
 */
struct MeshTransform {
    double scaleToIn = 1.0; ///< multiply raw coordinates by this to get inches (mm: 1/25.4)
    char upAxis = 'z'; ///< 'z' keeps axes, 'y' maps a Y-up export to Z-up
    double rotateDeg = 0.0; ///< rotation about the up axis, CCW+ seen from above (deg)
    Vec3 translateIn{0.0, 0.0, 0.0}; ///< added after the rotation (in)
};

/**
 * @brief Triangles of one OBJ `o` object, or a whole STL (empty name).
 *
 * A `g` inside an `o` is a sub-group and stays in that object. A `g` before any `o` is its own group.
 */
struct MeshGroup {
    std::string name;
    std::vector<Triangle> triangles;
};

/**
 * @brief Loads every group of an STL (ASCII or binary) or OBJ file, transformed.
 *
 * Throws std::runtime_error if the file can't be read.
 */
std::vector<MeshGroup> loadMeshGroups(const std::string& path, const MeshTransform& transform);

/**
 * @brief The non-empty groups matching an include glob (all if none) and no exclude glob, one triangle list per
 * group.
 */
std::vector<std::vector<Triangle>> selectParts(
    const std::vector<MeshGroup>& groups,
    const std::vector<std::string>& include,
    const std::vector<std::string>& exclude
);

/**
 * @brief Glob match with * (any run) and ? (any one character).
 */
bool globMatch(const std::string& pattern, const std::string& text);

/**
 * @brief The perimeter as four ideal lines: the inner wall faces, from the tile up to the wall top.
 *
 */
struct Perimeter {
    double halfWidthIn = 70.2; ///< field center to each inner wall face (game manual: 140.4 in inside)
    double heightIn = 11.54; ///< wall top above the tiles; the map stops here
};

/**
 * @brief One allowlisted fixed element (goals, match loaders): only these meshes reach the map,
 * so movable game pieces don't. The outline becomes a polygon (or circle).
 */
struct FieldSource {
    std::string name; ///< shape name prefix, e.g. "goal"
    std::vector<std::vector<Triangle>> parts; ///< field frame (in), one list per CAD part

    /// Parts are cut separately
};

/**
 * @brief Everything the slicer needs: the ideal perimeter plus the CAD elements.
 */
struct FieldModel {
    Perimeter perimeter;
    std::vector<FieldSource> elements;
};

/**
 * @brief One 2D shape in the StaticLayer YAML schema (jetson-nano/src/mapping/staticLayer.cpp).
 */
struct FieldShape {
    enum class Type {Segment, Circle, Polygon};

    std::string name;
    Type type = Type::Polygon;
    std::vector<Vec2> points; ///< segment: from, to. polygon: vertices in order
    Vec2 center{0.0, 0.0}; ///< circle only
    double radius = 0.0; ///< circle only
};

/**
 * @brief The field cross-section at one height.
 */
struct FieldSection {
    std::vector<FieldShape> walls; ///< all segments
    std::vector<FieldShape> elements; ///< circles and polygons
    size_t openChains = 0; ///< cut outlines that didn't close and were dropped (not written to YAML)
};

/**
 * @brief A height range where the cross-section doesn't change (within tolerance).
 */
struct FieldBand {
    double zMinIn = 0.0;
    double zMaxIn = 0.0;
    FieldSection section;
};

/**
 * @brief Slicer tuning, all in inches.
 */
struct SlicerOptions {
    double tolIn = 0.5; ///< neighbouring bands closer than this are merged
    double circleTolIn = 0.1; ///< an outline becomes a circle only if every vertex and edge midpoint is this close to one radius
    double simplifyIn = 0.05; ///< Douglas-Peucker tolerance on section loops
    double minBandIn = 0.1; ///< critical heights closer than this are merged
    double maxStepIn = 0.5; ///< intervals are split to at most this, so sloped faces are caught
    double minSliceIn = 0.5; ///< thinner bands join their closest neighbour, mount tolerance can't resolve them
    double minLoopAreaIn2 = 0.1; ///< smaller loops (screw shanks, slivers) are dropped
    double pieceIn = 0.125; ///< outlines are tested for visibility in pieces this long
    double rayIn = 12.0; ///< an element is kept if a ray this long from its outline stays in the field unblocked
};

/**
 * @brief Raw closed loops of a mesh cut by the plane z = zIn, simplified and with slivers dropped.
 *
 * Repeated triangles are cut once. A face shared by two touching solids is removed, so they give one loop.
 *
 * @param triangles The mesh.
 * @param zIn Cut height (in).
 * @param options Slicer tuning.
 * @param openChains If not null the number of outlines that didn't close is added to it.
 * @return The closed loops.
 */
std::vector<std::vector<Vec2>> sectionLoops(
    const std::vector<Triangle>& triangles,
    double zIn,
    const SlicerOptions& options,
    size_t* openChains = nullptr
);

/**
 * @brief Map shapes at one height: the four wall lines (below the wall top) plus element outlines a LiDAR
 * inside the field can see.
 */
FieldSection sectionAt(const FieldModel& model, double zIn, const SlicerOptions& options);

/**
 * @brief Symmetric distance between two sections (in), stops early once it exceeds cutoffIn.
 */
double sectionDistance(const FieldSection& a, const FieldSection& b, double cutoffIn);

/**
 * @brief Splits [0, wall top] into bands, starting a new band only where the section changes.
 *
 * The map stops at the wall top: above it there is no perimeter to localize against.
 */
std::vector<FieldBand> buildBands(const FieldModel& model, const SlicerOptions& options);

/**
 * @brief Loads a field sources file (field_sources_<season>.yaml): the perimeter block and the allowlisted
 * element meshes. Relative mesh paths are from the sources file, absolute ones are used as is. Throws
 * std::runtime_error on a bad file or a source that matches no triangles.
 */
FieldModel loadFieldModel(const std::string& sourcesFile);

/**
 * @brief Writes the banded 3D map (field_3d_<season>.yaml).
 */
void writeField3d(const std::vector<FieldBand>& bands, const std::string& sourceRef, const std::string& outFile);

/**
 * @brief Reads a banded 3D map written by writeField3d. Throws std::runtime_error on a bad file.
 */
std::vector<FieldBand> readField3d(const std::string& file);

/**
 * @brief Writes one section in the StaticLayer::load schema (frame, walls, elements).
 *
 * @param headerComment Lines written as YAML comments at the top.
 */
void writeField2d(const FieldSection& section, const std::string& headerComment, const std::string& outFile);
