// File input and output: STL/OBJ meshes in, field map YAML (3D bands and the 2D StaticLayer schema) out.

#include "fieldMap.hpp"
#include "config/constants/mathConstants.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace {

Vec3 applyTransform(Vec3 p, const MeshTransform& t) {
    p = {p.x * t.scaleToIn, p.y * t.scaleToIn, p.z * t.scaleToIn};

    if (t.upAxis == 'y') {
        // Y-up export: +Y becomes +Z, +Z (toward the viewer) becomes -Y
        p = {p.x, -p.z, p.y};
    }

    const double rad = t.rotateDeg * std::acos(-1.0) / 180.0;
    const double c = std::cos(rad);
    const double s = std::sin(rad);

    return {
        c * p.x - s * p.y + t.translateIn.x,
        s * p.x + c * p.y + t.translateIn.y,
        p.z + t.translateIn.z
    };
}

std::vector<Triangle> loadBinaryStl(const std::string& data, const MeshTransform& t) {
    uint32_t count = 0;
    std::memcpy(&count, data.data() + 80, sizeof(count));

    std::vector<Triangle> triangles;
    triangles.reserve(count);

    // each record: normal (12 B), 3 vertices (36 B), attribute (2 B)
    for (uint32_t i = 0; i < count; ++i) {
        const char* record = data.data() + 84 + 50 * static_cast<size_t>(i);
        float v[9];
        std::memcpy(v, record + 12, sizeof(v));

        triangles.push_back({
            applyTransform({v[0], v[1], v[2]}, t),
            applyTransform({v[3], v[4], v[5]}, t),
            applyTransform({v[6], v[7], v[8]}, t)
        });
    }
    return triangles;
}

std::vector<Triangle> loadAsciiStl(const std::string& data, const MeshTransform& t) {
    std::istringstream in(data);
    std::vector<Triangle> triangles;
    std::vector<Vec3> facet;
    std::string word;

    while (in >> word) {
        if (word == "vertex") {
            Vec3 p{};
            in >> p.x >> p.y >> p.z;
            facet.push_back(applyTransform(p, t));
        } else if (word == "endfacet") {
            if (facet.size() == 3) {
                triangles.push_back({facet[0], facet[1], facet[2]});
            }
            facet.clear();
        }
    }
    return triangles;
}

// Field CAD exports run to hundreds of MB, so OBJ is parsed with pointers instead of streams.
std::vector<MeshGroup> loadObj(const std::string& data, const MeshTransform& t) {
    std::vector<Vec3> vertices;
    std::vector<MeshGroup> groups{{"", {}}};
    std::vector<size_t> face;
    bool inObject = false;

    const char* p = data.c_str();
    const char* const end = p + data.size();
    auto skipSpaces = [&] {
        while (p < end && (*p == ' ' || *p == '\t')) {
            ++p;
        }
    };
    auto atLineEnd = [&] { return p >= end || *p == '\n' || *p == '\r'; };

    while (p < end) {
        skipSpaces();
        const char tag = *p;
        const bool tagEnds = p + 1 < end && (p[1] == ' ' || p[1] == '\t');

        if (tag == 'v' && tagEnds) {
            ++p;
            char* next = nullptr;
            Vec3 v{};
            v.x = std::strtod(p, &next);
            v.y = std::strtod(next, &next);
            v.z = std::strtod(next, &next);
            p = next;
            vertices.push_back(applyTransform(v, t));
        } else if ((tag == 'o' || tag == 'g') && tagEnds) {
            ++p;
            skipSpaces();
            const char* start = p;
            while (!atLineEnd()) {
                ++p;
            }
            std::string name(start, p);
            while (!name.empty() && name.back() == ' ') {
                name.pop_back();
            }

            // a g inside an o is a sub-group, its faces stay in the o
            if (tag == 'o' || !inObject) {
                groups.push_back({name, {}});
            }
            inObject = inObject || tag == 'o';
        } else if (tag == 'f' && tagEnds) {
            // "i", "i/t", "i//n" or "i/t/n", 1-based or negative (relative)
            ++p;
            face.clear();
            for (skipSpaces(); !atLineEnd(); skipSpaces()) {
                char* next = nullptr;
                const long index = std::strtol(p, &next, 10);
                if (next == p) {
                    throw std::runtime_error("bad OBJ face");
                }
                p = next;
                while (!atLineEnd() && *p != ' ' && *p != '\t') {
                    ++p; // skip "/t/n"
                }
                const long resolved = index < 0 ? static_cast<long>(vertices.size()) + index : index - 1;
                if (resolved < 0 || resolved >= static_cast<long>(vertices.size())) {
                    throw std::runtime_error("OBJ face index out of range");
                }
                face.push_back(static_cast<size_t>(resolved));
            }

            // fan-triangulate polygons
            for (size_t i = 1; i + 1 < face.size(); ++i) {
                groups.back().triangles.push_back({vertices[face[0]], vertices[face[i]], vertices[face[i + 1]]});
            }
        }

        // next line
        while (p < end && *p != '\n') {
            ++p;
        }
        ++p;
    }
    return groups;
}

bool endsWith(const std::string& s, const std::string& suffix) {
    if (s.size() < suffix.size()) {
        return false;
    }
    for (size_t i = 0; i < suffix.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(s[s.size() - suffix.size() + i])) != suffix[i]) {
            return false;
        }
    }
    return true;
}

} // namespace

bool globMatch(const std::string& pattern, const std::string& text) {
    size_t p = 0;
    size_t t = 0;
    size_t starP = std::string::npos;
    size_t starT = 0;

    while (t < text.size()) {
        if (p < pattern.size() && (pattern[p] == '?' || pattern[p] == text[t])) {
            ++p;
            ++t;
        } else if (p < pattern.size() && pattern[p] == '*') {
            starP = p++;
            starT = t;
        } else if (starP != std::string::npos) {
            p = starP + 1;
            t = ++starT;
        } else {
            return false;
        }
    }
    while (p < pattern.size() && pattern[p] == '*') {
        ++p;
    }
    return p == pattern.size();
}

std::vector<MeshGroup> loadMeshGroups(const std::string& path, const MeshTransform& transform) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        throw std::runtime_error("cannot open mesh: " + path);
    }

    if (!endsWith(path, ".obj") && !endsWith(path, ".stl")) {
        throw std::runtime_error("unsupported mesh type (STL or OBJ): " + path);
    }

    std::string data;
    file.seekg(0, std::ios::end);
    data.resize(static_cast<size_t>(file.tellg()));
    file.seekg(0, std::ios::beg);
    file.read(&data[0], static_cast<std::streamsize>(data.size()));

    if (endsWith(path, ".obj")) {
        return loadObj(data, transform);
    }

    // binary if the size matches the triangle count, since some binary headers also start with "solid"
    if (data.size() >= 84) {
        uint32_t count = 0;
        std::memcpy(&count, data.data() + 80, sizeof(count));
        if (data.size() == 84 + 50 * static_cast<size_t>(count)) {
            return {{"", loadBinaryStl(data, transform)}};
        }
    }
    return {{"", loadAsciiStl(data, transform)}};
}

/// True if a group name matches an include glob (or there are none) and no exclude glob.
static bool groupSelected(
    const std::string& name,
    const std::vector<std::string>& include,
    const std::vector<std::string>& exclude
) {
    auto matchesAny = [&](const std::vector<std::string>& patterns) {
        return std::any_of(patterns.begin(), patterns.end(), [&](const std::string& p) { return globMatch(p, name); });
    };
    return (include.empty() || matchesAny(include)) && !matchesAny(exclude);
}

std::vector<std::vector<Triangle>> selectParts(
    const std::vector<MeshGroup>& groups,
    const std::vector<std::string>& include,
    const std::vector<std::string>& exclude
) {
    std::vector<std::vector<Triangle>> out;
    for (const auto& group : groups) {
        if (!group.triangles.empty() && groupSelected(group.name, include, exclude)) {
            out.push_back(group.triangles);
        }
    }
    return out;
}

namespace {

// docs/FIELD_FRAME.md, the frame main_ekf_ runs in (A6, A11)
void emitFrame(YAML::Emitter& out) {
    out << YAML::Key << "frame" << YAML::Value << YAML::BeginMap
        << YAML::Key << "origin" << YAML::Value << "field_center"
        << YAML::Key << "x_toward" << YAML::Value << "away_from_red_driver_station"
        << YAML::Key << "y_toward" << YAML::Value << "left_of_x"
        << YAML::EndMap;
}

void emitPoint(YAML::Emitter& out, const Vec2& p) {
    out << YAML::Flow << YAML::BeginSeq << p.x << p.y << YAML::EndSeq;
}

void emitShape(YAML::Emitter& out, const FieldShape& s) {
    out << YAML::BeginMap << YAML::Key << "name" << YAML::Value << s.name;
    switch (s.type) {
        case FieldShape::Type::Segment:
            out << YAML::Key << "type" << YAML::Value << "segment";
            out << YAML::Key << "from" << YAML::Value;
            emitPoint(out, s.points[0]);
            out << YAML::Key << "to" << YAML::Value;
            emitPoint(out, s.points[1]);
            break;
        case FieldShape::Type::Circle:
            out << YAML::Key << "type" << YAML::Value << "circle";
            out << YAML::Key << "center" << YAML::Value;
            emitPoint(out, s.center);
            out << YAML::Key << "radius" << YAML::Value << s.radius;
            break;
        case FieldShape::Type::Polygon:
            out << YAML::Key << "type" << YAML::Value << "polygon";
            out << YAML::Key << "points" << YAML::Value << YAML::Flow << YAML::BeginSeq;
            for (const Vec2& p : s.points) {
                emitPoint(out, p);
            }
            out << YAML::EndSeq;
            break;
    }
    out << YAML::EndMap;
}

void emitShapes(YAML::Emitter& out, const char* key, const std::vector<FieldShape>& shapes) {
    out << YAML::Key << key << YAML::Value;
    if (shapes.empty()) {
        out << YAML::Flow;
    }
    out << YAML::BeginSeq;
    for (const auto& s : shapes) {
        emitShape(out, s);
    }
    out << YAML::EndSeq;
}

Vec2 readPoint(const YAML::Node& node) {
    if (!node || !node.IsSequence() || node.size() != 2) {
        throw std::runtime_error("expected an [x, y] pair");
    }
    return {node[0].as<double>(), node[1].as<double>()};
}

std::vector<FieldShape> readShapes(const YAML::Node& list) {
    std::vector<FieldShape> shapes;
    if (!list) {
        return shapes;
    }
    for (const auto& node : list) {
        FieldShape s;
        s.name = node["name"].as<std::string>();
        const std::string type = node["type"].as<std::string>();
        if (type == "segment") {
            s.type = FieldShape::Type::Segment;
            s.points = {readPoint(node["from"]), readPoint(node["to"])};
        } else if (type == "circle") {
            s.type = FieldShape::Type::Circle;
            s.center = readPoint(node["center"]);
            s.radius = node["radius"].as<double>();
        } else if (type == "polygon") {
            s.type = FieldShape::Type::Polygon;
            for (const auto& p : node["points"]) {
                s.points.push_back(readPoint(p));
            }
        } else {
            throw std::runtime_error("unknown shape type: " + type);
        }
        shapes.push_back(std::move(s));
    }
    return shapes;
}

void writeFile(const std::string& path, const std::string& header, const YAML::Emitter& out) {
    if (!out.good()) {
        throw std::runtime_error("YAML emit failed: " + out.GetLastError());
    }
    std::ofstream file(path);
    if (!file) {
        throw std::runtime_error("cannot write " + path);
    }
    std::istringstream lines(header);
    for (std::string line; std::getline(lines, line);) {
        file << (line.empty() ? "#" : "# " + line) << '\n';
    }
    file << '\n' << out.c_str() << '\n';
}

} // namespace

FieldModel loadFieldModel(const std::string& sourcesFile) {
    const YAML::Node config = YAML::LoadFile(sourcesFile);

    FieldModel model;
    const YAML::Node perimeter = config["perimeter"];
    if (!perimeter) {
        throw std::runtime_error("perimeter (half_width_in, height_in) is required");
    }
    model.perimeter.halfWidthIn = perimeter["half_width_in"].as<double>();
    model.perimeter.heightIn = perimeter["height_in"].as<double>();
    if (!(model.perimeter.halfWidthIn > 0.0) || !(model.perimeter.heightIn > 0.0)) {
        throw std::runtime_error("perimeter half_width_in and height_in must be positive");
    }

    static const std::map<std::string, double> TO_INCHES{
        {"in", 1.0}, {"mm", IN_PER_MM}, {"cm", IN_PER_CM}, {"m", IN_PER_M}};
    const auto unit = TO_INCHES.find(config["units"].as<std::string>("in"));
    if (unit == TO_INCHES.end()) {
        throw std::runtime_error("units must be in, mm, cm or m");
    }

    MeshTransform transform;
    transform.scaleToIn = unit->second;
    const YAML::Node t = config["transform"] ? config["transform"] : YAML::Node(YAML::NodeType::Map);
    const std::string up = t["up_axis"].as<std::string>("z");
    if (up != "z" && up != "y") {
        throw std::runtime_error("up_axis must be z or y");
    }
    transform.upAxis = up[0];
    transform.rotateDeg = t["rotate_deg"].as<double>(0.0);
    if (const YAML::Node v = t["translate_in"]) {
        transform.translateIn = {v[0].as<double>(), v[1].as<double>(), v[2].as<double>()};
    }

    const YAML::Node list = config["sources"];
    if (!list || !list.IsSequence() || list.size() == 0) {
        throw std::runtime_error("sources must be a non-empty list");
    }

    // optional per-part height fixes for CAD parts that are seated wrong, applied before selection
    const std::vector<std::string> none;
    const YAML::Node adjust = config["adjust"] ? config["adjust"] : YAML::Node(YAML::NodeType::Sequence);
    std::vector<size_t> adjusted(adjust.size(), 0);
    auto applyAdjust = [&](std::vector<MeshGroup>& groups) {
        for (size_t i = 0; i < adjust.size(); ++i) {
            const double dz = adjust[i]["dz_in"].as<double>();
            const auto include = adjust[i]["objects"].as<std::vector<std::string>>();
            const auto exclude = adjust[i]["exclude"].as<std::vector<std::string>>(none);
            for (auto& group : groups) {
                if (!groupSelected(group.name, include, exclude)) {
                    continue;
                }
                for (Triangle& t : group.triangles) {
                    t.a.z += dz;
                    t.b.z += dz;
                    t.c.z += dz;
                }
                ++adjusted[i];
            }
        }
    };

    // several sources usually pick groups out of one big export, so each file is parsed once
    std::map<std::string, std::vector<MeshGroup>> meshes;

    for (const auto& node : list) {
        FieldSource source;
        source.name = node["name"].as<std::string>();

        // relative mesh paths are from the sources file, absolute ones are kept
        const std::filesystem::path file = node["file"].as<std::string>();
        const std::string path =
            file.is_absolute() ? file.string() : (std::filesystem::path(sourcesFile).parent_path() / file).string();
        if (!meshes.count(path)) {
            meshes[path] = loadMeshGroups(path, transform);
            applyAdjust(meshes[path]);
        }
        source.parts = selectParts(meshes[path], node["objects"].as<std::vector<std::string>>(none),
                                   node["exclude"].as<std::vector<std::string>>(none));
        size_t triangles = 0;
        for (const auto& part : source.parts) {
            triangles += part.size();
        }
        if (triangles == 0) {
            throw std::runtime_error("no triangles matched for source: " + source.name);
        }
        model.elements.push_back(std::move(source));
    }

    for (size_t i = 0; i < adjust.size(); ++i) {
        if (adjusted[i] == 0) {
            throw std::runtime_error("adjust entry " + std::to_string(i) + " matched no parts");
        }
    }
    return model;
}

void writeField3d(const std::vector<FieldBand>& bands, const std::string& sourceRef, const std::string& outFile) {
    YAML::Emitter out;
    out.SetDoublePrecision(6);
    out << YAML::BeginMap;
    out << YAML::Key << "units" << YAML::Value << "in";
    emitFrame(out);
    out << YAML::Key << "source" << YAML::Value << sourceRef;
    out << YAML::Key << "slices" << YAML::Value << YAML::BeginSeq;
    for (const auto& band : bands) {
        out << YAML::BeginMap;
        out << YAML::Key << "z_min" << YAML::Value << band.zMinIn;
        out << YAML::Key << "z_max" << YAML::Value << band.zMaxIn;
        emitShapes(out, "walls", band.section.walls);
        emitShapes(out, "elements", band.section.elements);
        out << YAML::EndMap;
    }
    out << YAML::EndSeq << YAML::EndMap;

    writeFile(outFile,
              "GENERATED by field_map_tool build, do not edit by hand.\n"
              "3D static field map: height bands (z from the tile surface, in) where the\n"
              "field cross-section is constant. Slice it with field_map_tool slice.",
              out);
}

std::vector<FieldBand> readField3d(const std::string& file) {
    const YAML::Node config = YAML::LoadFile(file);
    const YAML::Node slices = config["slices"];
    if (!slices || !slices.IsSequence()) {
        throw std::runtime_error("slices must be a list: " + file);
    }

    std::vector<FieldBand> bands;
    for (const auto& node : slices) {
        FieldBand band;
        band.zMinIn = node["z_min"].as<double>();
        band.zMaxIn = node["z_max"].as<double>();
        band.section.walls = readShapes(node["walls"]);
        band.section.elements = readShapes(node["elements"]);
        bands.push_back(std::move(band));
    }
    return bands;
}

void writeField2d(const FieldSection& section, const std::string& headerComment, const std::string& outFile) {
    YAML::Emitter out;
    out.SetDoublePrecision(6);
    out << YAML::BeginMap;
    emitFrame(out);
    emitShapes(out, "walls", section.walls);
    emitShapes(out, "elements", section.elements);
    out << YAML::EndMap;
    writeFile(outFile, headerComment, out);
}
