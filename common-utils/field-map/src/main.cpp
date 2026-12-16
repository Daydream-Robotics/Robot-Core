// Offline field map tool , host only, nothing here runs on the Nano.
//
//   field_map_tool build <field_sources.yaml> -o <field_3d.yaml> [--tol in] [--max-step in] [--min-slice in] [--ray in]
//   field_map_tool slice <field_3d.yaml> -o <field.yaml> [--height in]
//   field_map_tool probe <field_sources.yaml> -o <field.yaml> --height in   (debug: also writes <field.yaml>.raw.yaml)
//
// build cuts the allowlisted meshes into height bands where the cross-section doesn't change.
// slice picks the band at the LiDAR scan height and writes it in the StaticLayer::load schema,
// so the runtime keeps loading a plain pre-sliced 2D file.

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <sstream>
#include <string>

#include "config/constants/lidarConstants.hpp"
#include "fieldMap.hpp"

namespace {

int usage() {
    std::cerr << "usage:\n"
                 "  field_map_tool build <field_sources.yaml> -o <field_3d.yaml> [--tol in] [--max-step in] [--min-slice in] [--ray in]\n"
                 "  field_map_tool slice <field_3d.yaml> -o <field.yaml> [--height in]\n"
                 "  field_map_tool probe <field_sources.yaml> -o <field.yaml> --height in\n";
    return 2;
}

const FieldBand* bandAt(const std::vector<FieldBand>& bands, double zIn) {
    for (const auto& band : bands) {
        if (band.zMinIn <= zIn && zIn < band.zMaxIn) {
            return &band;
        }
    }
    return nullptr;
}

std::string fileName(const std::string& path) {
    const size_t slash = path.find_last_of("/\\");
    return slash == std::string::npos ? path : path.substr(slash + 1);
}

SlicerOptions slicerOptions(const std::map<std::string, double>& opts) {
    SlicerOptions options;
    if (opts.count("--tol")) options.tolIn = opts.at("--tol");
    if (opts.count("--max-step")) options.maxStepIn = opts.at("--max-step");
    if (opts.count("--ray")) options.rayIn = opts.at("--ray");
    if (opts.count("--min-slice")) options.minSliceIn = opts.at("--min-slice");
    return options;
}

/// Debug: the section at one height, plus every raw loop per source before the visibility filter.
int probe(const std::string& in, const std::string& out, const std::map<std::string, double>& opts) {
    if (!opts.count("--height")) {
        return usage();
    }
    const double height = opts.at("--height");
    const SlicerOptions options = slicerOptions(opts);
    const FieldModel model = loadFieldModel(in);

    FieldSection raw;
    for (const auto& source : model.elements) {
        std::vector<std::vector<Vec2>> loops;
        size_t openChains = 0;
        for (const auto& part : source.parts) {
            const auto partLoops = sectionLoops(part, height, options, &openChains);
            loops.insert(loops.end(), partLoops.begin(), partLoops.end());
        }
        std::cout << "  " << source.name << ": " << source.parts.size() << " parts, " << loops.size()
                  << " loops, " << openChains << " open chains dropped\n";
        for (size_t i = 0; i < loops.size(); ++i) {
            FieldShape shape;
            shape.name = source.name + "_" + std::to_string(i);
            shape.points = loops[i];
            raw.elements.push_back(std::move(shape));
        }
    }
    writeField2d(raw, "probe: raw section loops at z = " + std::to_string(height) + " in", out + ".raw.yaml");

    const FieldSection section = sectionAt(model, height, options);
    writeField2d(section, "probe: section at z = " + std::to_string(height) + " in", out);
    std::cout << "wrote " << section.walls.size() << " wall segments and " << section.elements.size()
              << " elements to " << out << '\n';
    return 0;
}

int build(const std::string& in, const std::string& out, const std::map<std::string, double>& opts) {
    const SlicerOptions options = slicerOptions(opts);

    const FieldModel model = loadFieldModel(in);
    size_t triangles = 0;
    for (const auto& s : model.elements) {
        for (const auto& part : s.parts) {
            triangles += part.size();
        }
    }
    std::cout << "loaded " << model.elements.size() << " element sources, " << triangles << " triangles; walls are "
              << "lines at +-" << model.perimeter.halfWidthIn << " in up to " << model.perimeter.heightIn << " in\n";

    const std::vector<FieldBand> bands = buildBands(model, options);
    for (const auto& band : bands) {
        std::cout << "  z " << band.zMinIn << " .. " << band.zMaxIn << " in: " << band.section.walls.size()
                  << " wall segments, " << band.section.elements.size() << " elements";
        if (band.section.openChains > 0) {
            std::cout << ", " << band.section.openChains << " open chains dropped";
        }
        std::cout << '\n';
    }
    writeField3d(bands, fileName(in), out);
    std::cout << "wrote " << bands.size() << " slices to " << out << '\n';
    return 0;
}

int slice(const std::string& in, const std::string& out, const std::map<std::string, double>& opts) {
    const double height = opts.count("--height") ? opts.at("--height") : LIDAR_0_HEIGHT_IN;
    const std::vector<FieldBand> bands = readField3d(in);

    const FieldBand* band = bandAt(bands, height);
    if (!band) {
        std::cerr << "error: no slice contains z = " << height << " in";
        if (!bands.empty() && height >= bands.back().zMaxIn) {
            std::cerr << ", the map stops at the wall top (" << bands.back().zMaxIn << " in)";
        }
        std::cerr << '\n';
        return 1;
    }

    // the bottom edge only counts if there is a slice below it, under z = 0 is the floor
    const bool nearBottom = band->zMinIn > 0.0 && height - band->zMinIn < LIDAR_STATIC_EDGE_WARN_IN;
    if (nearBottom || band->zMaxIn - height < LIDAR_STATIC_EDGE_WARN_IN) {
        std::cerr << "warning: z = " << height << " in is within LIDAR_STATIC_EDGE_WARN_IN (" << LIDAR_STATIC_EDGE_WARN_IN
                  << " in) of the slice edge [" << band->zMinIn << ", " << band->zMaxIn
                  << "), mount tolerance or tilt may see the next slice\n";
    }
    if (!opts.count("--height") && bandAt(bands, LIDAR_1_HEIGHT_IN) != band) {
        std::cerr << "warning: LIDAR_1_HEIGHT_IN (" << LIDAR_1_HEIGHT_IN << " in) is in a different slice than "
                  << "LIDAR_0_HEIGHT_IN, StaticLayer holds one map so sensor 1 would match the wrong section\n";
    }
    std::ostringstream header;
    header << "GENERATED by field_map_tool slice from " << fileName(in) << ", do not edit by hand.\n"
           << "Static field map at scan height z = " << height << " in, slice [" << band->zMinIn << ", "
           << band->zMaxIn << ") in.\n"
           << "Field frame and inches (docs/FIELD_FRAME.md). Walls are the ideal inner faces (per-venue offsets go in\n"
           << "field_overrides/), goals and match loaders come from the CAD. Game pieces are never included.\n"
           << "Regenerate: field_map_tool slice " << fileName(in) << " -o " << fileName(out);
    writeField2d(band->section, header.str(), out);

    std::cout << "wrote " << band->section.walls.size() << " wall segments and " << band->section.elements.size()
              << " elements at z = " << height << " in to " << out << '\n';
    return 0;
}

} // namespace

int main(int argc, char* argv[]) {
    if (argc < 3) {
        return usage();
    }
    const std::string command = argv[1];
    const std::string in = argv[2];
    std::string out;
    std::map<std::string, double> opts;

    for (int i = 3; i < argc; ++i) {
        const std::string arg = argv[i];
        if (i + 1 >= argc) {
            return usage();
        }
        if (arg == "-o") {
            out = argv[++i];
        } else if (arg == "--tol" || arg == "--max-step" || arg == "--ray" || arg == "--min-slice" || arg == "--height") {
            char* end = nullptr;
            const double value = std::strtod(argv[++i], &end);
            if (*end != '\0' || !std::isfinite(value)) {
                return usage();
            }
            opts[arg] = value;
        } else {
            return usage();
        }
    }
    if (out.empty()) {
        return usage();
    }

    try {
        if (command == "build") {
            return build(in, out, opts);
        }
        if (command == "slice") {
            return slice(in, out, opts);
        }
        if (command == "probe") {
            return probe(in, out, opts);
        }
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << '\n';
        return 1;
    }
    return usage();
}
