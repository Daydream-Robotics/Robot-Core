
#include "mapping/staticLayer.hpp"

#include <cmath>
#include <iostream>
#include <string>

int main(int argc, char* argv[]) {

    // The test requires the path to the field YAML.
    if (argc != 2) {
        std::cerr << "Usage: static_layer_test <field.yaml>\n";
        return 1;
    }

    StaticLayer map;

    // Load the field with 1-inch cells and
    // a maximum sampling spacing of 0.5 inches.
    const bool loaded = map.load(
        argv[1],
        "",
        1.0,
        0.5
    );

    if (!loaded) {
        std::cerr << "FAILED: Field map could not load.\n";
        return 1;
    }

    std::cout << "Field map loaded successfully!\n";

    // Four 140.4-inch walls produce 282 points each.
    const size_t expectedPoints = 1128;

    std::cout << "Generated points: "
              << map.points().size() << '\n';

    if (map.points().size() != expectedPoints) {
        std::cerr << "FAILED: Unexpected point count.\n";
        return 1;
    }

    std::cout << "PASSED: Point generation.\n";

    // Query a location near the south wall.
    const Point query{0.0, -69.8};

    const auto result = map.nearest(query, 1.0);

    if (!result.has_value()) {
        std::cerr << "FAILED: No nearby wall point found.\n";
        return 1;
    }

    std::cout << "Nearest point: ("
              << result->x << ", "
              << result->y << ")\n";

    // The matched point should lie on the south wall.
    if (std::abs(result->y - (-70.2)) > 0.001) {
        std::cerr << "FAILED: Incorrect wall match.\n";
        return 1;
    }

    std::cout << "PASSED: Nearest-neighbor search.\n";
    std::cout << "All static map tests passed!\n";

    return 0;
}
