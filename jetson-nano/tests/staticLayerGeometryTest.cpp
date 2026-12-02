
#include "mapping/staticLayer.hpp"

#include <cmath>
#include <iostream>

int main(int argc, char* argv[]) {

    if (argc != 2) {
        std::cerr << "Usage: static_layer_geometry_test <test.yaml>\n";
        return 1;
    }

    StaticLayer map;

    // Load test geometry
    if (!map.load(argv[1], "", 1.0, 0.5)) {
        std::cerr << "FAILED: Could not load geometry.\n";
        return 1;
    }

    // Expected points:
    // Wall: 9
    // Circle: 26
    // Rectangle: 32 (including repeated corners)
    const size_t expectedPoints = 67;

    std::cout << "Generated points: "
              << map.points().size() << '\n';

    if (map.points().size() != expectedPoints) {
        std::cerr << "FAILED: Incorrect point count.\n";
        return 1;
    }

    // Check a point on the circle's perimeter
    const auto circleMatch = map.nearest({12.0, 10.0}, 0.1);

    if (!circleMatch ||
        std::hypot(circleMatch->x - 12.0,
                   circleMatch->y - 10.0) > 0.001) {
        std::cerr << "FAILED: Circle lookup.\n";
        return 1;
    }

    std::cout << "PASSED: Circle lookup.\n";

    // Check a point on the rectangle's top edge
    const auto polygonMatch = map.nearest({22.0, 23.0}, 0.1);

    if (!polygonMatch ||
        std::hypot(polygonMatch->x - 22.0,
                   polygonMatch->y - 23.0) > 0.001) {
        std::cerr << "FAILED: Polygon lookup.\n";
        return 1;
    }

    std::cout << "PASSED: Polygon lookup.\n";
    std::cout << "All geometry tests passed!\n";

    return 0;
}
