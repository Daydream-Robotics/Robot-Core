
#include "mapping/staticLayer.hpp"

#include <cmath>
#include <iostream>
#include <string>

int main(int argc, char* argv[]) {

    if (argc != 3) {
        std::cerr
            << "Usage: static_layer_override_test "
            << "<field.yaml> <override.yaml>\n";
        return 1;
    }

    StaticLayer originalMap;
    StaticLayer adjustedMap;

    // Load the original field without adjustments
    if (!originalMap.load(argv[1], "", 1.0, 0.5)) {
        std::cerr << "FAILED: Original map loading.\n";
        return 1;
    }

    // Load the same field with overrides
    if (!adjustedMap.load(argv[1], argv[2], 1.0, 0.5)) {
        std::cerr << "FAILED: Override map loading.\n";
        return 1;
    }

    std::cout << "PASSED: Both maps loaded.\n";

    // A translation should not change the number of points
    if (originalMap.points().size() !=
        adjustedMap.points().size()) {
        std::cerr << "FAILED: Point counts differ.\n";
        return 1;
    }

    const double tolerance = 0.000001;
    size_t shiftedPoints = 0;

    // Check every point against the original map
    for (size_t i = 0; i < originalMap.points().size(); ++i) {

        const Point& original = originalMap.points()[i];
        const Point& adjusted = adjustedMap.points()[i];

        const std::string_view name =
            originalMap.sourceName(i);

        if (adjustedMap.sourceName(i) != name) {
            std::cerr << "FAILED: Shape names differ.\n";
            return 1;
        }

        const double dx = adjusted.x - original.x;
        const double dy = adjusted.y - original.y;

        if (name == "south_wall") {
            // South wall must move +0.1 inches along Y
            if (std::abs(dx) > tolerance ||
                std::abs(dy - 0.1) > tolerance) {
                std::cerr << "FAILED: Incorrect south wall offset.\n";
                return 1;
            }

            ++shiftedPoints;
        } else {
            // All other walls must remain unchanged
            if (std::abs(dx) > tolerance ||
                std::abs(dy) > tolerance) {
                std::cerr << "FAILED: Unintended wall movement.\n";
                return 1;
            }
        }
    }

    if (shiftedPoints == 0) {
        std::cerr << "FAILED: No south wall points found.\n";
        return 1;
    }

    std::cout << "PASSED: South wall shifted by 0.1 inches.\n";
    std::cout << "PASSED: Other walls unchanged.\n";
    std::cout << "Adjusted points: " << shiftedPoints << '\n';

    // Check that a translated wall point is searchable
    const Point adjustedPoint = adjustedMap.points().front();

    const auto result = adjustedMap.nearest(adjustedPoint, 0.01);

    if (!result.has_value()) {
        std::cerr << "FAILED: Adjusted point not searchable.\n";
        return 1;
    }

    std::cout << "PASSED: Adjusted map lookup.\n";
    std::cout << "All override tests passed!\n";

    return 0;
}
