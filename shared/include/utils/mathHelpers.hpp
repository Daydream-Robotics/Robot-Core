#pragma once

// Math helpers shared by the brain and the Nano. Header-only and std only (no PROS, no Eigen).

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

// M_PI is not standard C++, fallback for compilers that don't define it
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace utils {

/**
 * @brief pi to 20th digit.
 */
constexpr double PI = 3.14159265358979323846;

/**
 * @brief Wraps an angle to (-pi, pi].
 *
 * @param a Angle in radians.
 * @return double The same angle in (-pi, pi].
 */
inline double wrapAngle(double a) {
    a = std::remainder(a, 2.0 * PI);
    return (a <= -PI) ? a + 2.0 * PI : a;
}

/**
 * @brief Finds the two neighbouring items a value falls between, by binary search.
 *
 * @tparam T Item type.
 * @tparam Key Callable that returns an item's sorted value as a double.
 * @param items Items sorted by key, low to high.
 * @param x Value to look up.
 * @param key Returns the sorted value of an item, e.g. [](const ProfilePoint& p) { return p.t; }.
 * @return std::size_t Index i where x lies between key(items[i]) and key(items[i + 1]), clamped to [0, size - 2]. 0 when there are fewer than 2 items.
 */
template<class T, class Key>
inline std::size_t findInterval(const std::vector<T>& items, double x, Key key) {
    // if there are fewer than 2 items, there is no pair to bracket, return 0
    if (items.size() < 2) {
        return 0;
    }

    // first item whose key is above x
    const auto above = std::upper_bound(items.begin(), items.end(), x, [&key](double value, const T& item) {
        return value < key(item);
    });

    // the item before it is the left side of the bracket, clamped to [0, size - 2]
    const std::size_t aboveIdx = static_cast<std::size_t>(above - items.begin());
    if (aboveIdx == 0) {
        return 0;
    }
    return std::min(aboveIdx - 1, items.size() - 2);
}

} // namespace utils
