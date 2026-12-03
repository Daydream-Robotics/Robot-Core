#pragma once

#include <cstdint>
#include <optional>

/**
 * @brief Anything that can give the heading change between two times.
 *
 * BNO085 is the live one. The EKF replay tool serves logged increments through the same interface,
 * so OdomInputAdapter runs the same code on the robot and in replay.
 */
class HeadingSource {
public:
    virtual ~HeadingSource() = default;

    /**
     * @brief Heading change between two times, CW+ (compass, docs/FIELD_FRAME.md).
     *
     * @param t0Us Start time on the Nano's steady_clock (us).
     * @param t1Us End time on the Nano's steady_clock (us).
     * @return std::optional<double> Change in radians, nothing if it isn't available for that interval.
     */
    virtual std::optional<double> headingIncrement(int64_t t0Us, int64_t t1Us) const = 0;
};
