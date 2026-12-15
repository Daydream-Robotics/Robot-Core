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

    /**
     * @brief One caller's last answer, so its chain of increments (each t0 the previous t1) adds up exactly.
     *
     * A source that extrapolates t1 can give a different heading at that time once newer data arrives. Reusing the
     * heading it answered with as the next t0 keeps those differences from adding up. Each caller keeps its own, so
     * callers asking for the same times don't overwrite each other's.
     */
    struct Chain {
        bool valid = false; ///< tUs and theta hold an earlier answer
        int64_t tUs = 0; ///< t1Us of the last answer
        double theta = 0.0; ///< heading the source used at tUs, in its own frame
        uint64_t generation = 0; ///< source's history generation theta came from, a reset makes it stale
    };

    /**
     * @brief Heading change between two times, reusing the caller's last answer if t0Us is its t1Us.
     *
     * The default ignores chain, for sources whose answers don't change (logged increments in replay).
     *
     * @param t0Us Start time on the Nano's steady_clock (us).
     * @param t1Us End time on the Nano's steady_clock (us).
     * @param chain This caller's last answer, updated with this one.
     * @return std::optional<double> Change in radians, nothing if it isn't available for that interval.
     */
    virtual std::optional<double> headingIncrement(int64_t t0Us, int64_t t1Us, Chain& chain) const {
        (void)chain;
        return headingIncrement(t0Us, t1Us);
    }
};
