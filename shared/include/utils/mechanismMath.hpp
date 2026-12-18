#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "config/constants/mechanismConstants.hpp"

// Mechanism math used by both the brain and the Nano, so either one moves the mechanisms the same way.
namespace mechanisms {

/**
 * @brief Averages encoder readings, dropping the one farthest from the rest when there are 3 or more.
 *
 * @param values Readings (motor deg), not empty.
 * @return double The average of the n-1 readings that agree most, or of all of them if there are fewer than 3.
 */
inline double agreeingAverage(std::vector<double> values) {
    if (values.empty()) {
        return 0.0;
    }

    std::sort(values.begin(), values.end());

    // if there are 3 or more drop the lowest or highest, whichever leaves the smaller spread
    if (values.size() >= 3) {
        const double spreadWithoutLowest = values.back() - values[1];
        const double spreadWithoutHighest = values[values.size() - 2] - values.front();
        if (spreadWithoutLowest < spreadWithoutHighest) {
            values.erase(values.begin());
        }
        else {
            values.pop_back();
        }
    }

    double sum = 0.0;
    for (double value : values) {
        sum += value;
    }
    return sum / static_cast<double>(values.size());
}

/**
 * @brief Clamps a cascade height to CASCADE_MIN_DEG and CASCADE_MAX_DEG.
 *
 * @param deg Height (motor deg).
 * @return double The clamped height (motor deg).
 */
inline double clampCascadeDeg(double deg) {
    return std::clamp(deg, CASCADE_MIN_DEG, CASCADE_MAX_DEG);
}

/**
 * @brief The cascade's speed for a move, CASCADE_DOWN_SCALE of CASCADE_RPM if it goes down.
 *
 * @param distanceDeg Signed distance to move (motor deg), positive raises.
 * @return int Speed (rpm).
 */
inline int cascadeMoveRpm(double distanceDeg) {
    return distanceDeg < 0.0 ? static_cast<int>(std::lround(CASCADE_RPM * CASCADE_DOWN_SCALE)) : CASCADE_RPM;
}

/**
 * @brief Whether the cascade is at a limit and the command would drive it further past it.
 *
 * @param heightDeg Current height (motor deg).
 * @param command Speed or voltage, positive raises.
 * @return bool true if CASCADE_LIMITS_ENABLED is true and the cascade should stop instead. The max only counts if
 * CASCADE_MAX_LIMIT_ENABLED is true.
 */
inline bool cascadeAtLimit(double heightDeg, int command) {
    return CASCADE_LIMITS_ENABLED &&
           ((CASCADE_MAX_LIMIT_ENABLED && command > 0 && heightDeg >= CASCADE_MAX_DEG) ||
            (command < 0 && heightDeg <= CASCADE_MIN_DEG));
}

/**
 * @brief Finds the next toggle end angle (TOGGLE_START_DEG or TOGGLE_END_DEG plus any number of turns) one way from a
 * mech angle. An end angle within TOGGLE_STOP_TOLERANCE_DEG counts as where the mech already is, so it's skipped.
 *
 * @param mechDeg Mech angle to start from (deg, not wrapped).
 * @param forward true to look forward, false to look backward.
 * @return double The next end angle (mech deg, not wrapped).
 */
inline double toggleNextEndDeg(double mechDeg, bool forward) {
    double best = forward ? std::numeric_limits<double>::infinity() : -std::numeric_limits<double>::infinity();
    for (double endDeg : {TOGGLE_START_DEG, TOGGLE_END_DEG}) {
        // if forward take the first copy of this angle ahead, otherwise the first one behind
        if (forward) {
            const double turns = std::floor((mechDeg + TOGGLE_STOP_TOLERANCE_DEG - endDeg) / 360.0) + 1.0;
            best = std::min(best, endDeg + turns * 360.0);
        }
        else {
            const double turns = std::ceil((mechDeg - TOGGLE_STOP_TOLERANCE_DEG - endDeg) / 360.0) - 1.0;
            best = std::max(best, endDeg + turns * 360.0);
        }
    }
    return best;
}

}
