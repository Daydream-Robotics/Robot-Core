#pragma once

#include <algorithm>
#include <cmath>

/**
 * @class TurnProfile
 * @brief Trapezoidal angle profile for a turn in place: speeds up at a fixed accel, cruises, then slows down at the
 * same rate. A turn too short to reach the top rate is a triangle instead.
 */
class TurnProfile {
public:
    TurnProfile() = default;

    /**
     * @param angle Signed angle to turn (rad), positive is clockwise like Pose::theta.
     * @param omegaMax Top turn rate (rad/s), above 0.
     * @param alphaMax Turn accel and decel (rad/s^2), above 0.
     */
    TurnProfile(double angle, double omegaMax, double alphaMax)
        : m_sign(angle < 0.0 ? -1.0 : 1.0), m_total(std::abs(angle)), m_alpha(alphaMax) {
        // if the turn is long enough to reach omegaMax cruise in the middle, otherwise peak at a lower rate
        const double accelAngle = omegaMax * omegaMax / (2.0 * alphaMax);
        if (2.0 * accelAngle <= m_total) {
            m_peak = omegaMax;
            m_tAccel = omegaMax / alphaMax;
            m_tCruise = (m_total - 2.0 * accelAngle) / omegaMax;
        }
        else {
            m_peak = std::sqrt(m_total * alphaMax);
            m_tAccel = m_peak / alphaMax;
            m_tCruise = 0.0;
        }
    }

    /**
     * @brief How long the profile takes.
     *
     * @return double Duration (s).
     */
    double duration() const {
        return 2.0 * m_tAccel + m_tCruise;
    }

    /**
     * @brief How far the profile has turned at a time.
     *
     * @param t Time since the turn started (s), clamped to 0 and duration().
     * @return double Signed angle turned so far (rad).
     */
    double angleAt(double t) const {
        const double end = duration();
        t = std::clamp(t, 0.0, end);
        double turned = 0.0;
        if (t < m_tAccel) {
            turned = 0.5 * m_alpha * t * t;
        }
        else if (t < m_tAccel + m_tCruise) {
            turned = 0.5 * m_alpha * m_tAccel * m_tAccel + m_peak * (t - m_tAccel);
        }
        else {
            const double left = end - t;
            turned = m_total - 0.5 * m_alpha * left * left;
        }
        return m_sign * turned;
    }

private:
    double m_sign = 1.0; ///< direction of the turn, 1 or -1
    double m_total = 0.0; ///< size of the turn (rad)
    double m_alpha = 1.0; ///< accel and decel (rad/s^2)
    double m_peak = 0.0; ///< highest turn rate the profile reaches (rad/s)
    double m_tAccel = 0.0; ///< time spent speeding up, and again slowing down (s)
    double m_tCruise = 0.0; ///< time spent at m_peak (s)
};
