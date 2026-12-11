#pragma once

#include "localization/odometry.hpp"
#include "config/constants.h"

/**
 * @brief Adaptive ICP correspondence threshold.
 *
 * Tracks how far each ICP result moved from its initial guess and turns that
 * into the max match distance (tau) and robust-kernel scale (sigma) for ICP.
 *
 * sigma^2 is an exponential moving average of the squared corrections, so a
 * large correction widens tau for a few frames and then it tightens again,
 * instead of staying wide for the rest of the run. tau is kept within
 * [tauMin, tauMax] and sigma = tau / 3.
 */
class AdaptiveThreshold {
public:
    /**
     * @brief Constructs the threshold, starting at tau0.
     *
     * @param tau0In Starting max match distance before any data (in).
     * @param decayIn Weight of each new correction in the moving average, in (0, 1].
     * @param tauMinIn Floor on tau (in).
     * @param tauMaxIn Ceiling on tau (in).
     * @param rMaxIn Max range, used to turn a heading error into a distance (in).
     */
    explicit AdaptiveThreshold(double tau0In = LIDAR_TAU_0, double decayIn = LIDAR_THRESHOLD_DECAY,
                               double tauMinIn = LIDAR_TAU_MIN, double tauMaxIn = LIDAR_TAU_MAX,
                               double rMaxIn = LIDAR_R_MAX);

    /**
     * @brief Records how far ICP moved from its initial guess. Call after each successful ICP.
     *
     * @param tInit ICP initial guess (field frame).
     * @param tResult ICP result (field frame).
     */
    void update(const Pose& tInit, const Pose& tResult);

    /**
     * @brief Moves the average toward the tau ceiling. Call after a rejection that means the guess is off, so tau can
     * open up past a guess error larger than the current tau instead of staying narrow and missing every match.
     *
     * @param rate How far toward the ceiling, in (0, 1].
     */
    void widen(double rate = LIDAR_THRESHOLD_WIDEN);

    /**
     * @brief Typical guess error. ICP's Geman–McClure scale is sigma() / 3.
     *
     * @return double sigma_t (in), tau() / 3.
     */
    double sigma() const;
    /**
     * @brief Max distance for a scan point and map point to count as a match.
     *
     * @return double tau_t (in), 3 * the moving RMS correction, within [tauMin, tauMax].
     */
    double tau() const;

    /**
     * @brief Starts the moving average again from tau0 (call on pose reset, A10).
     */
    void reset();

private:
    double m_tau0{0.0};
    double m_decay{0.0};
    double m_tauMin{0.0};
    double m_tauMax{0.0};
    double m_rMax{0.0};

    double m_meanSq{0.0};  // exponential moving average of δ², seeded with (tau0 / 3)²
};