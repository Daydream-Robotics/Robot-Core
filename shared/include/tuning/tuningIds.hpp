#pragma once

#include <cstddef>
#include <cstdint>

/**
 * @brief Tuning routines the brain's screen can arm, sent to the Nano in StateFixed::tuningId.
 *
 * The brain shows them by name and the Nano runs the matching entry in TUNING_ROUTINES. Add new
 * routines before COUNT and add a name to TUNING_NAMES in the same place.
 */
enum class TuningId : uint8_t {
    NONE = 0, ///< nothing armed, auton runs the paths
    IMU_STILL, ///< holds still for the IMU noise and drift
    TRACKING_REPEAT, ///< straight legs for the tracking wheel noise
    SPIN, ///< in-place spins for the track width and wheel offsets
    IME_SLIP, ///< voltage steps for the IME noise
    LATENCY, ///< voltage steps timed to the first wheel movement
    FWD_REV_STOP_GO, ///< drives for the NIS consistency sweeps
    MOTOR_STEP, ///< straight voltage steps for the MPC motor model
    COUNT ///< number of ids, NONE included
};

/// @brief name of each TuningId, in TuningId order, shown on the brain and printed on the Nano
constexpr const char* TUNING_NAMES[] = {
    "none",
    "imu_still",
    "tracking_repeat",
    "spin",
    "ime_slip",
    "latency",
    "fwd_rev_stop_go",
    "motor_step",
};

static_assert(sizeof(TUNING_NAMES) / sizeof(TUNING_NAMES[0]) == static_cast<std::size_t>(TuningId::COUNT),
              "TUNING_NAMES needs one name per TuningId");

/**
 * @brief Name of a tuning id.
 *
 * @param id Id from StateFixed::tuningId.
 * @return const char* Its name, "unknown" if it's past the last id.
 */
constexpr const char* tuningName(uint8_t id) {
    return id < static_cast<uint8_t>(TuningId::COUNT) ? TUNING_NAMES[id] : "unknown";
}
