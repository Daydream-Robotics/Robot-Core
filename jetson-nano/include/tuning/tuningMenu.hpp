#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>

#include "localization/ekf/ekfLoop.hpp"
#include "protocol/serial.hpp"
#include "tuning/tuningRoutines.hpp"

/**
 * @class TuningMenu
 * @brief Picks a routine from TUNING_ROUTINES with the controller while disabled and runs it in the next auton.
 *
 * Hold L1 and press right or left to step through the routines, A to arm the shown one, B to disarm.
 * Each press rumbles the controller and prints the routine on the Nano. An armed routine runs once in
 * place of the paths, then the menu disarms so the next auton runs the paths again.
 */
class TuningMenu {
public:
    /**
     * @param link Brain link, read for the buttons and used for the drive and rumble.
     * @param ekf Both EKFs, handed to the routines.
     */
    TuningMenu(SerialLink& link, EkfLoop& ekf);

    /**
     * @brief Reads the newest sample's buttons and moves or arms the selection. Called every tick while waiting for auton.
     */
    void poll();

    /**
     * @brief Whether a routine is armed for the next auton.
     *
     * @return bool true if runArmed() will run a routine.
     */
    bool armed() const;

    /**
     * @brief Runs the armed routine, stops the drive and disarms.
     *
     * @param over Returns true once the autonomous period is over or shutdown was requested.
     * @return bool false if nothing was armed or the routine stopped early.
     */
    bool runArmed(std::function<bool()> over);

private:
    /**
     * @brief Rumbles the controller and prints the shown routine and whether it's armed.
     *
     * @param pattern Index into the brain's rumble table.
     */
    void announce(uint8_t pattern);

    SerialLink& m_link; ///< buttons, drive and rumble
    EkfLoop& m_ekf; ///< handed to the routines
    std::size_t m_shown = 0; ///< index in TUNING_ROUTINES the menu is on
    std::optional<std::size_t> m_armed; ///< routine that runs in the next auton, if any
    uint16_t m_prevButtons = 0; ///< buttons in the last poll, for press edges
};
