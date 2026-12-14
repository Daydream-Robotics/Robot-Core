#pragma once

#include "protocol/serial.hpp"

/**
 * @brief Brain screen menu that arms a tuning routine for the Nano to run in the next auton.
 *
 * The left and right screen buttons step through TUNING_NAMES, the center one arms the shown routine
 * or disarms it. The armed id goes to the Nano in every state through SerialLink::setTuningId().
 */
namespace tuningMenu {

/**
 * @brief Registers the screen buttons and shows the menu. Call after pros::lcd::initialize().
 *
 * @param link Brain link the armed id is sent through.
 */
void initialize(SerialLink& link);

/**
 * @brief Clears the armed routine so the next auton runs the paths. Called when an auton ends.
 */
void disarm();

}
