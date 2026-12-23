#pragma once

#include "protocol/serial.hpp"

/**
 * @brief Brain screen button that picks red or blue for the Nano's auton.
 *
 * Tapping it switches between RED and BLUE. The pick goes to the Nano in every state through
 * SerialLink::setAlliance(), red until it's tapped. hide() takes the button off the screen when the match starts.
 */
namespace allianceSelector {

/**
 * @brief Draws the button on red and sends red. Call after pros::lcd::initialize().
 *
 * @param link Brain link the pick is sent through. Must outlive the program.
 */
void initialize(SerialLink& link);

/**
 * @brief Takes the button off the screen and keeps the last pick. Called when autonomous or driver control starts.
 */
void hide();

}
