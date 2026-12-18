#pragma once

#include "protocol/serial.hpp"

/**
 * @brief Brain screen lines that show whether the Jetson Nano is up and ready.
 *
 * A task redraws NANO_STATUS_LCD_LINE (link, how far off the start pose, READY FOR AUTON or what's waiting) and
 * NANO_STATUS_IMU_LCD_LINE (IMU and the LiDAR's pose) every NANO_STATUS_LCD_MS from SerialLink::nanoHealth(), so a
 * Nano reboot, an IMU that goes invalid or a robot moved off its start shows up live.
 */
namespace nanoStatusScreen {

/**
 * @brief Starts the task that draws the status lines. Call after pros::lcd::initialize() and nanoLink.start().
 *
 * @param link Brain link the Nano's frames and status come in on. Must outlive the task.
 */
void start(SerialLink& link);

}
