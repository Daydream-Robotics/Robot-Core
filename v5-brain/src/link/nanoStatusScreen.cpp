#include "link/nanoStatusScreen.hpp"

#include <cstdint>

#include "config/constants/nanoConstants.hpp"
#include "pros/llemu.hpp"
#include "pros/rtos.hpp"

namespace {

/**
 * @brief Whether the last status from the Nano is recent enough to show.
 *
 * @param health What the brain has heard from the Nano.
 * @return bool true if a status came within NANO_STATUS_TIMEOUT_MS.
 */
bool statusFresh(const SerialLink::NanoHealth& health) {
    return health.haveStatus && !health.quiet && health.statusAgeMs <= static_cast<uint32_t>(NANO_STATUS_TIMEOUT_MS);
}

/**
 * @brief Prints the link state and, if a recent status came, the EKF state on NANO_STATUS_LCD_LINE.
 *
 * @param health What the brain has heard from the Nano.
 */
void showLink(const SerialLink::NanoHealth& health) {
    // if the link is quiet in driver control show driver control
    if (health.quiet) {
        pros::lcd::print(NANO_STATUS_LCD_LINE, "Nano: driver control");
        return;
    }
    // if nothing came from the Nano since the program started show waiting
    if (!health.heard) {
        pros::lcd::print(NANO_STATUS_LCD_LINE, "Nano: waiting");
        return;
    }
    // if nothing came for NANO_STATUS_TIMEOUT_MS show no link
    if (health.frameAgeMs > static_cast<uint32_t>(NANO_STATUS_TIMEOUT_MS)) {
        pros::lcd::print(NANO_STATUS_LCD_LINE, "Nano: no link");
        return;
    }
    // if the link is up but no recent status show the link only
    if (!statusFresh(health)) {
        pros::lcd::print(NANO_STATUS_LCD_LINE, "Nano: link up");
        return;
    }
    const bool ekfReady = (health.status.flags & packets::nanoStatus::EKF_READY) != 0;
    pros::lcd::print(NANO_STATUS_LCD_LINE, "Nano: link up  EKF: %s", ekfReady ? "ready" : "waiting");
}

/**
 * @brief Prints the IMU state from the last status on NANO_STATUS_IMU_LCD_LINE.
 *
 * @param health What the brain has heard from the Nano.
 */
void showImu(const SerialLink::NanoHealth& health) {
    // if no recent status show unknown
    if (!statusFresh(health)) {
        pros::lcd::print(NANO_STATUS_IMU_LCD_LINE, "IMU: unknown");
        return;
    }
    // show ready if trusted, calibrating with the accuracy if reporting, failed if the Nano gave up, otherwise starting
    const uint8_t flags = health.status.flags;
    if ((flags & packets::nanoStatus::IMU_VALID) != 0) {
        pros::lcd::print(NANO_STATUS_IMU_LCD_LINE, "IMU: ready");
    }
    else if ((flags & packets::nanoStatus::IMU_STARTED) != 0) {
        pros::lcd::print(NANO_STATUS_IMU_LCD_LINE, "IMU: calibrating (acc %u/3)",
                         static_cast<unsigned>(health.status.imuAccuracy));
    }
    else if ((flags & packets::nanoStatus::IMU_FAILED) != 0) {
        pros::lcd::print(NANO_STATUS_IMU_LCD_LINE, "IMU: failed to start");
    }
    else {
        pros::lcd::print(NANO_STATUS_IMU_LCD_LINE, "IMU: starting");
    }
}

}

namespace nanoStatusScreen {

void start(SerialLink& link) {
    // redraw both lines every NANO_STATUS_LCD_MS from what the link has heard
    pros::Task task(
        [&link] {
            while (true) {
                const SerialLink::NanoHealth health = link.nanoHealth();
                showLink(health);
                showImu(health);
                pros::delay(NANO_STATUS_LCD_MS);
            }
        },
        TASK_PRIORITY_DEFAULT - 1,
        TASK_STACK_DEPTH_DEFAULT,
        "Nano status");
}

}
