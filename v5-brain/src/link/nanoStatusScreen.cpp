#include "link/nanoStatusScreen.hpp"

#include <cstdint>
#include <cstdio>

#include "config/constants/driveConstants.hpp"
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
 * @brief Whether a nanoStatus bit is set in the last status.
 *
 * @param health What the brain has heard from the Nano.
 * @param bit A packets::nanoStatus bit.
 * @return bool true if it's set.
 */
bool has(const SerialLink::NanoHealth& health, uint8_t bit) {
    return (health.status.flags & bit) != 0;
}

/**
 * @brief Prints the robot size, the link state and, if a recent status came, the EKF state or the ready line on
 * NANO_STATUS_LCD_LINE.
 *
 * @param health What the brain has heard from the Nano.
 */
void showLink(const SerialLink::NanoHealth& health) {
    // if the link is quiet in driver control show driver control
    if (health.quiet) {
        pros::lcd::print(NANO_STATUS_LCD_LINE, "%din  Nano: driver control", ROBOT_SIZE_IN);
        return;
    }
    // if nothing came from the Nano since the program started show waiting
    if (!health.heard) {
        pros::lcd::print(NANO_STATUS_LCD_LINE, "%din  Nano: waiting", ROBOT_SIZE_IN);
        return;
    }
    // if nothing came for NANO_STATUS_TIMEOUT_MS show no link
    if (health.frameAgeMs > static_cast<uint32_t>(NANO_STATUS_TIMEOUT_MS)) {
        pros::lcd::print(NANO_STATUS_LCD_LINE, "%din  Nano: no link", ROBOT_SIZE_IN);
        return;
    }
    // if the link is up but no recent status show the link only
    if (!statusFresh(health)) {
        pros::lcd::print(NANO_STATUS_LCD_LINE, "%din  Nano: link up", ROBOT_SIZE_IN);
        return;
    }
    // if the EKF and IMU are ready and the LiDAR is ready or off show ready for auton
    const bool lidarReady = has(health, packets::nanoStatus::LIDAR_READY);
    const bool lidarOff = has(health, packets::nanoStatus::LIDAR_OFF);
    if (has(health, packets::nanoStatus::EKF_READY) && has(health, packets::nanoStatus::IMU_VALID) &&
        (lidarReady || lidarOff)) {
        pros::lcd::print(NANO_STATUS_LCD_LINE, "%din  READY FOR AUTON%s", ROBOT_SIZE_IN, lidarOff ? " (no LiDAR)" : "");
        return;
    }
    pros::lcd::print(NANO_STATUS_LCD_LINE, "%din  Nano: link up  EKF: %s", ROBOT_SIZE_IN,
                     has(health, packets::nanoStatus::EKF_READY) ? "ready" : "waiting");
}

/**
 * @brief Prints the IMU and LiDAR states from the last status on NANO_STATUS_IMU_LCD_LINE.
 *
 * @param health What the brain has heard from the Nano.
 */
void showSensors(const SerialLink::NanoHealth& health) {
    // if no recent status show unknown
    if (!statusFresh(health)) {
        pros::lcd::print(NANO_STATUS_IMU_LCD_LINE, "IMU: unknown  LiDAR: unknown");
        return;
    }
    // ready if trusted, calibrating with the accuracy if reporting, failed if the Nano gave up, otherwise starting
    char imu[24];
    if (has(health, packets::nanoStatus::IMU_VALID)) {
        std::snprintf(imu, sizeof(imu), "ready");
    }
    else if (has(health, packets::nanoStatus::IMU_STARTED)) {
        std::snprintf(imu, sizeof(imu), "calibrating %u/3", static_cast<unsigned>(health.status.imuAccuracy));
    }
    else if (has(health, packets::nanoStatus::IMU_FAILED)) {
        std::snprintf(imu, sizeof(imu), "failed");
    }
    else {
        std::snprintf(imu, sizeof(imu), "starting");
    }
    // ready if a frame passed every gate recently, off if it didn't start, otherwise waiting
    const char* lidar = has(health, packets::nanoStatus::LIDAR_READY) ? "ready"
                        : has(health, packets::nanoStatus::LIDAR_OFF) ? "off"
                                                                       : "waiting";
    pros::lcd::print(NANO_STATUS_IMU_LCD_LINE, "IMU: %s  LiDAR: %s", imu, lidar);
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
                showSensors(health);
                pros::delay(NANO_STATUS_LCD_MS);
            }
        },
        TASK_PRIORITY_DEFAULT - 1,
        TASK_STACK_DEPTH_DEFAULT,
        "Nano status");
}

}
