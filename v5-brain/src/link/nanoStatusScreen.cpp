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
 * @brief A NanoStatus tenths field as a double.
 *
 * @param tenths The field, in 0.1 in or 0.1 deg.
 * @return double In in or deg.
 */
double fromTenths(int16_t tenths) {
    return tenths / 10.0;
}

/**
 * @brief Prints the robot size, the link state and, if a recent status came, how far the robot is off its start
 * pose, the ready line or what's still waiting on NANO_STATUS_LCD_LINE.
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
    // if the LiDAR sees the robot off its start pose show how far to move and turn it (field frame)
    const packets::NanoStatus& status = health.status;
    const bool onStart = has(health, packets::nanoStatus::ON_START);
    if (has(health, packets::nanoStatus::LIDAR_ACTIVE) && !onStart) {
        pros::lcd::print(NANO_STATUS_LCD_LINE, "%din  TO START x%+.1f y%+.1f h%+.1f", ROBOT_SIZE_IN,
                         fromTenths(status.toStartX), fromTenths(status.toStartY), fromTenths(status.toStartTheta));
        return;
    }
    // the IMU is done once it's trusted or the Nano gave up on it, the Nano runs on the wheels alone without it.
    // the LiDAR is done once it puts the robot on the start pose or it's off, then main_ekf_ trusts the start pose
    const bool ekfReady = has(health, packets::nanoStatus::EKF_READY);
    const bool imuFailed = !has(health, packets::nanoStatus::IMU_VALID) && has(health, packets::nanoStatus::IMU_FAILED);
    const bool imuDone = has(health, packets::nanoStatus::IMU_VALID) || imuFailed;
    const bool lidarOff = has(health, packets::nanoStatus::LIDAR_OFF);
    const bool lidarDone = onStart || lidarOff;
    // if everything is done show ready for auton, warning loudly about what it runs without
    if (ekfReady && imuDone && lidarDone) {
        if (!imuFailed && !lidarOff) {
            pros::lcd::print(NANO_STATUS_LCD_LINE, "%din  READY FOR AUTON", ROBOT_SIZE_IN);
        }
        else {
            pros::lcd::print(NANO_STATUS_LCD_LINE, "%din  READY,%s%s", ROBOT_SIZE_IN, imuFailed ? " NO IMU!" : "",
                             lidarOff ? " NO LIDAR!" : "");
        }
        return;
    }
    // otherwise show what's still waiting
    pros::lcd::print(NANO_STATUS_LCD_LINE, "%din  waiting:%s%s%s", ROBOT_SIZE_IN, ekfReady ? "" : " EKF",
                     imuDone ? "" : " IMU", lidarDone ? "" : " LiDAR");
}

/**
 * @brief Prints the IMU state and the LiDAR's state or pose from the last status on NANO_STATUS_IMU_LCD_LINE.
 *
 * @param health What the brain has heard from the Nano.
 */
void showSensors(const SerialLink::NanoHealth& health) {
    // if no recent status show unknown
    if (!statusFresh(health)) {
        pros::lcd::print(NANO_STATUS_IMU_LCD_LINE, "IMU: unknown  LiDAR: unknown");
        return;
    }
    // ready if trusted, calibrating with the accuracy if reporting, FAILED if the Nano gave up, otherwise starting
    char imu[16];
    if (has(health, packets::nanoStatus::IMU_VALID)) {
        std::snprintf(imu, sizeof(imu), "ready");
    }
    else if (has(health, packets::nanoStatus::IMU_STARTED)) {
        std::snprintf(imu, sizeof(imu), "cal %u/3", static_cast<unsigned>(health.status.imuAccuracy));
    }
    else if (has(health, packets::nanoStatus::IMU_FAILED)) {
        std::snprintf(imu, sizeof(imu), "FAILED");
    }
    else {
        std::snprintf(imu, sizeof(imu), "starting");
    }
    // the field pose of the last frame that passed every gate if active, OFF if it didn't start, otherwise waiting
    const packets::NanoStatus& status = health.status;
    if (has(health, packets::nanoStatus::LIDAR_ACTIVE)) {
        pros::lcd::print(NANO_STATUS_IMU_LCD_LINE, "IMU: %s  LiDAR: %.1f,%.1f %.1f", imu, fromTenths(status.lidarX),
                         fromTenths(status.lidarY), fromTenths(status.lidarTheta));
        return;
    }
    pros::lcd::print(NANO_STATUS_IMU_LCD_LINE, "IMU: %s  LiDAR: %s", imu,
                     has(health, packets::nanoStatus::LIDAR_OFF) ? "OFF" : "waiting");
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
