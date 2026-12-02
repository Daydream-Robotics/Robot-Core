/** @file constants.hpp
 *  @brief V5 Brain hardware port assignments and Brain-specific constants.
 *
 *  Keep physical Brain wiring assignments here. Robot dimensions and other
 *  values used by both the Brain and Nano belong in shared configuration.
 */

#pragma once

#include "brain/types.hpp"
#include "robotConfig.hpp"
#include "config/linkConstants.hpp"

#include <array>
#include <cstdint>

namespace brain::constants {

/// Select Nano LOG packets instead of the PROS terminal.
inline constexpr bool LOG_TO_NANO = false;

/// V5 smart port connected to the heading IMU.
inline constexpr std::int8_t IMU_PORT = ::IMU_PORT;

/// V5 smart port connected to the parallel tracking-wheel rotation sensor.
inline constexpr std::int8_t PARALLEL_TRACKING_WHEEL_PORT = ::PARALLEL_TRACKING_WHEEL_PORT;

/// V5 smart port connected to the perpendicular tracking-wheel rotation sensor.
inline constexpr std::int8_t PERPENDICULAR_TRACKING_WHEEL_PORT = ::PERPENDICULAR_TRACKING_WHEEL_PORT;

/// Robot geometry used by odometry and the tracking wheels, in inches.
/// Carried over from the archived constants.h; re-measure if the robot has changed.
inline constexpr shared::RobotConfig ROBOT_CONFIG{
    .driveWheelDiameter = 3.25,
    .driveGearRatio = 450.0 / 600.0, // 450 rpm wheel / 600 rpm cartridge
    .trackWidth = 10.5,
    .parallelTrackingWheel = {.diameter = 2.03895, .offset = 0.0},      // positive offset is right of tracking center
    .perpendicularTrackingWheel = {.diameter = 2.0425, .offset = 0.0}  // positive offset is behind tracking center
};

} // namespace brain::constants
