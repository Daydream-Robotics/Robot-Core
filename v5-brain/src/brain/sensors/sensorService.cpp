/**
 * @file sensorService.cpp
 * @brief Implementation of the V5 Brain physical sensor acquisition service.
 * @details Samples the IMU, PROS motor groups, and tracking wheels on each tick,
 *          computes per-cycle deltas in protocol units (centidegrees and rad/s),
 *          and populates @ref brain::SensorSnapshot.
 */

#include "brain/sensors/sensorService.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <numbers>
#include <vector>

#include "pros/error.h"
#include "pros/rtos.hpp"

#include "brain/sensors/trackingWheel.hpp"

namespace brain {

namespace {

/// Conversion factor from revolutions per minute (RPM) to radians per second (rad/s).
constexpr double RPM_TO_RAD_PER_SEC = (2.0 * std::numbers::pi) / 60.0;

/// Conversion factor from degrees to protocol centidegrees (1 deg = 100 centidegrees).
constexpr double DEG_TO_CENTIDEGREES = 100.0;

/**
 * @brief Convert a floating-point degree value to rounded integer centidegrees.
 * @param degrees Angular value or delta in degrees.
 * @return Rounded value in centidegrees.
 */
std::int32_t toCentidegrees(double degrees) {
    return static_cast<std::int32_t>(std::llround(degrees * DEG_TO_CENTIDEGREES));
}

/**
 * @brief Inspect PROS fault flags across all motors in a motor group.
 * @param group Reference to the PROS MotorGroup to inspect.
 * @return Bitmask of @c packets::fault flags active on any motor in the group.
 * @todo Planned feature: Also map @c packets::fault::DRIVER and @c DRV_OVER_CURRENT if exposed
 *       by firmware/PROS fault bitmasks.
 */
std::uint8_t readMotorGroupFaults(pros::MotorGroup& group, std::size_t motorCount) {
    std::uint8_t flags = 0;

    const std::vector<std::int32_t> OVER_TEMP = group.is_over_temp_all();
    if (motorCount == 0 || OVER_TEMP.size() != motorCount) flags |= packets::fault::MISSING;

    for (std::int32_t tempFlag : OVER_TEMP) {
        if (tempFlag == PROS_ERR) {
            flags |= packets::fault::MISSING;
        } else if (tempFlag == 1) {
            flags |= packets::fault::OVER_TEMP;
        }
    }

    const std::vector<std::int32_t> OVER_CURRENT = group.is_over_current_all();
    if (OVER_CURRENT.size() != motorCount) flags |= packets::fault::MISSING;
    for (std::int32_t currentFlag : OVER_CURRENT) {
        if (currentFlag == PROS_ERR) {
            flags |= packets::fault::MISSING;
        } else if (currentFlag == 1) {
            flags |= packets::fault::OVER_CURRENT;
        }
    }

    return flags;
}

} // namespace

/**
 * @brief Construct a SensorService bound to existing hardware device references.
 * @param headingSensor IMU used to track heading changes.
 * @param motorGroups Non-owning array of motor-group pointers.
 * @param motorGroupCount Number of valid entries in @p motorGroups.
 * @param trackingWheels Non-owning array of tracking-wheel pointers.
 * @param trackingWheelCount Number of valid entries in @p trackingWheels.
 */
SensorService::SensorService(pros::IMU& headingSensor,
                             pros::MotorGroup* const* motorGroups,
                             std::size_t motorGroupCount,
                             TrackingWheel* const* trackingWheels,
                             std::size_t trackingWheelCount)
    : m_headingSensor(headingSensor),
      m_motorGroups(motorGroups),
      m_motorGroupCount(motorGroupCount),
      m_trackingWheels(trackingWheels),
      m_trackingWheelCount(trackingWheelCount) {}

/**
 * @brief Sample all configured sensors and return a coherent @ref SensorSnapshot.
 * @return Populated @ref SensorSnapshot for the current acquisition tick.
 */
SensorSnapshot SensorService::sample() {
    SensorSnapshot snapshot{};

    // 1. Sample IMU continuous rotation (PROS clockwise-positive -> protocol CCW-positive).
    errno = 0;
    const double CURRENT_HEADING_DEG = m_headingSensor.get_rotation();
    if (errno == 0 && CURRENT_HEADING_DEG != PROS_ERR_F && !m_headingSensor.is_calibrating() && std::isfinite(CURRENT_HEADING_DEG)) {
        if (m_hasHeadingBaseline) {
            const double DELTA_HEADING_DEG = -(CURRENT_HEADING_DEG - m_lastHeadingDeg);
            snapshot.headingDelta = toCentidegrees(DELTA_HEADING_DEG);
            snapshot.headingDeltaValid = true;
        } else {
            snapshot.headingDelta = 0;
            m_hasHeadingBaseline = true;
        }
        m_lastHeadingDeg = CURRENT_HEADING_DEG;
    } else {
        snapshot.headingDelta = 0;
        m_hasHeadingBaseline = false;
    }

    // 2. Sample configured motor groups up to protocol maximum.
    const std::size_t VALID_MOTOR_GROUPS =
        (m_motorGroups != nullptr)
            ? std::min<std::size_t>(m_motorGroupCount, packets::MAX_GROUPS)
            : 0U;
    snapshot.motorGroupCount = static_cast<std::uint8_t>(VALID_MOTOR_GROUPS);

    for (std::size_t i = 0; i < VALID_MOTOR_GROUPS; ++i) {
        pros::MotorGroup* group = m_motorGroups[i];
        MotorGroupTelemetry& telemetry = snapshot.motorGroups[i];

        if (group == nullptr) {
            telemetry.faultFlags = packets::fault::MISSING;
            m_motorPorts[i].clear();
            m_hasMotorBaseline[i].clear();
            m_lastMotorPosDeg[i].clear();
            continue;
        }

        const auto PORTS = group->get_port_all();
        if (PORTS != m_motorPorts[i]) {
            m_motorPorts[i] = PORTS;
            m_hasMotorBaseline[i].assign(PORTS.size(), false);
            m_lastMotorPosDeg[i].assign(PORTS.size(), 0.0);
        }
        telemetry.faultFlags = readMotorGroupFaults(*group, PORTS.size());
        std::vector<bool> unitsValid(PORTS.size(), false);
        for (std::size_t motor = 0; motor < PORTS.size(); ++motor) {
            unitsValid[motor] = group->set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES,
                                                         static_cast<std::uint8_t>(motor)) != PROS_ERR;
        }
        const std::vector<double> POSITIONS = group->get_position_all();
        if (POSITIONS.size() != PORTS.size()) telemetry.faultFlags |= packets::fault::MISSING;
        double positionDeltaDeg = 0.0;
        std::size_t deltaCount = 0;
        for (std::size_t motor = 0; motor < PORTS.size(); ++motor) {
            const bool valid = unitsValid[motor] && motor < POSITIONS.size() &&
                               POSITIONS[motor] != PROS_ERR_F && std::isfinite(POSITIONS[motor]);
            if (valid) {
                if (m_hasMotorBaseline[i][motor]) {
                    positionDeltaDeg += POSITIONS[motor] - m_lastMotorPosDeg[i][motor];
                    ++deltaCount;
                }
                m_lastMotorPosDeg[i][motor] = POSITIONS[motor];
            } else {
                telemetry.faultFlags |= packets::fault::MISSING;
            }
            m_hasMotorBaseline[i][motor] = valid;
        }
        if (deltaCount != 0) telemetry.positionDelta = toCentidegrees(positionDeltaDeg / deltaCount);

        // Average output-shaft velocity across motors in the group (RPM -> rad/s).
        const std::vector<double> VELOCITIES = group->get_actual_velocity_all();
        if (VELOCITIES.size() != PORTS.size()) telemetry.faultFlags |= packets::fault::MISSING;
        double avgRpm = 0.0;
        std::size_t velocityCount = 0;
        for (std::size_t motor = 0; motor < PORTS.size(); ++motor) {
            if (motor < VELOCITIES.size() && VELOCITIES[motor] != PROS_ERR_F && std::isfinite(VELOCITIES[motor])) {
                avgRpm += VELOCITIES[motor];
                ++velocityCount;
            } else {
                telemetry.faultFlags |= packets::fault::MISSING;
            }
        }
        if (velocityCount != 0) telemetry.velocity = static_cast<float>(avgRpm / velocityCount * RPM_TO_RAD_PER_SEC);
    }

    // 3. Sample configured tracking wheels up to protocol maximum.
    const std::size_t VALID_TRACKING_WHEELS =
        (m_trackingWheels != nullptr)
            ? std::min<std::size_t>(m_trackingWheelCount, packets::MAX_ROTATIONS)
            : 0U;
    snapshot.trackingWheelCount = static_cast<std::uint8_t>(VALID_TRACKING_WHEELS);

    for (std::size_t i = 0; i < VALID_TRACKING_WHEELS; ++i) {
        TrackingWheel* wheel = m_trackingWheels[i];
        TrackingWheelTelemetry& telemetry = snapshot.trackingWheels[i];

        if (wheel == nullptr) {
            telemetry.faultFlags = packets::fault::MISSING;
            telemetry.delta = 0;
            continue;
        }

        wheel->update();
        telemetry.delta = static_cast<std::int32_t>(wheel->deltaRotation());
        telemetry.distanceDelta = wheel->deltaDistance();
        telemetry.deltaValid = wheel->deltaValid();
        if (!telemetry.deltaValid) telemetry.faultFlags = packets::fault::MISSING;
    }

    // 4. Capture microsecond timestamp after all device reads complete (per StateFixed::tUs spec).
    snapshot.sampledAt = pros::micros();

    return snapshot;
}

} // namespace brain

