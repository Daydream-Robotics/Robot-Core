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

    const std::vector<std::int32_t> overTemp = group.is_over_temp_all();
    if (motorCount == 0 || overTemp.size() != motorCount) flags |= packets::fault::MISSING;

    for (std::int32_t tempFlag : overTemp) {
        if (tempFlag == PROS_ERR) {
            flags |= packets::fault::MISSING;
        } else if (tempFlag == 1) {
            flags |= packets::fault::OVER_TEMP;
        }
    }

    const std::vector<std::int32_t> overCurrent = group.is_over_current_all();
    if (overCurrent.size() != motorCount) flags |= packets::fault::MISSING;
    for (std::int32_t currentFlag : overCurrent) {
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
    const double currentHeadingDeg = m_headingSensor.get_rotation();
    if (errno == 0 && currentHeadingDeg != PROS_ERR_F && !m_headingSensor.is_calibrating() && std::isfinite(currentHeadingDeg)) {
        if (m_hasHeadingBaseline) {
            const double deltaHeadingDeg = -(currentHeadingDeg - m_lastHeadingDeg);
            snapshot.headingDelta = toCentidegrees(deltaHeadingDeg);
            snapshot.headingDeltaValid = true;
        } else {
            snapshot.headingDelta = 0;
            m_hasHeadingBaseline = true;
        }
        m_lastHeadingDeg = currentHeadingDeg;
    } else {
        snapshot.headingDelta = 0;
        m_hasHeadingBaseline = false;
    }

    // 2. Sample configured motor groups up to protocol maximum.
    const std::size_t validMotorGroups =
        (m_motorGroups != nullptr)
            ? std::min<std::size_t>(m_motorGroupCount, packets::MAX_GROUPS)
            : 0U;
    snapshot.motorGroupCount = static_cast<std::uint8_t>(validMotorGroups);

    for (std::size_t i = 0; i < validMotorGroups; ++i) {
        pros::MotorGroup* group = m_motorGroups[i];
        MotorGroupTelemetry& telemetry = snapshot.motorGroups[i];

        if (group == nullptr) {
            telemetry.faultFlags = packets::fault::MISSING;
            m_motorPorts[i].clear();
            m_hasMotorBaseline[i].clear();
            m_lastMotorPosDeg[i].clear();
            continue;
        }

        const auto ports = group->get_port_all();
        if (ports != m_motorPorts[i]) {
            m_motorPorts[i] = ports;
            m_hasMotorBaseline[i].assign(ports.size(), false);
            m_lastMotorPosDeg[i].assign(ports.size(), 0.0);
        }
        telemetry.faultFlags = readMotorGroupFaults(*group, ports.size());
        std::vector<bool> unitsValid(ports.size(), false);
        for (std::size_t motor = 0; motor < ports.size(); ++motor) {
            unitsValid[motor] = group->set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES,
                                                         static_cast<std::uint8_t>(motor)) != PROS_ERR;
        }
        const std::vector<double> positions = group->get_position_all();
        if (positions.size() != ports.size()) telemetry.faultFlags |= packets::fault::MISSING;
        double positionDeltaDeg = 0.0;
        std::size_t deltaCount = 0;
        for (std::size_t motor = 0; motor < ports.size(); ++motor) {
            const bool valid = unitsValid[motor] && motor < positions.size() &&
                               positions[motor] != PROS_ERR_F && std::isfinite(positions[motor]);
            if (valid) {
                if (m_hasMotorBaseline[i][motor]) {
                    positionDeltaDeg += positions[motor] - m_lastMotorPosDeg[i][motor];
                    ++deltaCount;
                }
                m_lastMotorPosDeg[i][motor] = positions[motor];
            } else {
                telemetry.faultFlags |= packets::fault::MISSING;
            }
            m_hasMotorBaseline[i][motor] = valid;
        }
        if (deltaCount != 0) telemetry.positionDelta = toCentidegrees(positionDeltaDeg / deltaCount);

        // Average output-shaft velocity across motors in the group (RPM -> rad/s).
        const std::vector<double> velocities = group->get_actual_velocity_all();
        if (velocities.size() != ports.size()) telemetry.faultFlags |= packets::fault::MISSING;
        double avgRpm = 0.0;
        std::size_t velocityCount = 0;
        for (std::size_t motor = 0; motor < ports.size(); ++motor) {
            if (motor < velocities.size() && velocities[motor] != PROS_ERR_F && std::isfinite(velocities[motor])) {
                avgRpm += velocities[motor];
                ++velocityCount;
            } else {
                telemetry.faultFlags |= packets::fault::MISSING;
            }
        }
        if (velocityCount != 0) telemetry.velocity = static_cast<float>(avgRpm / velocityCount * RPM_TO_RAD_PER_SEC);
    }

    // 3. Sample configured tracking wheels up to protocol maximum.
    const std::size_t validTrackingWheels =
        (m_trackingWheels != nullptr)
            ? std::min<std::size_t>(m_trackingWheelCount, packets::MAX_ROTATIONS)
            : 0U;
    snapshot.trackingWheelCount = static_cast<std::uint8_t>(validTrackingWheels);

    for (std::size_t i = 0; i < validTrackingWheels; ++i) {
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

