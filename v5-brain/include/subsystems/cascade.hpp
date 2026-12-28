#pragma once

#include "subsystems/subsystem.hpp"
#include "utils/tapHoldButton.hpp"

#include <vector>

#include "api.h"

namespace daydream {

/**
 * @class Cascade
 * @brief The cascade lift. Hold a button to move it. If CASCADE_TAP_ENABLED is true a double tap goes to the top or
 * bottom.
 *
 * Heights are motor degrees from where the cascade sat at startup, so it has to start at the bottom.
 * Each motor is read and driven on its own, so the cascade keeps working with motors unplugged.
 */
class Cascade : public Subsystem {
public:
    /**
     * @param controller Driver controller, read for the up and down buttons.
     * @param motors The cascade's motors.
     * @param upButton Hold to raise. If taps are on a double tap goes to CASCADE_MAX_DEG.
     * @param downButton Hold to lower. If taps are on a double tap goes to CASCADE_MIN_DEG.
     * @param windButton Press to wind the spool's slack in at CASCADE_WIND_MV until the cascade stops turning.
     */
    Cascade(
        pros::Controller& controller,
        pros::MotorGroup& motors,
        pros::controller_digital_e_t upButton,
        pros::controller_digital_e_t downButton,
        pros::controller_digital_e_t windButton);

    /**
     * @brief Makes a motor for each port in both groups with that group's cartridge, zeroes them at the current height
     * and sets them to brake when stopped.
     */
    void initialize() override;

    /**
     * @brief Driver control loop, runs until the robot is disabled or autonomous starts.
     */
    void control() override;

    /**
     * @brief Drives every cascade motor at the same speed, stopping at CASCADE_MIN_DEG and CASCADE_MAX_DEG when
     * CASCADE_LIMITS_ENABLED is true (the max only if CASCADE_MAX_LIMIT_ENABLED is true).
     *
     * @param rpm Speed (rpm at the motor output), positive raises.
     */
    void setVelocity(int rpm);

    /**
     * @brief Moves the cascade to a height at CASCADE_RPM, or CASCADE_DOWN_SCALE of it going down, and holds it there. Each plugged in motor moves the same
     * distance from its own position.
     *
     * @param deg Height (motor deg), clamped to CASCADE_MIN_DEG and CASCADE_MAX_DEG.
     */
    void moveTo(double deg);

    /**
     * @brief Stops the cascade with the motors' brake.
     */
    void stop();

    /**
     * @brief The cascade's height from the plugged in motors. With 3 or more it averages the n-1 that agree most,
     * with 1 or 2 it averages them, with none it keeps the last height.
     *
     * @return double Motor degrees from the startup height.
     */
    double height() const;

private:
    /**
     * @brief Acts on one button's event. Held moves the cascade. If taps are on a double tap sends it to a limit,
     * otherwise letting go stops it.
     *
     * @param event What the button did this loop.
     * @param rpm Speed while held (rpm), positive raises.
     * @param limitDeg Height a double tap goes to (motor deg).
     */
    void handleButton(TapHoldButton::Event event, int rpm, double limitDeg);

    /**
     * @brief The wind-in's check, every loop while it runs: once the cascade stops turning, or it times out, brakes.
     *
     * @param nowMs Current time (ms).
     */
    void updateWind(uint32_t nowMs);

    pros::Controller& m_controller; ///< driver controller
    pros::MotorGroup& m_motors; ///< cascade motors, only read for their ports
    std::vector<pros::Motor> m_motorList; ///< one motor per port in m_motors, made in initialize()
    mutable pros::Mutex m_heightMutex; ///< guards m_lastHeightDeg across tasks
    mutable double m_lastHeightDeg = 0.0; ///< last height read, kept while no motor is plugged in (motor deg)
    pros::controller_digital_e_t m_upButtonId; ///< raise button
    pros::controller_digital_e_t m_downButtonId; ///< lower button
    TapHoldButton m_upButton; ///< tap or hold on the raise button
    TapHoldButton m_downButton; ///< tap or hold on the lower button
    pros::controller_digital_e_t m_windButtonId; ///< wind-in button
    bool m_winding = false; ///< the wind-in is running
    uint32_t m_windStartMs = 0; ///< when the wind-in started (ms)
    uint32_t m_windCheckMs = 0; ///< when the wind-in last checked (ms)
    double m_windLastDeg = 0.0; ///< height at the wind-in's last check (motor deg)
};

}
