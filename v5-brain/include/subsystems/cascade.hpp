#pragma once

#include "subsystems/subsystem.hpp"

#include "api.h"

namespace daydream {

/**
 * @class Cascade
 * @brief The cascade lift. Hold a button to move it, tap it to go to the top or bottom.
 *
 * Heights are motor degrees from where the cascade sat at startup, so it has to start at the bottom.
 */
class Cascade : public Subsystem {
public:
    /**
     * @param controller Driver controller, read for the up and down buttons.
     * @param motors The cascade's motors.
     * @param upButton Hold to raise, tap to go to CASCADE_MAX_DEG.
     * @param downButton Hold to lower, tap to go to CASCADE_MIN_DEG.
     */
    Cascade(
        pros::Controller& controller,
        pros::MotorGroup& motors,
        pros::controller_digital_e_t upButton,
        pros::controller_digital_e_t downButton);

    /**
     * @brief Zeroes the motors at the current height and sets them to brake when stopped.
     */
    void initialize() override;

    /**
     * @brief Driver control loop, runs until the robot is disabled or autonomous starts.
     */
    void control() override;

    /**
     * @brief Drives the cascade at a voltage, stopping at CASCADE_MIN_DEG and CASCADE_MAX_DEG.
     *
     * @param mv Voltage (mV), positive raises.
     */
    void setVoltage(int mv);

    /**
     * @brief Moves the cascade to a height at CASCADE_AUTO_RPM and holds it there.
     *
     * @param deg Height (motor deg), clamped to CASCADE_MIN_DEG and CASCADE_MAX_DEG.
     */
    void moveTo(double deg);

    /**
     * @brief Stops the cascade with the motors' brake.
     */
    void stop();

    /**
     * @brief The cascade's height.
     *
     * @return double Motor degrees from the startup height.
     */
    double height() const;

private:
    /**
     * @brief Handles one button: held moves the cascade, a tap sends it to a limit.
     *
     * @param button The button.
     * @param pressStartMs When the button was pressed (ms), 0 while it's up.
     * @param mv Voltage while held (mV).
     * @param limitDeg Height a tap goes to (motor deg).
     */
    void handleButton(pros::controller_digital_e_t button, uint32_t& pressStartMs, int mv, double limitDeg);

    pros::Controller& m_controller; ///< driver controller
    pros::MotorGroup& m_motors; ///< cascade motors
    pros::controller_digital_e_t m_upButton; ///< raise button
    pros::controller_digital_e_t m_downButton; ///< lower button
    uint32_t m_upPressMs = 0; ///< when the up button was pressed (ms), 0 while it's up
    uint32_t m_downPressMs = 0; ///< when the down button was pressed (ms), 0 while it's up
};

}
