#pragma once

#include "subsystems/subsystem.hpp"
#include "utils/tapHoldButton.hpp"

#include <vector>

#include "api.h"

namespace daydream {

/**
 * @class Cascade
 * @brief The cascade lift. Hold a button to move it. If CASCADE_TAP_ENABLED is true a tap goes to the top or bottom.
 *
 * Heights are motor degrees from where the cascade sat at startup, so it has to start at the bottom.
 * Each motor is read and driven on its own, so the cascade keeps working with motors unplugged.
 */
class Cascade : public Subsystem {
public:
    /**
     * @param controller Driver controller, read for the up and down buttons.
     * @param motors The cascade's motors.
     * @param upButton Hold to raise. If taps are on a tap goes to CASCADE_MAX_DEG.
     * @param downButton Hold to lower. If taps are on a tap goes to CASCADE_MIN_DEG.
     */
    Cascade(
        pros::Controller& controller,
        pros::MotorGroup& motors,
        pros::controller_digital_e_t upButton,
        pros::controller_digital_e_t downButton);

    /**
     * @brief Makes a motor for each port in the group, zeroes them at the current height and sets them to brake when
     * stopped.
     */
    void initialize() override;

    /**
     * @brief Driver control loop, runs until the robot is disabled or autonomous starts.
     */
    void control() override;

    /**
     * @brief Drives the cascade at a voltage, stopping at CASCADE_MIN_DEG and CASCADE_MAX_DEG when
     * CASCADE_LIMITS_ENABLED is true.
     *
     * @param mv Voltage (mV), positive raises.
     */
    void setVoltage(int mv);

    /**
     * @brief Moves the cascade to a height at CASCADE_AUTO_RPM and holds it there. Each plugged in motor moves the same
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
     * @brief Acts on one button's event. Held moves the cascade. If taps are on a tap sends it to a limit, otherwise
     * letting go stops it.
     *
     * @param event What the button did this loop.
     * @param mv Voltage while held (mV).
     * @param limitDeg Height a tap goes to (motor deg).
     */
    void handleButton(TapHoldButton::Event event, int mv, double limitDeg);

    pros::Controller& m_controller; ///< driver controller
    pros::MotorGroup& m_motors; ///< cascade motors, only read for their ports
    std::vector<pros::Motor> m_motorList; ///< one motor per port in m_motors, made in initialize()
    mutable pros::Mutex m_heightMutex; ///< guards m_lastHeightDeg across tasks
    mutable double m_lastHeightDeg = 0.0; ///< last height read, kept while no motor is plugged in (motor deg)
    pros::controller_digital_e_t m_upButtonId; ///< raise button
    pros::controller_digital_e_t m_downButtonId; ///< lower button
    TapHoldButton m_upButton; ///< tap or hold on the raise button
    TapHoldButton m_downButton; ///< tap or hold on the lower button
};

}
