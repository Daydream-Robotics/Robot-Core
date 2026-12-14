#include "subsystems/cascade.hpp"

#include <cmath>
#include <mutex>

#include "config/constants.h"
#include "utils/mechanismMath.hpp"

namespace daydream {

Cascade::Cascade(
    pros::Controller& controller,
    pros::MotorGroup& redMotors,
    pros::MotorGroup& greenMotors,
    pros::controller_digital_e_t upButton,
    pros::controller_digital_e_t downButton)
    : m_controller(controller),
      m_redMotors(redMotors),
      m_greenMotors(greenMotors),
      m_upButtonId(upButton),
      m_downButtonId(downButton) {}

void Cascade::initialize() {
    // one motor per port so an unplugged one doesn't stop the others
    // each motor gets its own cartridge so its degrees and rpm are at its output
    m_motorList.clear();
    // the red group is green if CASCADE_MIXED_CARTRIDGES is false
    for (std::int8_t port : m_redMotors.get_port_all()) {
        m_motorList.emplace_back(port, CASCADE_MIXED_CARTRIDGES ? pros::MotorGears::red : pros::MotorGears::green);
    }
    for (std::int8_t port : m_greenMotors.get_port_all()) {
        m_motorList.emplace_back(port, pros::MotorGears::green);
    }

    // heights count from wherever the cascade sits now, in motor degrees
    for (pros::Motor& motor : m_motorList) {
        motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
        motor.tare_position();
        motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    }
    {
        std::lock_guard<pros::Mutex> lock(m_heightMutex);
        m_lastHeightDeg = 0.0;
    }
}

void Cascade::control() {
    m_upButton.reset();
    m_downButton.reset();
    uint32_t lastLcdMs = 0;
    bool hasPrintedLcd = false;

    while (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
        const bool upHeld = m_controller.get_digital(m_upButtonId);
        const bool downHeld = m_controller.get_digital(m_downButtonId);
        const uint32_t nowMs = pros::millis();

        // if both are held stop
        if (upHeld && downHeld) {
            m_upButton.reset();
            m_downButton.reset();
            stop();
        }
        else {
            handleButton(m_upButton.update(upHeld, nowMs, CASCADE_TAP_MS, CASCADE_DOUBLE_TAP_MS),
                         CASCADE_RPM, CASCADE_MAX_DEG);
            handleButton(m_downButton.update(downHeld, nowMs, CASCADE_TAP_MS, CASCADE_DOUBLE_TAP_MS),
                         -static_cast<int>(std::lround(CASCADE_RPM * CASCADE_DOWN_SCALE)), CASCADE_MIN_DEG);
        }

        if (!hasPrintedLcd || nowMs - lastLcdMs >= CASCADE_LCD_MS) {
            pros::lcd::print(CASCADE_LCD_LINE, "Cascade: %.0f deg", height());
            lastLcdMs = nowMs;
            hasPrintedLcd = true;
        }
        pros::delay(CASCADE_LOOP_MS);
    }

    stop();
}

void Cascade::handleButton(TapHoldButton::Event event, int rpm, double limitDeg) {
    switch (event) {
        case TapHoldButton::Event::Held:
            setVelocity(rpm);
            break;
        case TapHoldButton::Event::DoubleTapped:
            // if taps are on go to the limit, otherwise stop where it is
            if (CASCADE_TAP_ENABLED) {
                moveTo(limitDeg);
            }
            else {
                stop();
            }
            break;
        case TapHoldButton::Event::Tapped:
        case TapHoldButton::Event::Released:
            stop();
            break;
        case TapHoldButton::Event::Up:
            break;
    }
}

void Cascade::setVelocity(int rpm) {
    if (mechanisms::cascadeAtLimit(height(), rpm)) {
        stop();
        return;
    }
    for (pros::Motor& motor : m_motorList) {
        motor.move_velocity(rpm);
    }
}

void Cascade::moveTo(double deg) {
    const double distanceDeg = mechanisms::clampCascadeDeg(deg) - height();
    const int rpm = mechanisms::cascadeMoveRpm(distanceDeg);
    // move each plugged in motor the same distance from where it is
    for (pros::Motor& motor : m_motorList) {
        const double positionDeg = motor.get_position();
        if (std::isfinite(positionDeg)) {
            motor.move_absolute(positionDeg + distanceDeg, rpm);
        }
    }
}

void Cascade::stop() {
    for (pros::Motor& motor : m_motorList) {
        motor.brake();
    }
}

double Cascade::height() const {
    // read every plugged in motor
    std::vector<double> positions;
    for (const pros::Motor& motor : m_motorList) {
        const double positionDeg = motor.get_position();
        if (std::isfinite(positionDeg)) {
            positions.push_back(positionDeg);
        }
    }

    // if none are plugged in keep the last height
    std::lock_guard<pros::Mutex> lock(m_heightMutex);
    if (!positions.empty()) {
        m_lastHeightDeg = mechanisms::agreeingAverage(positions);
    }
    return m_lastHeightDeg;
}

}
