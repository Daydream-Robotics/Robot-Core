#include "subsystems/cascade.hpp"

#include <cmath>
#include <mutex>

#include "config/constants/mechanismConstants.hpp"
#include "utils/mechanismMath.hpp"

namespace daydream {

Cascade::Cascade(
    pros::Controller& controller,
    pros::MotorGroup& motors,
    pros::controller_digital_e_t upButton,
    pros::controller_digital_e_t downButton,
    pros::controller_digital_e_t windButton)
    : m_controller(controller),
      m_motors(motors),
      m_upButtonId(upButton),
      m_downButtonId(downButton),
      m_windButtonId(windButton) {}

void Cascade::initialize() {
    // one motor per port so an unplugged one doesn't stop the others
    // each motor gets its own cartridge so its degrees and rpm are at its output
    m_motorList.clear();
    for (std::int8_t port : m_motors.get_port_all()) {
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
    m_winding = false;
    uint32_t lastLcdMs = 0;
    bool hasPrintedLcd = false;

    while (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
        const bool upHeld = m_controller.get_digital(m_upButtonId);
        const bool downHeld = m_controller.get_digital(m_downButtonId);
        const uint32_t nowMs = pros::millis();

        // a press of the wind button winds the slack in, L1 or L2 cancels it
        if (!m_winding && m_controller.get_digital_new_press(m_windButtonId)) {
            for (pros::Motor& motor : m_motorList) {
                motor.move_voltage(CASCADE_WIND_MV);
            }
            m_winding = true;
            m_windStartMs = nowMs;
            m_windCheckMs = nowMs;
            m_windLastDeg = height();
        }
        if (m_winding && (upHeld || downHeld)) {
            m_winding = false;
            stop();
        }

        if (m_winding) {
            updateWind(nowMs);
        }
        // if both are held stop
        else if (upHeld && downHeld) {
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

void Cascade::updateWind(uint32_t nowMs) {
    if (nowMs - m_windCheckMs < CASCADE_WIND_CHECK_MS) {
        return;
    }
    const double deg = height();
    const double moved = std::abs(deg - m_windLastDeg);
    m_windLastDeg = deg;
    m_windCheckMs = nowMs;
    const uint32_t ran = nowMs - m_windStartMs;
    // stopped turning: the string is taut
    if ((ran >= CASCADE_WIND_MIN_MS && moved < CASCADE_WIND_STILL_DEG) || ran >= CASCADE_WIND_TIMEOUT_MS) {
        m_winding = false;
        stop();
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
