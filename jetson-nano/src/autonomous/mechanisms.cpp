#include "autonomous/mechanisms.hpp"

#include <cmath>

#include "config/constants.h"
#include "utils/mechanismMath.hpp"

Mechanisms::Mechanisms(SerialLink& link) : m_link(link) {}

std::optional<double> Mechanisms::positionDeg(uint8_t slot) const {
    const std::optional<SerialLink::Sample> sample = m_link.latestSample();
    // on the motors' own zero, the frame POSITION commands use. NaN when no motor in the group read
    if (!sample || slot >= sample->positionDeg.size() || !std::isfinite(sample->positionDeg[slot])) {
        return std::nullopt;
    }
    return sample->positionDeg[slot];
}

void Mechanisms::cascadeTo(double deg) {
    m_cascadeTargetDeg = mechanisms::clampCascadeDeg(deg);
    // if the height isn't known yet go at the up speed
    const std::optional<double> height = cascadeHeightDeg();
    const int rpm = height ? mechanisms::cascadeMoveRpm(m_cascadeTargetDeg - *height) : CASCADE_RPM;
    for (uint8_t slot : {packets::CASCADE_RED_SLOT, packets::CASCADE_GREEN_SLOT}) {
        m_link.setGroup(slot, packets::GroupMode::POSITION, static_cast<float>(m_cascadeTargetDeg),
                        static_cast<int16_t>(rpm));
    }
}

std::optional<double> Mechanisms::cascadeHeightDeg() const {
    const std::optional<double> red = positionDeg(packets::CASCADE_RED_SLOT);
    const std::optional<double> green = positionDeg(packets::CASCADE_GREEN_SLOT);
    // if both groups have state average them, otherwise use the one that does
    if (red && green) {
        return (*red + *green) / 2.0;
    }
    return red ? red : green;
}

bool Mechanisms::cascadeThere() const {
    const std::optional<double> height = cascadeHeightDeg();
    return height && std::abs(*height - m_cascadeTargetDeg) <= AUTON_CASCADE_TOLERANCE_DEG;
}

bool Mechanisms::toggleTurn(bool forward) {
    const std::optional<double> motorDeg = positionDeg(packets::TOGGLE_SLOT);
    if (!motorDeg) {
        return false;
    }
    // the motor turns TOGGLE_GEAR_RATIO times per mech turn
    m_toggleTargetDeg = mechanisms::toggleNextEndDeg(*motorDeg / TOGGLE_GEAR_RATIO, forward) * TOGGLE_GEAR_RATIO;
    m_link.setGroup(packets::TOGGLE_SLOT, packets::GroupMode::POSITION, static_cast<float>(m_toggleTargetDeg),
                    static_cast<int16_t>(TOGGLE_TAP_RPM));
    return true;
}

bool Mechanisms::toggleThere() const {
    const std::optional<double> motorDeg = positionDeg(packets::TOGGLE_SLOT);
    return motorDeg && std::abs(*motorDeg - m_toggleTargetDeg) <= TOGGLE_STOP_TOLERANCE_DEG * TOGGLE_GEAR_RATIO;
}

void Mechanisms::toggleSpin(bool forward) {
    m_link.setGroup(packets::TOGGLE_SLOT, packets::GroupMode::VOLTAGE, static_cast<float>(forward ? TOGGLE_MV : -TOGGLE_MV));
}

void Mechanisms::toggleStop() {
    m_link.setGroup(packets::TOGGLE_SLOT, packets::GroupMode::STOP, 0);
}

void Mechanisms::claw(ClawDirection direction) {
    switch (direction) {
        case ClawDirection::In:
            m_link.setGroup(packets::CLAW_SLOT, packets::GroupMode::VOLTAGE, static_cast<float>(CLAW_MV));
            break;
        case ClawDirection::Out:
            m_link.setGroup(packets::CLAW_SLOT, packets::GroupMode::VOLTAGE, static_cast<float>(-CLAW_MV));
            break;
        case ClawDirection::Stopped:
            m_link.setGroup(packets::CLAW_SLOT, packets::GroupMode::STOP, 0);
            break;
    }
}

void Mechanisms::stop() {
    m_link.setGroup(packets::CASCADE_RED_SLOT, packets::GroupMode::STOP, 0);
    m_link.setGroup(packets::CASCADE_GREEN_SLOT, packets::GroupMode::STOP, 0);
    m_link.setGroup(packets::TOGGLE_SLOT, packets::GroupMode::STOP, 0);
    m_link.setGroup(packets::CLAW_SLOT, packets::GroupMode::STOP, 0);
}
