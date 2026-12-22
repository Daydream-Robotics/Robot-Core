#include "autonomous/mechanisms.hpp"

#include <cmath>

#include "config/constants/driveConstants.hpp"
#include "config/constants/mechanismConstants.hpp"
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
    // up at CASCADE_RPM, down at AUTON_CASCADE_DOWN_RPM. if the height isn't known yet go at the up speed
    const std::optional<double> height = cascadeHeightDeg();
    const int rpm = height && m_cascadeTargetDeg < *height ? AUTON_CASCADE_DOWN_RPM : CASCADE_RPM;
    m_link.setGroup(packets::CASCADE_SLOT, packets::GroupMode::POSITION, static_cast<float>(m_cascadeTargetDeg),
                    static_cast<int16_t>(rpm));
}

std::optional<double> Mechanisms::cascadeHeightDeg() const {
    return positionDeg(packets::CASCADE_SLOT);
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
        case ClawDirection::IdleIn:
            m_link.setGroup(packets::CLAW_SLOT, packets::GroupMode::VOLTAGE, static_cast<float>(CLAW_IDLE_MV));
            break;
        case ClawDirection::Stopped:
            m_link.setGroup(packets::CLAW_SLOT, packets::GroupMode::STOP, 0);
            break;
    }
}

void Mechanisms::stop() {
    m_link.setGroup(packets::CASCADE_SLOT, packets::GroupMode::STOP, 0);
    m_link.setGroup(packets::TOGGLE_SLOT, packets::GroupMode::STOP, 0);
    m_link.setGroup(packets::CLAW_SLOT, packets::GroupMode::STOP, 0);
}
