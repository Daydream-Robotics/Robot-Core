#include "autonomous/mechanisms.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "config/constants/autonConstants.hpp"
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

void Mechanisms::sendCascade(double deg, int rpm) {
    // from the auton-start zero to the motors' own frame
    m_link.setGroup(packets::CASCADE_SLOT, packets::GroupMode::POSITION, static_cast<float>(m_floorDeg + deg),
                    static_cast<int16_t>(rpm));
}

void Mechanisms::cascadeTo(double deg) {
    // a move asked for during the wind-in goes once the string is taut
    if (m_winding) {
        m_windPendingDeg = deg;
        return;
    }
    // clamped from the auton-start zero, the floor the cascade's range is from
    m_cascadeTargetDeg = mechanisms::clampCascadeDeg(deg);
    // up at CASCADE_RPM, down at AUTON_CASCADE_DOWN_RPM. if the height isn't known yet go at the up speed
    const std::optional<double> height = cascadeHeightDeg();
    const int rpm = height && m_cascadeTargetDeg < *height ? AUTON_CASCADE_DOWN_RPM : CASCADE_RPM;
    m_cascadeCommandDeg = m_cascadeTargetDeg;
    sendCascade(m_cascadeCommandDeg, rpm);
    // the trim's first check is a period from now, against where it starts
    m_trimLastDeg = height.value_or(m_cascadeTargetDeg);
    m_trimCheckAt = std::chrono::steady_clock::now();
}

void Mechanisms::startWindIn() {
    m_windPendingDeg.reset();
    // wind-in off: the slack was wound in by hand before auton, so zero where the cascade reads now
    if (AUTON_CASCADE_WIND_MV <= 0) {
        const std::optional<double> raw = positionDeg(packets::CASCADE_SLOT);
        m_floorDeg = raw.value_or(0.0);
        std::fprintf(stderr, "[CASCADE] zeroed at %.1f deg%s\n", m_floorDeg, raw ? "" : " (no reading, motors' zero)");
        return;
    }
    // heights read on the motors' own frame until the string is taut
    m_floorDeg = 0.0;
    m_winding = true;
    m_windStartAt = std::chrono::steady_clock::now();
    m_windCheckAt = m_windStartAt;
    m_windLastDeg = positionDeg(packets::CASCADE_SLOT).value_or(0.0);
    std::fprintf(stderr, "[CASCADE] wind-in at %d mV from %.1f deg\n", AUTON_CASCADE_WIND_MV, m_windLastDeg);
    m_link.setGroup(packets::CASCADE_SLOT, packets::GroupMode::VOLTAGE, static_cast<float>(AUTON_CASCADE_WIND_MV));
}

void Mechanisms::updateWindIn() {
    const auto now = std::chrono::steady_clock::now();
    if (now - m_windCheckAt < std::chrono::milliseconds(AUTON_CASCADE_WIND_CHECK_MS)) {
        return;
    }
    m_windCheckAt = now;
    const std::optional<double> raw = positionDeg(packets::CASCADE_SLOT);
    const double moved = raw ? std::abs(*raw - m_windLastDeg) : 0.0;
    if (raw) {
        m_windLastDeg = *raw;
    }
    const auto ran = std::chrono::duration_cast<std::chrono::milliseconds>(now - m_windStartAt).count();
    const bool taut = ran >= AUTON_CASCADE_WIND_MIN_MS && raw && moved < AUTON_CASCADE_WIND_STILL_DEG;
    const bool timedOut = ran >= AUTON_CASCADE_WIND_TIMEOUT_MS;
    if (!taut && !timedOut) {
        return;
    }
    // every height from here on is from the taut string
    m_winding = false;
    m_floorDeg = m_windLastDeg;
    std::fprintf(stderr, "[CASCADE] wind-in %s after %lld ms, floor at %.1f deg\n", taut ? "taut" : "timed out",
                 static_cast<long long>(ran), m_floorDeg);
    // the move asked for meanwhile, or hold the floor
    const double next = m_windPendingDeg.value_or(AUTON_CASCADE_FLOOR_DEG);
    m_windPendingDeg.reset();
    cascadeTo(next);
}

void Mechanisms::update() {
    if (m_winding) {
        updateWindIn();
        return;
    }
    // off, or a floor target that would push the cascade into its hard stop
    if (AUTON_CASCADE_TRIM_MAX_DEG <= 0.0 || m_cascadeTargetDeg < AUTON_CASCADE_TRIM_MIN_TARGET_DEG) {
        return;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now - m_trimCheckAt < std::chrono::milliseconds(AUTON_CASCADE_TRIM_PERIOD_MS)) {
        return;
    }
    const std::optional<double> height = cascadeHeightDeg();
    if (!height) {
        return;
    }
    const double moved = std::abs(*height - m_trimLastDeg);
    m_trimLastDeg = *height;
    m_trimCheckAt = now;
    // still on its way, or close enough
    const double error = m_cascadeTargetDeg - *height;
    if (moved > AUTON_CASCADE_TRIM_STILL_DEG || std::abs(error) <= AUTON_CASCADE_TRIM_DEADBAND_DEG) {
        return;
    }
    // stopped well off the target is something in the way, not sag, so leave it
    if (std::abs(error) > AUTON_CASCADE_TOLERANCE_DEG) {
        return;
    }
    // command past the target by the error, at most AUTON_CASCADE_TRIM_MAX_DEG either way
    const double command = mechanisms::clampCascadeDeg(
        std::clamp(m_cascadeCommandDeg + error, m_cascadeTargetDeg - AUTON_CASCADE_TRIM_MAX_DEG,
                   m_cascadeTargetDeg + AUTON_CASCADE_TRIM_MAX_DEG));
    if (std::abs(command - m_cascadeCommandDeg) < 0.5) {
        return;
    }
    std::fprintf(stderr, "[CASCADE] trim: holding %.1f of %.1f deg, commanding %.1f\n", *height, m_cascadeTargetDeg,
                 command);
    m_cascadeCommandDeg = command;
    sendCascade(m_cascadeCommandDeg, CASCADE_RPM);
}

std::optional<double> Mechanisms::cascadeHeightDeg() const {
    // from the taut floor
    const std::optional<double> raw = positionDeg(packets::CASCADE_SLOT);
    if (!raw) {
        return std::nullopt;
    }
    return *raw - m_floorDeg;
}

bool Mechanisms::cascadeThere() const {
    if (m_winding) {
        return false;
    }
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

void Mechanisms::driveSides(double leftMv, double rightMv) {
    m_link.setGroup(packets::driveSlot(0), packets::GroupMode::VOLTAGE, static_cast<float>(leftMv));
    m_link.setGroup(packets::driveSlot(1), packets::GroupMode::VOLTAGE, static_cast<float>(rightMv));
}

void Mechanisms::stop() {
    // a floor target so the trim doesn't start it again
    m_cascadeTargetDeg = AUTON_CASCADE_FLOOR_DEG;
    m_winding = false;
    m_windPendingDeg.reset();
    m_link.setGroup(packets::CASCADE_SLOT, packets::GroupMode::STOP, 0);
    m_link.setGroup(packets::TOGGLE_SLOT, packets::GroupMode::STOP, 0);
    m_link.setGroup(packets::CLAW_SLOT, packets::GroupMode::STOP, 0);
}
