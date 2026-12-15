#include "localization/ekf/odomInputs.hpp"

#include <cmath>

#include "config/constants.h"
#include "protocol/packets.hpp"

std::optional<OdomInputs> OdomInputAdapter::convert(const SerialLink::Sample& sample, const HeadingSource& imu) {
    // if the sample's positions are unknown forget the last sample and return nothing, the next known sample starts
    // fresh
    if (!sample.positionsKnown) {
        reset();
        return std::nullopt;
    }

    // if this is the first sample, start from it and return nothing
    if (!m_lastTUs) {
        rememberSample(sample);
        return std::nullopt;
    }

    // if the positions restarted from 0 (brain reboot or config change) or the channel count changed,
    // start over from this sample and return nothing, the sanity check can't catch a small or slow jump
    if (sample.positionEpoch != m_lastEpoch ||
        sample.imeRad.size() != m_lastImeRad.size() || sample.wheelRad.size() != m_lastWheelRad.size()) {
        rememberSample(sample);
        return std::nullopt;
    }

    // start and end of this cycle, Nano steady_clock (us)
    const int64_t t0Us = *m_lastTUs;
    const int64_t t1Us = sample.tNanoUs;

    // real dt, a skipped stateSeq makes this a multiple of 10 ms
    const double dt = static_cast<double>(t1Us - t0Us) * 1e-6;

    // duplicate or out of order, keep the previous time
    if (dt <= 0.0) {
        return std::nullopt;
    }

    // gap past the IMU history, start over from this sample
    if (dt > ODOM_INPUT_STALL_DT) {
        rememberSample(sample);
        return std::nullopt;
    }

    // every source starts invalid at zero
    OdomInputs in;
    in.tUs = t1Us;
    in.dt = dt;

    // most travel any source could see this cycle
    const double maxDs = ODOM_INPUT_MAX_SPEED * dt;

    // one tracking wheel: rad -> in, valid if present, not missing, finite, and possible
    const auto wheel = [&](int slot, double forwardDiameter, double backDiameter, double& ds, bool& valid) {
        // no reading for this slot yet
        if (slot >= static_cast<int>(sample.wheelRad.size()) ||
            slot >= static_cast<int>(sample.wheelFlags.size())) {
            return;
        }
        // arc length since the previous converted sample, angle change times the radius for the way it rolled
        const double dRad = sample.wheelRad[slot] - m_lastWheelRad[slot];
        ds = dRad * ((dRad >= 0.0 ? forwardDiameter : backDiameter) / 2.0);
        valid = !(sample.wheelFlags[slot] & packets::fault::MISSING) && std::isfinite(ds) && std::abs(ds) <= maxDs;
    };
    wheel(ODOM_PAR_WHEEL, PARALLEL_TRACKING_WHEEL_DIAMETER, PARALLEL_TRACKING_WHEEL_DIAMETER_BACK, in.dsPar, in.parValid);
    wheel(ODOM_PERP_WHEEL, PERPENDICULAR_TRACKING_WHEEL_DIAMETER, PERPENDICULAR_TRACKING_WHEEL_DIAMETER, in.dsPerp,
          in.perpValid);

    // drive IMEs: output shaft rad -> wheel in, one value per group
    if (ODOM_LEFT_GROUP < static_cast<int>(sample.imeRad.size()) &&
        ODOM_RIGHT_GROUP < static_cast<int>(sample.imeRad.size()) &&
        ODOM_LEFT_GROUP < static_cast<int>(sample.groupFlags.size()) &&
        ODOM_RIGHT_GROUP < static_cast<int>(sample.groupFlags.size())) {
        // inches of wheel travel per radian of output shaft
        const double inPerRad = DRIVE_GEAR_RATIO * (DRIVE_WHEEL_DIAMETER_INCHES / 2.0);
        // travel since the previous converted sample, each side
        in.dsLeft = (sample.imeRad[ODOM_LEFT_GROUP] - m_lastImeRad[ODOM_LEFT_GROUP]) * inPerRad;
        in.dsRight = (sample.imeRad[ODOM_RIGHT_GROUP] - m_lastImeRad[ODOM_RIGHT_GROUP]) * inPerRad;
        // each side present, finite, and possible
        const bool leftOk = !(sample.groupFlags[ODOM_LEFT_GROUP] & packets::fault::MISSING) &&
                            std::isfinite(in.dsLeft) && std::abs(in.dsLeft) <= maxDs;
        const bool rightOk = !(sample.groupFlags[ODOM_RIGHT_GROUP] & packets::fault::MISSING) &&
                             std::isfinite(in.dsRight) && std::abs(in.dsRight) <= maxDs;
        // the EKF uses both sides together
        in.imeValid = leftOk && rightOk;
    }

    // IMU heading change over exactly the same interval as the wheels
    const std::optional<double> dTheta = imu.headingIncrement(t0Us, t1Us);
    if (dTheta && std::isfinite(*dTheta) && std::abs(*dTheta) <= ODOM_INPUT_MAX_OMEGA * dt) {
        in.dTheta = *dTheta;
        in.imuValid = true;
    }

    // this cycle's end is the next cycle's start
    rememberSample(sample);
    return in;
}

void OdomInputAdapter::rememberSample(const SerialLink::Sample& sample) {
    // store the sample's time and positions as the next cycle's start
    m_lastTUs = sample.tNanoUs;
    m_lastImeRad = sample.imeRad;
    m_lastWheelRad = sample.wheelRad;
    m_lastEpoch = sample.positionEpoch;
}

void OdomInputAdapter::reset() {
    // clear the time and positions so the next sample is treated as the first
    m_lastTUs.reset();
    m_lastImeRad.clear();
    m_lastWheelRad.clear();
}
