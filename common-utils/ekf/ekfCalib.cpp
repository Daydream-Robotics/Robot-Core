// Fits for the #193 tuning routines, runs on a laptop.
//
//   ekf_calib <routine> <logDir>
//
// Reads a run folder from one of the Nano's tuning routines (jetson-nano/src/tuning/) and prints the
// constants.h values it fits. routine is the TUNING_ROUTINES name: imu_still, tracking_repeat, spin,
// ime_slip or latency. fwd_rev_stop_go logs are fit with ekf_sweep instead.

#include <cstdio>
#include <cstring>
#include <optional>
#include <string>

#include "localization/ekf/log/ekfLogReader.hpp"

namespace {

/**
 * @brief Allan variance of the logged heading increments.
 *
 * @param log imu_still run.
 * @return bool false if the log is too short to fit.
 */
bool fitImuStill(const EkfLog& log) {
    // TODO(#193): 1. heading rate from heading.csv over the still run
    // TODO(#193): 2. Allan deviation at cluster times from one sample up to a tenth of the run
    // TODO(#193): 3. print the -1/2 slope value at 1 s as ODOM_EKF_IMU_NOISE_DENSITY and the flat bottom as ODOM_EKF_IMU_BIAS_SIGMA
    (void)log;
    return false;
}

/**
 * @brief Spread of the tracking wheel travel from leg to leg.
 *
 * @param log tracking_repeat run.
 * @return bool false if no legs were found.
 */
bool fitTrackingRepeat(const EkfLog& log) {
    // TODO(#193): 1. split the samples into legs at the stops
    // TODO(#193): 2. each leg's parallel wheel travel, forward and back
    // TODO(#193): 3. line through std dev against leg length, print the slope as ODOM_EKF_TRACKING_SIGMA_PER_IN and the intercept as _FLOOR
    (void)log;
    return false;
}

/**
 * @brief Track width and wheel offsets from in-place spins against the IMU.
 *
 * @param log spin run.
 * @return bool false if no spins were found.
 */
bool fitSpin(const EkfLog& log) {
    // TODO(#193): 1. per spin, IMU heading change and left/right IME travel and tracking wheel travel
    // TODO(#193): 2. TRACK_WIDTH = (right - left) / heading change, averaged over both directions
    // TODO(#193): 3. each tracking wheel offset = its travel / heading change
    (void)log;
    return false;
}

/**
 * @brief IME error against the tracking wheels at each step voltage.
 *
 * @param log ime_slip run.
 * @return bool false if no steps were found.
 */
bool fitImeSlip(const EkfLog& log) {
    // TODO(#193): 1. per cycle, IME travel minus tracking wheel travel, with |ds|, |omega| and forward accel from inputs.csv and odom.csv
    // TODO(#193): 2. least squares of |error| on |ds|, |omega|, |accel| and a constant
    // TODO(#193): 3. print ODOM_EKF_IME_SIGMA_PER_IN, _PER_OMEGA, _PER_ACCEL and _FLOOR
    (void)log;
    return false;
}

/**
 * @brief Gap from each voltage step to the first wheel movement.
 *
 * @param log latency run.
 * @return bool false if no steps were found.
 */
bool fitLatency(const EkfLog& log) {
    // TODO(#193): 1. the step times the routine printed, or a marker in the log once there is one
    // TODO(#193): 2. first sample after each step with a nonzero wheelStepRad
    // TODO(#193): 3. print the median and max gap against EKF_POSE_MAX_AGE_US and EKF_STALE_US
    (void)log;
    return false;
}

}

int main(int argc, char** argv) {
    // need the routine and the log folder
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s <imu_still|tracking_repeat|spin|ime_slip|latency> <logDir>\n", argv[0]);
        return 2;
    }

    const char* routine = argv[1];
    const std::string logDir = argv[2];

    // if the folder isn't an EKF log say which and return 1
    const std::optional<EkfLog> log = readEkfLog(logDir);
    if (!log) {
        std::fprintf(stderr, "couldn't read an EKF log from %s\n", logDir.c_str());
        return 1;
    }

    // run the fit for that routine
    bool fitted = false;
    if (std::strcmp(routine, "imu_still") == 0) {
        fitted = fitImuStill(*log);
    }
    else if (std::strcmp(routine, "tracking_repeat") == 0) {
        fitted = fitTrackingRepeat(*log);
    }
    else if (std::strcmp(routine, "spin") == 0) {
        fitted = fitSpin(*log);
    }
    else if (std::strcmp(routine, "ime_slip") == 0) {
        fitted = fitImeSlip(*log);
    }
    else if (std::strcmp(routine, "latency") == 0) {
        fitted = fitLatency(*log);
    }
    else {
        std::fprintf(stderr, "unknown routine %s\n", routine);
        return 2;
    }

    return fitted ? 0 : 1;
}
