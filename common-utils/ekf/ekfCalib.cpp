// Fits for the #193 tuning routines, runs on a laptop.
//
//   ekf_calib <routine> <logDir>
//
// Reads a run folder from one of the Nano's tuning routines (jetson-nano/src/tuning/) and prints the
// constants.h values it fits. routine is the TUNING_ROUTINES name: imu_still, tracking_repeat, spin,
// ime_slip or latency. fwd_rev_stop_go logs are fit with ekf_sweep instead.

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

#include "config/constants.h"
#include "localization/ekf/log/ekfLogReader.hpp"

namespace {

/// @brief mean |e| of a zero-mean normal error is sigma * sqrt(2 / pi), this turns a fitted mean |e| back into sigma
constexpr double HALF_NORMAL_TO_SIGMA = 1.2533141373155003;

/**
 * @brief Prints one fitted value next to the constants.h value it would replace.
 *
 * @param name Constant name.
 * @param fitted Fitted value.
 * @param now Value in constants.h now.
 * @param unit Unit to print after both.
 */
void suggest(const char* name, double fitted, double now, const char* unit) {
    std::printf("  %-36s %-12.6g (now %.6g) %s\n", name, fitted, now, unit);
}

/**
 * @brief A value at a percentile of a list.
 *
 * @param v Values, sorted in place.
 * @param p Percentile, 0 to 1.
 * @return double The value at p, 0 for an empty list.
 */
double percentile(std::vector<double>& v, double p) {
    if (v.empty()) {
        return 0.0;
    }
    std::sort(v.begin(), v.end());
    return v[static_cast<std::size_t>(p * static_cast<double>(v.size() - 1))];
}

/**
 * @brief Allan deviation of the IMU turn rate over a still run.
 *
 * The heading increments are summed into a heading every cycle. The deviation at the cluster time
 * near 1 s is the white noise (ODOM_EKF_IMU_NOISE_DENSITY, rad/sqrt(s)), the bottom of the curve
 * is how steady the rate stays (ODOM_EKF_IMU_BIAS_SIGMA, rad/s).
 *
 * @param log imu_still run.
 * @return bool false if the log has under a minute of heading.
 */
bool fitImuStill(const EkfLog& log) {
    // heading summed from the increments, and the cycle lengths
    std::vector<double> theta{0.0};
    std::vector<double> periods;
    for (const HeadingRecord& h : log.heading) {
        // if the IMU had no answer for a cycle hold the heading
        theta.push_back(theta.back() + h.dTheta.value_or(0.0));
        periods.push_back(static_cast<double>(h.t1Us - h.t0Us) * 1e-6);
    }
    if (periods.empty()) {
        std::printf("no heading in the log\n");
        return false;
    }
    const double tau0 = percentile(periods, 0.5);
    const std::size_t n = theta.size();
    const double runSec = tau0 * static_cast<double>(n - 1);
    if (runSec < 60.0) {
        std::printf("only %.0f s of heading, need at least 60 s still\n", runSec);
        return false;
    }

    // overlapping Allan deviation of the rate at cluster sizes 1, 2, 4, ... up to a tenth of the run
    std::printf("imu_still: %.0f s, cycle %.1f ms, drift %.3f deg/min over the run\n\n", runSec, tau0 * 1e3,
                (theta.back() - theta.front()) * 180.0 / M_PI / (runSec / 60.0));
    std::printf("  %10s %14s %14s\n", "tau (s)", "adev (rad/s)", "adev (deg/s)");
    std::vector<std::pair<double, double>> curve;
    for (std::size_t m = 1; 10 * m <= n; m *= 2) {
        const double tau = tau0 * static_cast<double>(m);
        double sum = 0.0;
        for (std::size_t k = 0; k + 2 * m < n; ++k) {
            const double d = theta[k + 2 * m] - 2.0 * theta[k + m] + theta[k];
            sum += d * d;
        }
        const double adev = std::sqrt(sum / (2.0 * tau * tau * static_cast<double>(n - 2 * m)));
        curve.emplace_back(tau, adev);
        std::printf("  %10.3f %14.3e %14.3e\n", tau, adev, adev * 180.0 / M_PI);
    }

    // white noise: the curve at 1 s, interpolated in log-log between the cluster times around it
    double atOneSec = curve.front().second * std::sqrt(curve.front().first);
    for (std::size_t i = 1; i < curve.size(); ++i) {
        if (curve[i].first >= 1.0) {
            const double f = std::log(1.0 / curve[i - 1].first) / std::log(curve[i].first / curve[i - 1].first);
            atOneSec = std::exp(std::log(curve[i - 1].second) + f * (std::log(curve[i].second) - std::log(curve[i - 1].second)));
            break;
        }
    }

    // steadiness: the bottom of the curve
    const auto bottom = std::min_element(curve.begin(), curve.end(),
                                         [](const auto& a, const auto& b) { return a.second < b.second; });

    std::printf("\nbottom of the curve %.3e rad/s at tau %.1f s (bias instability %.3e rad/s)\n\n", bottom->second,
                bottom->first, bottom->second / 0.664);
    suggest("ODOM_EKF_IMU_NOISE_DENSITY", atOneSec, ODOM_EKF_IMU_NOISE_DENSITY, "rad/sqrt(s)");
    suggest("ODOM_EKF_IMU_BIAS_SIGMA", bottom->second, ODOM_EKF_IMU_BIAS_SIGMA, "rad/s");
    return true;
}

/**
 * @brief Tracking wheel noise from how far the robot ends from its start mark, and its still jitter.
 *
 * The routine drives each leg back until the parallel wheel reads its start again. If the wheel were
 * perfect the robot would end on its start mark. The EKF puts PER_IN * |ds| of independent error on
 * each cycle, so over the run the error adds up to PER_IN * sqrt(sum ds^2), which is set to the
 * measured distance from the mark.
 *
 * @param log tracking_repeat run.
 * @param closureIn Measured distance from the start mark along the drive direction (in), nothing if not given.
 * @return bool false if the parallel wheel never moved.
 */
bool fitTrackingRepeat(const EkfLog& log, std::optional<double> closureIn) {
    double sumSq = 0.0;
    double travel = 0.0;
    double smallestStep = INFINITY;
    std::vector<double> still;
    std::vector<double> legs;
    bool inLeg = false;
    for (const OdomInputs& in : log.inputs) {
        if (!in.parValid) {
            continue;
        }
        const double ds = std::abs(in.dsPar);
        sumSq += in.dsPar * in.dsPar;
        travel += ds;
        if (ds > 0.0) {
            smallestStep = std::min(smallestStep, ds);
        }

        // if the drive wheels aren't turning this cycle the wheel's reading is jitter
        if (in.imeValid && std::abs(in.dsLeft) < 1e-3 && std::abs(in.dsRight) < 1e-3) {
            still.push_back(in.dsPar);
        }

        // a leg is a run of cycles moving faster than 1 in/s, add up each one's travel
        const bool moving = in.dt > 0.0 && ds / in.dt > 1.0;
        if (moving && !inLeg) {
            legs.push_back(0.0);
        }
        if (moving) {
            legs.back() += in.dsPar;
        }
        inLeg = moving;
    }
    if (travel < 1.0) {
        std::printf("the parallel wheel didn't move\n");
        return false;
    }

    std::printf("tracking_repeat: %zu legs, %.1f in of parallel wheel travel\n", legs.size(), travel);
    for (std::size_t i = 0; i < legs.size(); ++i) {
        std::printf("  leg %zu: %+.2f in\n", i + 1, legs[i]);
    }

    // floor: the still jitter, at least the encoder's own step over sqrt(12)
    double rms = 0.0;
    for (const double d : still) {
        rms += d * d;
    }
    rms = still.empty() ? 0.0 : std::sqrt(rms / static_cast<double>(still.size()));
    const double quantum = std::isfinite(smallestStep) ? smallestStep / std::sqrt(12.0) : 0.0;
    std::printf("\nstill jitter %.2e in over %zu cycles, encoder step %.2e in\n\n", rms, still.size(), smallestStep);
    suggest("ODOM_EKF_TRACKING_SIGMA_FLOOR", std::max(rms, quantum), ODOM_EKF_TRACKING_SIGMA_FLOOR, "in");

    // per inch: the closure against the summed squared travel
    if (!closureIn) {
        std::printf("  ODOM_EKF_TRACKING_SIGMA_PER_IN needs --closure-in <distance from the start mark (in)>\n");
        return true;
    }
    suggest("ODOM_EKF_TRACKING_SIGMA_PER_IN", std::abs(*closureIn) / std::sqrt(sumSq), ODOM_EKF_TRACKING_SIGMA_PER_IN, "");
    std::printf("  one run is one sample of the closure, repeat it 3 or more times and use the rms of the closures\n");
    return true;
}

/**
 * @brief Track width and tracking wheel offsets from in-place spins against the IMU.
 *
 * Spinning in place, the odom EKF's model says dsLeft - dsRight = TRACK_WIDTH * dTheta,
 * dsPar = -PARALLEL_TRACKING_WHEEL_OFFSET * dTheta and dsPerp = -PERPENDICULAR_TRACKING_WHEEL_OFFSET * dTheta.
 * Each is a least-squares line through the origin over every cycle.
 *
 * @param log spin run.
 * @return bool false if the IMU turned less than one full turn.
 */
bool fitSpin(const EkfLog& log) {
    // sums for each line, per direction (0 clockwise, 1 counterclockwise) and both (2)
    struct Sums {
        double tt = 0.0, track = 0.0, par = 0.0, perp = 0.0, turned = 0.0;
    };
    Sums dir[3];
    double ttPar[3] = {}, ttPerp[3] = {}, ttIme[3] = {};
    for (const OdomInputs& in : log.inputs) {
        if (!in.imuValid) {
            continue;
        }
        const double t = in.dTheta;
        for (const int d : {t >= 0.0 ? 0 : 1, 2}) {
            dir[d].turned += t;
            if (in.imeValid) {
                dir[d].track += (in.dsLeft - in.dsRight) * t;
                ttIme[d] += t * t;
            }
            if (in.parValid) {
                dir[d].par += in.dsPar * t;
                ttPar[d] += t * t;
            }
            if (in.perpValid) {
                dir[d].perp += in.dsPerp * t;
                ttPerp[d] += t * t;
            }
        }
    }
    if (std::abs(dir[0].turned) + std::abs(dir[1].turned) < 2.0 * M_PI) {
        std::printf("the IMU turned less than one full turn\n");
        return false;
    }

    // a line through the origin, nothing if that source never had a reading
    const auto slope = [](double xy, double xx) { return xx > 0.0 ? xy / xx : NAN; };
    std::printf("spin: IMU turned %+.1f deg clockwise and %+.1f deg counterclockwise\n\n", dir[0].turned * 180.0 / M_PI,
                dir[1].turned * 180.0 / M_PI);
    std::printf("  %-36s %12s %12s %12s\n", "", "clockwise", "counter", "both");
    std::printf("  %-36s %12.4f %12.4f %12.4f\n", "TRACK_WIDTH (in)", slope(dir[0].track, ttIme[0]),
                slope(dir[1].track, ttIme[1]), slope(dir[2].track, ttIme[2]));
    std::printf("  %-36s %12.4f %12.4f %12.4f\n", "PARALLEL_TRACKING_WHEEL_OFFSET (in)", -slope(dir[0].par, ttPar[0]),
                -slope(dir[1].par, ttPar[1]), -slope(dir[2].par, ttPar[2]));
    std::printf("  %-36s %12.4f %12.4f %12.4f\n\n", "PERPENDICULAR_TRACKING_WHEEL_OFFSET (in)",
                -slope(dir[0].perp, ttPerp[0]), -slope(dir[1].perp, ttPerp[1]), -slope(dir[2].perp, ttPerp[2]));
    suggest("TRACK_WIDTH", slope(dir[2].track, ttIme[2]), TRACK_WIDTH, "in, from the drive IMEs, includes their scrub");
    suggest("PARALLEL_TRACKING_WHEEL_OFFSET", -slope(dir[2].par, ttPar[2]), PARALLEL_TRACKING_WHEEL_OFFSET, "in, + right");
    suggest("PERPENDICULAR_TRACKING_WHEEL_OFFSET", -slope(dir[2].perp, ttPerp[2]), PERPENDICULAR_TRACKING_WHEEL_OFFSET, "in, + behind");
    std::printf("  the two directions should agree within a few hundredths, the IMU heading scale has to be checked first (the start mark)\n");
    return true;
}

/**
 * @brief IME error against the tracking wheels and the IMU, fit to the odom EKF's IME noise model.
 *
 * Each cycle the EKF expects dsLeft = vY dt + dTheta * TRACK_WIDTH / 2 and dsRight = vY dt - dTheta * TRACK_WIDTH / 2,
 * with vY dt = dsPar + PARALLEL_TRACKING_WHEEL_OFFSET * dTheta. The miss on each side is fit as
 * |e| = PER_IN |ds| + PER_OMEGA |omega| + PER_ACCEL |accel| + FLOOR, then scaled from a mean |e| to a sigma.
 *
 * @param log ime_slip run.
 * @return bool false if there are too few cycles with every source valid.
 */
bool fitImeSlip(const EkfLog& log) {
    // forward speed from the parallel wheel each cycle, for the acceleration
    const std::vector<OdomInputs>& in = log.inputs;
    std::vector<std::optional<double>> vY(in.size());
    for (std::size_t i = 0; i < in.size(); ++i) {
        if (in[i].parValid && in[i].imuValid && in[i].dt > 0.0) {
            vY[i] = (in[i].dsPar + PARALLEL_TRACKING_WHEEL_OFFSET * in[i].dTheta) / in[i].dt;
        }
    }

    // one row per side per cycle: (|ds|, |omega|, |accel|, 1) -> |e|
    std::vector<Eigen::Vector4d> rows;
    std::vector<double> misses;
    for (std::size_t i = 1; i + 1 < in.size(); ++i) {
        const OdomInputs& c = in[i];
        if (!c.imeValid || !vY[i] || !vY[i - 1] || !vY[i + 1]) {
            continue;
        }
        const double span = static_cast<double>(in[i + 1].tUs - in[i - 1].tUs) * 1e-6;
        if (span <= 0.0) {
            continue;
        }
        const double accel = std::abs((*vY[i + 1] - *vY[i - 1]) / span);
        const double omega = std::abs(c.dTheta / c.dt);
        const double vydt = *vY[i] * c.dt;
        const double half = c.dTheta * TRACK_WIDTH / 2.0;
        rows.emplace_back(std::abs(c.dsLeft), omega, accel, 1.0);
        misses.push_back(std::abs(c.dsLeft - (vydt + half)));
        rows.emplace_back(std::abs(c.dsRight), omega, accel, 1.0);
        misses.push_back(std::abs(c.dsRight - (vydt - half)));
    }
    if (rows.size() < 100) {
        std::printf("only %zu usable cycles, need the tracking wheel, the IMU and both IMEs\n", rows.size() / 2);
        return false;
    }

    // least squares, dropping any term that comes out negative and fitting again
    bool use[4] = {true, true, true, true};
    Eigen::Vector4d coef = Eigen::Vector4d::Zero();
    for (int pass = 0; pass < 4; ++pass) {
        Eigen::Matrix4d ata = Eigen::Matrix4d::Zero();
        Eigen::Vector4d atb = Eigen::Vector4d::Zero();
        for (std::size_t r = 0; r < rows.size(); ++r) {
            Eigen::Vector4d x = rows[r];
            for (int j = 0; j < 4; ++j) {
                x[j] = use[j] ? x[j] : 0.0;
            }
            ata += x * x.transpose();
            atb += x * misses[r];
        }
        // a dropped term gets a 1 on the diagonal so the solve keeps it at 0
        for (int j = 0; j < 4; ++j) {
            if (!use[j]) {
                ata(j, j) = 1.0;
            }
        }
        coef = ata.ldlt().solve(atb);
        bool dropped = false;
        for (int j = 0; j < 4; ++j) {
            if (use[j] && coef[j] < 0.0) {
                use[j] = false;
                dropped = true;
            }
        }
        if (!dropped) {
            break;
        }
    }
    coef *= HALF_NORMAL_TO_SIGMA;
    for (int j = 0; j < 4; ++j) {
        coef[j] = use[j] ? coef[j] : 0.0;
    }

    std::printf("ime_slip: %zu cycles, uses TRACK_WIDTH %.3f and PARALLEL_TRACKING_WHEEL_OFFSET %.3f from constants.h, fit spin first\n\n",
                rows.size() / 2, TRACK_WIDTH, PARALLEL_TRACKING_WHEEL_OFFSET);
    suggest("ODOM_EKF_IME_SIGMA_PER_IN", coef[0], ODOM_EKF_IME_SIGMA_PER_IN, "");
    suggest("ODOM_EKF_IME_SIGMA_PER_OMEGA", coef[1], ODOM_EKF_IME_SIGMA_PER_OMEGA, "in per rad/s");
    suggest("ODOM_EKF_IME_SIGMA_PER_ACCEL", coef[2], ODOM_EKF_IME_SIGMA_PER_ACCEL, "in per in/s^2");
    suggest("ODOM_EKF_IME_SIGMA_FLOOR", coef[3], ODOM_EKF_IME_SIGMA_FLOOR, "in");
    return true;
}

/**
 * @brief Gaps between the brain's samples as the Nano received them.
 *
 * The step-to-motion gaps are printed live by the latency routine, the log has no record of when a
 * voltage was sent. This adds the sample gaps, which EKF_STALE_US has to stay above.
 *
 * @param log latency run, or any run.
 * @return bool false if the log has under 2 samples.
 */
bool fitLatency(const EkfLog& log) {
    if (log.samples.size() < 2) {
        std::printf("fewer than 2 samples in the log\n");
        return false;
    }
    std::vector<double> gaps;
    std::size_t stale = 0;
    for (std::size_t i = 1; i < log.samples.size(); ++i) {
        const int64_t gap = log.samples[i].tNanoUs - log.samples[i - 1].tNanoUs;
        gaps.push_back(static_cast<double>(gap) * 1e-3);
        if (gap > EKF_STALE_US) {
            ++stale;
        }
    }
    const double p50 = percentile(gaps, 0.5);
    const double p99 = percentile(gaps, 0.99);
    const double longest = gaps.back();
    std::printf("latency: %zu sample gaps, p50 %.2f ms, p99 %.2f ms, max %.2f ms, %zu longer than EKF_STALE_US (%.0f ms)\n",
                gaps.size(), p50, p99, longest, stale, EKF_STALE_US * 1e-3);
    std::printf("the routine printed the step-to-motion median and max on the Nano, compare those with EKF_POSE_MAX_AGE_US (%.0f ms)\n",
                EKF_POSE_MAX_AGE_US * 1e-3);
    return true;
}

}

int main(int argc, char** argv) {
    // need the routine and the log folder
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s <imu_still|tracking_repeat|spin|ime_slip|latency> <logDir> [--closure-in <in>]\n", argv[0]);
        return 2;
    }

    const char* routine = argv[1];
    const std::string logDir = argv[2];

    // tracking_repeat's measured distance from the start mark
    std::optional<double> closureIn;
    for (int i = 3; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], "--closure-in") == 0) {
            closureIn = std::atof(argv[i + 1]);
        }
    }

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
        fitted = fitTrackingRepeat(*log, closureIn);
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
