// Fits for the #193 tuning routines, runs on a laptop.
//
//   ekf_calib <routine> [logDir] [closure in]
//
// Reads a run folder from one of the Nano's tuning routines (jetson-nano/src/tuning/) and prints the
// constants/ values it fits. routine is the TUNING_ROUTINES name: imu_still, tracking_repeat, spin,
// ime_slip, latency or motor_step. fwd_rev_stop_go logs are fit with ekf_sweep instead. Without logDir it searches the
// newest EKF_CALIB_SEARCH_RUNS runs under EKF_LOG_ROOT for one that had that routine armed on the brain.
//
//   ekf_calib slip [--rate] [logDir ...]
//
// Fits MPC_SLIP_* and MPC_SLIDE_LAG_*_S from auton runs with turns at speed, like the tight S and its mirror
// driven forward and backward. Without folders it uses the newest EKF_CALIB_SLIP_RUNS runs that have them.
//
// The closure is for tracking_repeat: the robot's signed distance from its start mark along the
// drive direction (in), positive if the robot ended ahead of the mark (forward) and negative if behind.
// It can also be given as --closure-in <in>.

#include <Eigen/Dense>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "config/constants/driveConstants.hpp"
#include "config/constants/odomConstants.hpp"
#include "config/constants/mpcConstants.hpp"
#include "config/constants/ekfConstants.hpp"
#include "config/constants/tuningConstants.hpp"
#include "localization/ekf/log/ekfLogReader.hpp"
#include "tuning/tuningIds.hpp"
#include "utils/mathHelpers.hpp"

namespace {

/// @brief mean |e| of a zero-mean normal error is sigma * sqrt(2 / pi), this turns a fitted mean |e| back into sigma
constexpr double HALF_NORMAL_TO_SIGMA = 1.2533141373155003;

/**
 * @brief Prints one fitted value next to the constants/ value it would replace.
 *
 * @param name Constant name.
 * @param fitted Fitted value.
 * @param now Value in constants/ now.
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
 * near 1 s is the white noise (ODOM_EKF_IMU_NOISE_DENSITY, rad/sqrt(s)). The bottom of the curve is
 * ODOM_EKF_IMU_BIAS_SIGMA (rad/s). The odom EKF adds ODOM_EKF_IMU_BIAS_SIGMA * dt to each cycle's
 * heading sigma as its own term. In the filter it is extra white noise on every increment, it
 * doesn't model a drifting bias.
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
                (theta.back() - theta.front()) * DEG_PER_RAD / (runSec / 60.0));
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
        std::printf("  %10.3f %14.3e %14.3e\n", tau, adev, adev * DEG_PER_RAD);
    }
    if (curve.empty()) {
        std::printf("too few samples for Allan deviation\n");
        return false;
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

    // the bottom of the curve
    const auto bottom = std::min_element(curve.begin(), curve.end(),
                                         [](const auto& a, const auto& b) { return a.second < b.second; });

    std::printf("\nbottom of the curve %.3e rad/s at tau %.1f s\n", bottom->second, bottom->first);
    std::printf("the odom EKF adds ODOM_EKF_IMU_BIAS_SIGMA * dt to every cycle's heading sigma as extra white noise,"
                " it doesn't track a drifting bias\n\n");
    suggest("ODOM_EKF_IMU_NOISE_DENSITY", atOneSec, ODOM_EKF_IMU_NOISE_DENSITY, "rad/sqrt(s)");
    suggest("ODOM_EKF_IMU_BIAS_SIGMA", bottom->second, ODOM_EKF_IMU_BIAS_SIGMA, "rad/s, times dt per cycle");
    return true;
}

/**
 * @brief One out leg of tracking_repeat and the back leg after it.
 */
struct LegPair {
    std::optional<double> out; ///< parallel wheel travel driving forward (in), nothing if the log has no out leg here
    std::optional<double> back; ///< parallel wheel travel driving back (in), nothing if the log has no back leg here
};

/**
 * @brief Tracking wheel noise from how far the robot ends from its start mark, and its still jitter.
 *
 * The routine drives each leg back until the parallel wheel reads its start again, then the robot
 * brakes and slides a little, so the wheel's net reading over the run isn't exactly 0. The closure error is the measured
 * distance from the mark minus the wheel's net reading. The EKF puts PER_IN * |ds| + FLOOR of
 * independent error on each cycle, so the predicted closure variance is sum (PER_IN * |ds| + FLOOR)^2.
 * With FLOOR fixed to the still jitter this is solved for PER_IN against the squared closure error.
 *
 * @param log tracking_repeat run.
 * @param closureIn Signed distance of the robot from its start mark along the drive direction (in),
 *                  positive if the robot ended ahead of the mark (forward), nothing if not given.
 * @return bool false if the parallel wheel never moved.
 */
bool fitTrackingRepeat(const EkfLog& log, std::optional<double> closureIn) {
    double sumSq = 0.0;
    double travel = 0.0;
    double net = 0.0;
    std::size_t cycles = 0;
    double smallestStep = INFINITY;
    std::vector<double> still;
    std::vector<double> legs;
    bool inLeg = false;
    double quietSec = 0.0;
    for (const OdomInputs& in : log.inputs) {
        if (!in.parValid) {
            continue;
        }
        const double ds = std::abs(in.dsPar);
        sumSq += in.dsPar * in.dsPar;
        travel += ds;
        net += in.dsPar;
        ++cycles;
        if (ds > 0.0) {
            smallestStep = std::min(smallestStep, ds);
        }

        // if the drive wheels aren't turning this cycle the wheel's reading is jitter
        if (in.imeLeftValid && in.imeRightValid && std::abs(in.dsLeft) < 1e-3 && std::abs(in.dsRight) < 1e-3) {
            still.push_back(in.dsPar);
        }

        // a leg is a run of cycles moving faster than 1 in/s one way, it ends after EKF_CALIB_LEG_GAP_SEC without
        // moving or when the wheel turns the other way, the wheel only updates every other cycle
        const bool moving = in.dt > 0.0 && ds / in.dt > 1.0;
        if (moving) {
            const bool reversed = inLeg && !legs.empty() && (legs.back() > 0.0) != (in.dsPar > 0.0);
            if (!inLeg || reversed) {
                legs.push_back(0.0);
            }
            legs.back() += in.dsPar;
            inLeg = true;
            quietSec = 0.0;
        }
        else if (inLeg) {
            legs.back() += in.dsPar;
            quietSec += in.dt;
            if (quietSec >= EKF_CALIB_LEG_GAP_SEC) {
                inLeg = false;
            }
        }
    }
    if (travel < 1.0) {
        std::printf("the parallel wheel didn't move\n");
        return false;
    }

    // pair each forward leg with the back leg after it, if a leg is shorter than TUNING_TRACKING_MIN_OUT_IN it's a
    // slide after braking, so leave it out
    std::vector<LegPair> pairs;
    for (const double leg : legs) {
        if (std::abs(leg) < TUNING_TRACKING_MIN_OUT_IN) {
            continue;
        }
        if (leg >= 0.0 || pairs.empty() || pairs.back().back) {
            pairs.emplace_back();
        }
        if (leg >= 0.0) {
            pairs.back().out = leg;
        }
        else {
            pairs.back().back = leg;
        }
    }

    std::printf("tracking_repeat: %zu out and back legs, %.1f in of parallel wheel travel\n", pairs.size(), travel);
    for (std::size_t i = 0; i < pairs.size(); ++i) {
        char outText[32] = "none";
        char backText[32] = "none";
        if (pairs[i].out) {
            std::snprintf(outText, sizeof(outText), "%+.2f in", *pairs[i].out);
        }
        if (pairs[i].back) {
            std::snprintf(backText, sizeof(backText), "%+.2f in", *pairs[i].back);
        }
        std::printf("  leg %zu: out %s, back %s\n", i + 1, outText, backText);
    }

    // floor: the still jitter, at least the encoder's own step over sqrt(12)
    double rms = 0.0;
    for (const double d : still) {
        rms += d * d;
    }
    rms = still.empty() ? 0.0 : std::sqrt(rms / static_cast<double>(still.size()));
    const double quantum = std::isfinite(smallestStep) ? smallestStep / std::sqrt(12.0) : 0.0;
    const double floorIn = std::max(rms, quantum);
    std::printf("\nstill jitter %.2e in over %zu cycles, encoder step %.2e in\n\n", rms, still.size(), smallestStep);
    suggest("ODOM_EKF_TRACKING_SIGMA_FLOOR", floorIn,ODOM_EKF_TRACKING_SIGMA_FLOOR, "in");

    // per inch: needs the measured closure
    if (!closureIn) {
        std::printf("  ODOM_EKF_TRACKING_SIGMA_PER_IN needs --closure-in <signed distance from the start mark (in),"
                    " + if the robot ended ahead of it>\n");
        return true;
    }

    // closure error: where the robot is against where the wheel says it is
    const double error = *closureIn - net;
    std::printf("\n  closure %+.4f in (+ = robot ahead of the start mark), wheel net reading %+.4f in, error %+.4f in\n",
                *closureIn, net, error);

    // solve error^2 = sum (PER_IN |ds| + FLOOR)^2 for PER_IN >= 0, a quadratic a p^2 + b p + c = 0
    const double a = sumSq;
    const double b = 2.0 * floorIn * travel;
    const double c = static_cast<double>(cycles) * floorIn * floorIn - error * error;
    if (c >= 0.0) {
        std::printf("  the floor alone gives a closure sigma of %.4f in over %zu cycles, which covers the error, PER_IN fits as 0\n",
                    std::sqrt(static_cast<double>(cycles)) * floorIn, cycles);
        suggest("ODOM_EKF_TRACKING_SIGMA_PER_IN", 0.0, ODOM_EKF_TRACKING_SIGMA_PER_IN, "");
    }
    else {
        const double perIn = (-b + std::sqrt(b * b - 4.0 * a * c)) / (2.0 * a);
        suggest("ODOM_EKF_TRACKING_SIGMA_PER_IN", perIn, ODOM_EKF_TRACKING_SIGMA_PER_IN, "with the FLOOR above");
    }
    std::printf("  one run is one sample of the closure, repeat it 3 or more times and use the rms of the PER_IN fits\n");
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
            if (in.imeLeftValid && in.imeRightValid) {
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
    if (std::abs(dir[0].turned) + std::abs(dir[1].turned) < TWO_PI) {
        std::printf("the IMU turned less than one full turn\n");
        return false;
    }

    // a line through the origin, nothing if that source never had a reading
    const auto slope = [](double xy, double xx) { return xx > 0.0 ? xy / xx : NAN; };
    std::printf("spin: IMU turned %+.1f deg clockwise and %+.1f deg counterclockwise\n\n", dir[0].turned * DEG_PER_RAD,
                dir[1].turned * DEG_PER_RAD);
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
        if (!c.imeLeftValid || !c.imeRightValid || !vY[i] || !vY[i - 1] || !vY[i + 1]) {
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

    std::printf("ime_slip: %zu cycles, uses TRACK_WIDTH %.3f and PARALLEL_TRACKING_WHEEL_OFFSET %.3f from driveConstants.hpp and odomConstants.hpp, fit spin first\n\n",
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

/**
 * @brief One command from command.csv, reduced to the drive's mean voltage.
 */
struct DriveCommand {
    double t = 0.0; ///< when it was sent, Nano steady_clock (s)
    std::optional<double> volts; ///< mean of the left and right voltages (V), nothing if either side isn't in VOLTAGE mode
};

/**
 * @brief Reads command.csv's drive commands.
 *
 * @param dir Run folder.
 * @return std::vector<DriveCommand> The commands in order, empty if the file is missing or has no rows.
 */
std::vector<DriveCommand> readDriveCommands(const std::string& dir) {
    std::vector<DriveCommand> out;
    std::ifstream file(dir + "/command.csv");
    std::string line;
    // skip the header
    if (!std::getline(file, line)) {
        return out;
    }

    // one list column split on ';'
    const auto numbers = [](const std::string& text) {
        std::vector<double> v;
        std::stringstream in(text);
        for (std::string part; std::getline(in, part, ';');) {
            v.push_back(std::atof(part.c_str()));
        }
        return v;
    };

    const std::size_t left = packets::driveSlot(0);
    const std::size_t right = packets::driveSlot(1);
    while (std::getline(file, line)) {
        // tUs,cmdSeq,modes,values,aux
        std::stringstream row(line);
        std::string tUs, seq, modes, values;
        if (!std::getline(row, tUs, ',') || !std::getline(row, seq, ',') || !std::getline(row, modes, ',') ||
            !std::getline(row, values, ',')) {
            continue;
        }
        const std::vector<double> m = numbers(modes);
        const std::vector<double> v = numbers(values);

        DriveCommand cmd;
        cmd.t = std::atof(tUs.c_str()) * 1e-6;
        // if both sides are voltages keep their mean in volts
        const double voltage = static_cast<double>(packets::GroupMode::VOLTAGE);
        if (m.size() > std::max(left, right) && v.size() > std::max(left, right) && m[left] == voltage &&
            m[right] == voltage) {
            cmd.volts = (v[left] + v[right]) / 2000.0;
        }
        out.push_back(cmd);
    }
    return out;
}

/**
 * @brief Speed of the drive at the motor model's wheel, from the IME positions.
 */
struct DriveSpeed {
    double t = 0.0; ///< sample time, Nano steady_clock (s)
    double w = 0.0; ///< mean of the left and right wheel speeds (rad/s)
};

/**
 * @brief Wheel speeds from the drive IME positions, a centered difference, with single-sample glitches dropped.
 *
 * @param log Run log.
 * @return std::vector<DriveSpeed> Speeds in time order.
 */
std::vector<DriveSpeed> driveSpeeds(const EkfLog& log) {
    const std::size_t left = packets::driveSlot(0);
    const std::size_t right = packets::driveSlot(1);

    // mean wheel position of the two sides (rad)
    std::vector<double> t;
    std::vector<double> pos;
    for (const SerialLink::Sample& s : log.samples) {
        if (!s.positionsKnown || s.imeRad.size() <= std::max(left, right)) {
            continue;
        }
        t.push_back(static_cast<double>(s.tNanoUs) * 1e-6);
        pos.push_back((s.imeRad[left] * driveGearRatio(0) + s.imeRad[right] * driveGearRatio(1)) / 2.0);
    }

    // centered difference over the two neighbouring samples
    std::vector<DriveSpeed> raw;
    for (std::size_t i = 1; i + 1 < t.size(); ++i) {
        const double dt = t[i + 1] - t[i - 1];
        if (dt > 0.0 && dt <= 5.0 * MPC_SAMPLE_PERIOD) {
            raw.push_back(DriveSpeed{t[i], (pos[i + 1] - pos[i - 1]) / dt});
        }
    }

    // if a speed is far from the median of its 5 neighbours drop it
    std::vector<DriveSpeed> out;
    for (std::size_t i = 2; i + 2 < raw.size(); ++i) {
        std::vector<double> near;
        for (std::size_t j = i - 2; j <= i + 2; ++j) {
            near.push_back(raw[j].w);
        }
        std::nth_element(near.begin(), near.begin() + 2, near.end());
        if (std::abs(raw[i].w - near[2]) <= EKF_CALIB_MOTOR_GLITCH_RAD_S) {
            out.push_back(raw[i]);
        }
    }
    return out;
}

/**
 * @brief One motor_step leg and the speeds the fit compares against.
 */
struct MotorLeg {
    std::vector<DriveCommand> cmds; ///< voltage commands from the first nonzero one to the one that ends the leg
    std::vector<DriveSpeed> speeds; ///< speeds from EKF_CALIB_MOTOR_SKIP_SEC after the start to the last voltage command
    double peakVolts = 0.0; ///< largest |voltage| of the leg, with its sign (V)
};

/**
 * @brief Speeds the model gives for a leg with b = 1, the voltage held between commands and delayed by deadSec.
 *
 * Exact for a piecewise constant input: w <- e^(-a h) w + (1 - e^(-a h)) u / a over each stretch of length h.
 * Friction takes frictionVolts off each command's size, a command smaller than that gives 0.
 *
 * @param leg Leg to simulate from rest.
 * @param a Motor time constant (1/s).
 * @param deadSec Delay from sending a command to the motor acting on it (s).
 * @param frictionVolts Voltage the friction cancels while the wheels turn (V).
 * @return std::vector<double> Model speed at each of the leg's speeds.
 */
std::vector<double> simulateLeg(const MotorLeg& leg, double a, double deadSec, double frictionVolts) {
    std::vector<double> out;
    double w = 0.0;
    double u = 0.0;
    double t = leg.cmds.front().t + deadSec;
    std::size_t k = 0;
    for (const DriveSpeed& s : leg.speeds) {
        // apply every command that reached the motor before this speed
        while (k < leg.cmds.size() && leg.cmds[k].t + deadSec <= s.t) {
            const double h = leg.cmds[k].t + deadSec - t;
            const double e = std::exp(-a * h);
            w = e * w + (1.0 - e) * u / a;
            t = leg.cmds[k].t + deadSec;
            const double volts = leg.cmds[k].volts.value_or(0.0);
            u = std::copysign(std::max(std::abs(volts) - frictionVolts, 0.0), volts);
            ++k;
        }
        const double e = std::exp(-a * (s.t - t));
        out.push_back(e * w + (1.0 - e) * u / a);
    }
    return out;
}

/**
 * @brief Fits MPC_MOTOR_A, MPC_MOTOR_B and MPC_MOTOR_FRICTION_V to the motor_step legs, w' = -a w + b (u - f sign(u)),
 * against command.csv.
 *
 * Searches a, the dead time up to EKF_CALIB_MOTOR_DEAD_MAX_SEC and f on a grid, b is the least squares fit for each
 * set. It warns if the dead time or f ends at the edge of its search. The first
 * EKF_CALIB_MOTOR_SKIP_SEC of each leg is left out, the drive's slack makes the wheels jump there first.
 *
 * @param dir Run folder, for command.csv.
 * @param log Run log.
 * @return bool false if command.csv is missing or has no legs.
 */
bool fitMotorStep(const std::string& dir, const EkfLog& log) {
    const std::vector<DriveCommand> cmds = readDriveCommands(dir);
    if (cmds.empty()) {
        std::printf("motor_step: no command.csv in %s, it needs a run from a build that logs commands\n", dir.c_str());
        return false;
    }
    const std::vector<DriveSpeed> speeds = driveSpeeds(log);

    // legs: runs of same-sign voltages, ended by a 0 V or non-voltage command
    std::vector<MotorLeg> legs;
    MotorLeg cur;
    for (const DriveCommand& c : cmds) {
        const bool driving = c.volts && std::abs(*c.volts) > 0.05;
        // if the sign flips end the leg there
        if (driving && !cur.cmds.empty() && *cur.cmds.back().volts * *c.volts < 0.0) {
            legs.push_back(cur);
            cur = MotorLeg{};
        }
        if (driving || !cur.cmds.empty()) {
            cur.cmds.push_back(c);
        }
        if (!driving && !cur.cmds.empty()) {
            legs.push_back(cur);
            cur = MotorLeg{};
        }
    }

    // speeds for each leg, from after the slack to the last voltage command
    std::vector<MotorLeg> fitLegs;
    for (MotorLeg& leg : legs) {
        const double start = leg.cmds.front().t;
        double end = start;
        for (const DriveCommand& c : leg.cmds) {
            if (c.volts) {
                end = c.t;
            }
            if (c.volts && std::abs(*c.volts) > std::abs(leg.peakVolts)) {
                leg.peakVolts = *c.volts;
            }
        }
        if (end - start < EKF_CALIB_MOTOR_MIN_LEG_SEC) {
            continue;
        }
        for (const DriveSpeed& s : speeds) {
            if (s.t >= start + EKF_CALIB_MOTOR_SKIP_SEC && s.t <= end) {
                leg.speeds.push_back(s);
            }
        }
        if (leg.speeds.size() > 10) {
            fitLegs.push_back(leg);
        }
    }
    if (fitLegs.empty()) {
        std::printf("motor_step: no voltage legs in command.csv\n");
        return false;
    }

    // grid over a, the dead time and the friction, b by least squares, keep the smallest squared error
    double bestSse = -1.0;
    double bestA = 0.0;
    double bestB = 0.0;
    double bestDead = 0.0;
    double bestFriction = 0.0;
    for (double friction = 0.0; friction <= EKF_CALIB_MOTOR_FRICTION_MAX_V + 1e-9; friction += 0.05) {
        for (double a = 1.0; a <= 25.0; a += 0.2) {
            for (double dead = 0.0; dead <= EKF_CALIB_MOTOR_DEAD_MAX_SEC + 1e-9; dead += 0.004) {
                double num = 0.0;
                double den = 0.0;
                std::vector<std::vector<double>> sims;
                for (const MotorLeg& leg : fitLegs) {
                    sims.push_back(simulateLeg(leg, a, dead, friction));
                    for (std::size_t i = 0; i < leg.speeds.size(); ++i) {
                        num += sims.back()[i] * leg.speeds[i].w;
                        den += sims.back()[i] * sims.back()[i];
                    }
                }
                if (den <= 0.0) {
                    continue;
                }
                const double b = num / den;
                double sse = 0.0;
                for (std::size_t k = 0; k < fitLegs.size(); ++k) {
                    for (std::size_t i = 0; i < fitLegs[k].speeds.size(); ++i) {
                        const double e = fitLegs[k].speeds[i].w - b * sims[k][i];
                        sse += e * e;
                    }
                }
                if (bestSse < 0.0 || sse < bestSse) {
                    bestSse = sse;
                    bestA = a;
                    bestB = b;
                    bestDead = dead;
                    bestFriction = friction;
                }
            }
        }
    }

    // per leg error at the fit, + if the robot was faster than the model
    std::size_t points = 0;
    std::printf("motor_step: %zu legs\n", fitLegs.size());
    std::printf("   volts   top w   model top w   mean err   rms (rad/s)\n");
    for (const MotorLeg& leg : fitLegs) {
        const std::vector<double> sim = simulateLeg(leg, bestA, bestDead, bestFriction);
        double sum = 0.0;
        double sq = 0.0;
        std::size_t top = 0;
        for (std::size_t i = 0; i < leg.speeds.size(); ++i) {
            const double e = leg.speeds[i].w - bestB * sim[i];
            sum += e;
            sq += e * e;
            if (std::abs(leg.speeds[i].w) > std::abs(leg.speeds[top].w)) {
                top = i;
            }
        }
        const double n = static_cast<double>(leg.speeds.size());
        points += leg.speeds.size();
        std::printf("  %+6.1f  %+7.2f      %+7.2f     %+6.2f     %5.2f\n", leg.peakVolts, leg.speeds[top].w,
                    bestB * sim[top], sum / n, std::sqrt(sq / n));
    }
    // steady speed is b (V - f) / a, the legs stop short of 12 V so the top speed is the model's extrapolation, for MPC_REF_WHEEL_TOP_RAD_S
    std::printf("time constant %.0f ms, %.2f rad/s per V at steady speed, dead time %.0f ms from sending, friction %.2f V, rms %.2f rad/s, "
                "top wheel speed at 12 V %.1f rad/s (extrapolated)\n",
                1000.0 / bestA, bestB / bestA, bestDead * 1000.0, bestFriction, std::sqrt(bestSse / static_cast<double>(points)),
                bestB / bestA * std::max(12.0 - bestFriction, 0.0));
    // if a value is at the edge of its search the real one can be past it
    if (bestDead + 0.004 > EKF_CALIB_MOTOR_DEAD_MAX_SEC) {
        std::printf("warning: dead time is at the EKF_CALIB_MOTOR_DEAD_MAX_SEC edge, raise it and fit again\n");
    }
    if (bestFriction + 0.05 > EKF_CALIB_MOTOR_FRICTION_MAX_V) {
        std::printf("warning: friction is at the EKF_CALIB_MOTOR_FRICTION_MAX_V edge, raise it and fit again\n");
    }
    suggest("MPC_MOTOR_A", bestA, MPC_MOTOR_A, "1/s");
    suggest("MPC_MOTOR_B", bestB, MPC_MOTOR_B, "rad/s^2 per V");
    suggest("MPC_MOTOR_FRICTION_V", bestFriction, MPC_MOTOR_FRICTION_V, "V");
    return true;
}

/**
 * @brief Natural-order comparison so numeric suffixes (e.g. _10 vs _2) sort numerically.
 *
 * @param a First run folder path.
 * @param b Second run folder path.
 * @return bool true if a's folder name sorts before b's (newest first).
 */
bool newerRunPath(const std::string& a, const std::string& b) {
    const std::string fa = std::filesystem::path(a).filename().string();
    const std::string fb = std::filesystem::path(b).filename().string();
    std::size_t ia = 0;
    std::size_t ib = 0;
    while (ia < fa.size() && ib < fb.size()) {
        const bool da = std::isdigit(static_cast<unsigned char>(fa[ia])) != 0;
        const bool db = std::isdigit(static_cast<unsigned char>(fb[ib])) != 0;
        if (da && db) {
            std::size_t ja = ia;
            std::size_t jb = ib;
            while (ja < fa.size() && std::isdigit(static_cast<unsigned char>(fa[ja]))) {
                ++ja;
            }
            while (jb < fb.size() && std::isdigit(static_cast<unsigned char>(fb[jb]))) {
                ++jb;
            }
            const std::size_t la = ja - ia;
            const std::size_t lb = jb - ib;
            if (la != lb) {
                return la > lb;
            }
            const int cmp = fa.compare(ia, la, fb, ib, lb);
            if (cmp != 0) {
                return cmp > 0;
            }
            ia = ja;
            ib = jb;
        }
        else {
            if (fa[ia] != fb[ib]) {
                return fa[ia] > fb[ib];
            }
            ++ia;
            ++ib;
        }
    }
    return fa.size() > fb.size();
}

/**
 * @brief Run folders under root, newest first, the run names sort by their date and time.
 *
 * @param root Folder the runs are in, normally EKF_LOG_ROOT.
 * @return std::vector<std::string> Their paths, empty if root has no ekf_ folders.
 */
std::vector<std::string> runsNewestFirst(const std::string& root) {
    std::error_code ec;
    std::vector<std::string> runs;
    for (const std::filesystem::directory_entry& entry : std::filesystem::directory_iterator(root, ec)) {
        if (entry.is_directory(ec) && entry.path().filename().string().rfind("ekf_", 0) == 0) {
            runs.push_back(entry.path().string());
        }
    }
    std::sort(runs.begin(), runs.end(), newerRunPath);
    return runs;
}

/**
 * @brief Whether the brain had a routine armed during any sample of a run, from the tuningId column of sample.csv only.
 *
 * @param dir Run folder.
 * @param id TuningId of the routine.
 * @return bool true if a row of sample.csv has that tuningId, false if it has none or no tuningId column.
 */
bool hasRoutine(const std::string& dir, uint8_t id) {
    std::ifstream file(dir + "/sample.csv");
    std::string line;
    if (!std::getline(file, line)) {
        return false;
    }

    // index of the tuningId column in the header
    int column = -1;
    int index = 0;
    std::stringstream header(line);
    for (std::string name; std::getline(header, name, ',');) {
        if (name == "tuningId") {
            column = index;
        }
        ++index;
    }
    if (column < 0) {
        return false;
    }

    // if any row has the id in that column return true
    const std::string wanted = std::to_string(id);
    while (std::getline(file, line)) {
        std::stringstream row(line);
        std::string cell;
        for (int i = 0; i <= column && std::getline(row, cell, ','); ++i) {
        }
        if (cell == wanted) {
            return true;
        }
    }
    return false;
}

/**
 * @brief One auton run's body speeds from main.csv, for the slip fit.
 */
struct SlipRun {
    std::string name; ///< run folder name and run number in it
    double dt = 0.0; ///< main.csv row step (s)
    std::vector<double> fwd; ///< forward speed (in/s), nan in the first and last EKF_CALIB_SLIP_DERIV_HALF rows
    std::vector<double> right; ///< sideways speed, right positive (in/s)
    std::vector<double> omega; ///< turn rate, clockwise positive like Pose::theta (rad/s)
};

/**
 * @brief Slope of a least squares line over 2 * EKF_CALIB_SLIP_DERIV_HALF + 1 rows at each row.
 *
 * @param q Samples at a fixed step.
 * @param dt Step (s).
 * @return std::vector<double> Derivative, nan in the first and last EKF_CALIB_SLIP_DERIV_HALF rows.
 */
std::vector<double> slopes(const std::vector<double>& q, double dt) {
    const int h = EKF_CALIB_SLIP_DERIV_HALF;
    double norm = 0.0;
    for (int k = -h; k <= h; ++k) {
        norm += static_cast<double>(k * k);
    }
    std::vector<double> d(q.size(), std::nan(""));
    for (std::size_t i = h; i + h < q.size(); ++i) {
        double sum = 0.0;
        for (int k = -h; k <= h; ++k) {
            sum += static_cast<double>(k) * q[i + k];
        }
        d[i] = sum / (norm * dt);
    }
    return d;
}

/**
 * @brief Splits a log's main.csv into runs at time gaps and pose resets and takes each run's body speeds.
 *
 * @param name Run folder name, for printing.
 * @param log Run log.
 * @return std::vector<SlipRun> Runs of at least 10 * EKF_CALIB_SLIP_DERIV_HALF rows.
 */
std::vector<SlipRun> slipRuns(const std::string& name, const EkfLog& log) {
    std::vector<SlipRun> out;
    const std::vector<StampedPose>& m = log.main;
    std::size_t start = 0;
    for (std::size_t i = 1; i <= m.size(); ++i) {
        // a run ends at the last row, a time gap or a pose jump
        const bool cut = i == m.size() || static_cast<double>(m[i].tUs - m[i - 1].tUs) * 1e-6 > EKF_CALIB_SLIP_GAP_SEC ||
                         std::abs(m[i].pose.x - m[i - 1].pose.x) > EKF_CALIB_SLIP_RESET_IN ||
                         std::abs(m[i].pose.y - m[i - 1].pose.y) > EKF_CALIB_SLIP_RESET_IN;
        if (!cut) {
            continue;
        }
        const std::size_t n = i - start;
        if (n >= static_cast<std::size_t>(10 * EKF_CALIB_SLIP_DERIV_HALF)) {
            std::vector<double> steps;
            std::vector<double> x;
            std::vector<double> y;
            std::vector<double> theta;
            for (std::size_t j = start; j < i; ++j) {
                x.push_back(m[j].pose.x);
                y.push_back(m[j].pose.y);
                // unwrapped heading so the slope doesn't jump at +-pi
                const double raw = m[j].pose.theta;
                theta.push_back(theta.empty() ? raw : theta.back() + utils::wrapAngle(raw - m[j - 1].pose.theta));
                if (j > start) {
                    steps.push_back(static_cast<double>(m[j].tUs - m[j - 1].tUs) * 1e-6);
                }
            }
            SlipRun run;
            run.name = name + " run " + std::to_string(out.size());
            run.dt = percentile(steps, 0.5);
            if (run.dt <= 0.0) {
                start = i;
                continue;
            }
            const std::vector<double> vx = slopes(x, run.dt);
            const std::vector<double> vy = slopes(y, run.dt);
            run.omega = slopes(theta, run.dt);
            // field speeds into the robot's frame, heading 0 along +y and clockwise positive
            for (std::size_t j = 0; j < n; ++j) {
                const double s = std::sin(theta[j]);
                const double c = std::cos(theta[j]);
                run.fwd.push_back(vx[j] * s + vy[j] * c);
                run.right.push_back(vx[j] * c - vy[j] * s);
            }
            out.push_back(std::move(run));
        }
        start = i;
    }
    return out;
}

/**
 * @brief Turning rows at speed in a run, forward or backward.
 *
 * @param run Run to count.
 * @param direction 1 for forward, -1 for backward.
 * @return int Rows faster than EKF_CALIB_SLIP_MIN_SPEED that turn faster than EKF_CALIB_SLIP_MIN_TURN.
 */
int turningRows(const SlipRun& run, int direction) {
    int count = 0;
    for (std::size_t i = 0; i < run.fwd.size(); ++i) {
        if (direction * run.fwd[i] > EKF_CALIB_SLIP_MIN_SPEED && std::abs(run.omega[i]) > EKF_CALIB_SLIP_MIN_TURN) {
            ++count;
        }
    }
    return count;
}

/**
 * @brief First order lag of u with time constant tau, the same step as the MPC's slideStep end value.
 *
 * @param u Input at a fixed step.
 * @param tau Time constant (s), 0 returns u.
 * @param dt Step (s).
 * @return std::vector<double> Lagged u.
 */
std::vector<double> lagged(const std::vector<double>& u, double tau, double dt) {
    if (tau <= 0.0 || u.empty()) {
        return u;
    }
    const double a = std::exp(-dt / tau);
    std::vector<double> y(u.size());
    y[0] = u[0];
    for (std::size_t i = 1; i < u.size(); ++i) {
        y[i] = a * y[i - 1] + (1.0 - a) * u[i];
    }
    return y;
}

/**
 * @brief Slips for one direction at one lag, fit by least squares over the runs.
 */
struct SlipFit {
    Eigen::VectorXd coef; ///< right slip, left slip, then right and left slip rate if they were fit (s, s per rad/s)
    double rms = 0.0; ///< rms of the sideways speed left over (in/s)
    std::size_t rows = 0; ///< rows in the fit
};

/**
 * @brief Fits the MPC's slide model to the sideways speed for one direction at one lag.
 *
 * The slide (right positive) is -slip * forward speed * turn rate (clockwise positive), lagged by tau, the MPC's
 * slideTarget() in this frame, so a positive slip slides outward and the fitted slips go into mpcConstants.hpp as
 * printed. The slip is the right one if the robot turns clockwise and the left one if counterclockwise, like
 * MPC::slipFor. With rate each slip also grows by its slip rate * |turn rate|.
 *
 * @param runs Runs to fit.
 * @param direction 1 for forward, -1 for backward.
 * @param tau Slide lag (s).
 * @param rate If true also fit the slip rates.
 * @return std::optional<SlipFit> The fit, nothing if it has under 10 rows.
 */
std::optional<SlipFit> fitSlipAt(const std::vector<const SlipRun*>& runs, int direction, double tau, bool rate) {
    const int cols = rate ? 4 : 2;
    std::vector<std::vector<double>> xs;
    std::vector<double> ys;
    for (const SlipRun* run : runs) {
        // the model's columns over the whole run, a turn's side picks the column
        const std::size_t n = run->fwd.size();
        std::vector<std::vector<double>> c(cols, std::vector<double>(n, 0.0));
        for (std::size_t i = 0; i < n; ++i) {
            if (!std::isfinite(run->fwd[i]) || !std::isfinite(run->omega[i])) {
                continue;
            }
            // minus: the MPC's slide is -slip * vx * w left positive with w counterclockwise, which is
            // -slip * fwd * omega right positive with omega clockwise
            const double u = -run->fwd[i] * run->omega[i];
            const int side = run->omega[i] > 0.0 ? 0 : 1;
            c[side][i] = u;
            if (rate) {
                c[2 + side][i] = u * std::abs(run->omega[i]);
            }
        }
        for (std::vector<double>& col : c) {
            col = lagged(col, tau, run->dt);
        }

        // rows at speed in this direction
        for (std::size_t i = 0; i < n; ++i) {
            if (direction * run->fwd[i] > EKF_CALIB_SLIP_MIN_SPEED && std::isfinite(run->right[i])) {
                std::vector<double> row(cols);
                for (int k = 0; k < cols; ++k) {
                    row[k] = c[k][i];
                }
                xs.push_back(std::move(row));
                ys.push_back(run->right[i]);
            }
        }
    }
    if (ys.size() < 10) {
        return std::nullopt;
    }

    Eigen::MatrixXd a(static_cast<Eigen::Index>(ys.size()), cols);
    Eigen::VectorXd b(static_cast<Eigen::Index>(ys.size()));
    for (std::size_t i = 0; i < ys.size(); ++i) {
        for (int k = 0; k < cols; ++k) {
            a(static_cast<Eigen::Index>(i), k) = xs[i][k];
        }
        b(static_cast<Eigen::Index>(i)) = ys[i];
    }
    SlipFit fit;
    fit.coef = a.colPivHouseholderQr().solve(b);
    fit.rms = std::sqrt((b - a * fit.coef).squaredNorm() / static_cast<double>(ys.size()));
    fit.rows = ys.size();
    return fit;
}

/**
 * @brief Fits MPC_SLIP_* and MPC_SLIDE_LAG_*_S, forward and backward on their own, from auton runs with turns.
 *
 * Takes forward speed, sideways speed and turn rate from main.csv's pose. Each direction is fit at every lag from 0
 * to EKF_CALIB_SLIP_MAX_LAG_S and the lag with the lowest rms is printed with its slips, plus each run's slips at that
 * lag to show the spread.
 *
 * @param dirs Run folders, the newest EKF_CALIB_SLIP_RUNS with turns at speed under EKF_LOG_ROOT if empty.
 * @param rate If true also fit MPC_SLIP_RATE_*.
 * @return bool false if no run has turns at speed.
 */
bool fitSlip(std::vector<std::string> dirs, bool rate) {
    std::vector<SlipRun> runs;
    const bool search = dirs.empty();
    if (search) {
        dirs = runsNewestFirst(EKF_LOG_ROOT);
    }
    int folders = 0;
    for (const std::string& dir : dirs) {
        if (search && folders >= EKF_CALIB_SLIP_RUNS) {
            break;
        }
        const std::optional<EkfLog> log = readEkfLog(dir);
        if (!log) {
            std::printf("skipped %s, not an EKF log\n", dir.c_str());
            continue;
        }
        // if searching keep only runs that turn at speed
        bool used = false;
        for (SlipRun& run : slipRuns(std::filesystem::path(dir).filename().string(), *log)) {
            if (turningRows(run, 1) + turningRows(run, -1) >= EKF_CALIB_SLIP_MIN_ROWS) {
                runs.push_back(std::move(run));
                used = true;
            }
        }
        if (used) {
            std::printf("log %s\n", dir.c_str());
            ++folders;
        }
        else if (!search) {
            std::printf("skipped %s, under %d turning rows faster than %.0f in/s\n", dir.c_str(),
                        EKF_CALIB_SLIP_MIN_ROWS, EKF_CALIB_SLIP_MIN_SPEED);
        }
    }
    if (runs.empty()) {
        std::printf("slip: no runs with turns at speed, drive the tight S and its mirror\n");
        return false;
    }
    std::printf("slip: %zu runs from %d folders\n", runs.size(), folders);

    for (const int direction : {1, -1}) {
        const bool fwd = direction > 0;
        std::vector<const SlipRun*> used;
        for (const SlipRun& run : runs) {
            used.push_back(&run);
        }

        // every lag on the grid, keep the lowest rms
        std::vector<std::pair<double, SlipFit>> grid;
        for (int k = 0; k * 0.01 <= EKF_CALIB_SLIP_MAX_LAG_S + 1e-9; ++k) {
            if (const std::optional<SlipFit> f = fitSlipAt(used, direction, k * 0.01, rate)) {
                grid.emplace_back(k * 0.01, *f);
            }
        }
        if (grid.empty()) {
            std::printf("\n%s: no rows faster than %.0f in/s\n", fwd ? "forward" : "backward", EKF_CALIB_SLIP_MIN_SPEED);
            continue;
        }
        const auto best = std::min_element(grid.begin(), grid.end(),
                                           [](const auto& a, const auto& b) { return a.second.rms < b.second.rms; });
        const double tau = best->first;
        const SlipFit& fit = best->second;
        std::printf("\n%s: %zu rows, rms %.3f in/s with no lag, %.3f at lag %.2f s\n", fwd ? "forward" : "backward",
                    fit.rows, grid.front().second.rms, fit.rms, tau);
        std::printf("  %8s %7s %7s %7s\n", "lag (s)", "rms", "right", "left");
        const std::size_t stride = std::max<std::size_t>(1, grid.size() / 6);
        for (std::size_t i = 0; i < grid.size(); i += stride) {
            std::printf("  %8.2f %7.3f %+7.3f %+7.3f\n", grid[i].first, grid[i].second.rms, grid[i].second.coef(0),
                        grid[i].second.coef(1));
        }

        // each run on its own at the best lag
        std::vector<double> rights;
        std::vector<double> lefts;
        for (const SlipRun* run : used) {
            const std::optional<SlipFit> f = fitSlipAt({run}, direction, tau, rate);
            if (f && f->rows > 50) {
                rights.push_back(f->coef(0));
                lefts.push_back(f->coef(1));
            }
        }
        if (rights.size() > 1) {
            const auto spread = [](const std::vector<double>& v) {
                double mean = 0.0;
                for (const double x : v) {
                    mean += x;
                }
                mean /= static_cast<double>(v.size());
                double var = 0.0;
                for (const double x : v) {
                    var += (x - mean) * (x - mean);
                }
                return std::make_pair(mean, std::sqrt(var / static_cast<double>(v.size())));
            };
            const auto [rMean, rSd] = spread(rights);
            const auto [lMean, lSd] = spread(lefts);
            std::printf("  per run at lag %.2f: right %.3f +- %.3f, left %.3f +- %.3f (%zu runs)\n", tau, rMean, rSd,
                        lMean, lSd, rights.size());
        }

        if (fwd) {
            suggest("MPC_SLIP_FORWARD_LEFT", fit.coef(1), MPC_SLIP_FORWARD_LEFT, "s");
            suggest("MPC_SLIP_FORWARD_RIGHT", fit.coef(0), MPC_SLIP_FORWARD_RIGHT, "s");
            if (rate) {
                suggest("MPC_SLIP_RATE_FORWARD_LEFT", fit.coef(3), MPC_SLIP_RATE_FORWARD_LEFT, "s per rad/s");
                suggest("MPC_SLIP_RATE_FORWARD_RIGHT", fit.coef(2), MPC_SLIP_RATE_FORWARD_RIGHT, "s per rad/s");
            }
            suggest("MPC_SLIDE_LAG_FORWARD_S", tau, MPC_SLIDE_LAG_FORWARD_S, "s");
        }
        else {
            suggest("MPC_SLIP_REVERSE_LEFT", fit.coef(1), MPC_SLIP_REVERSE_LEFT, "s");
            suggest("MPC_SLIP_REVERSE_RIGHT", fit.coef(0), MPC_SLIP_REVERSE_RIGHT, "s");
            if (rate) {
                suggest("MPC_SLIP_RATE_REVERSE_LEFT", fit.coef(3), MPC_SLIP_RATE_REVERSE_LEFT, "s per rad/s");
                suggest("MPC_SLIP_RATE_REVERSE_RIGHT", fit.coef(2), MPC_SLIP_RATE_REVERSE_RIGHT, "s per rad/s");
            }
            suggest("MPC_SLIDE_LAG_REVERSE_S", tau, MPC_SLIDE_LAG_REVERSE_S, "s");
        }
    }
    return true;
}

}

int main(int argc, char** argv) {
    // need the routine
    if (argc < 2) {
        std::fprintf(stderr,
                     "usage: %s <imu_still|tracking_repeat|spin|ime_slip|latency|motor_step> [logDir] [closure in]\n"
                     "       %s slip [--rate] [logDir ...]\n"
                     "  logDir      run folder, the newest one under %s if left out\n"
                     "  closure in  tracking_repeat only, the robot's signed distance from its start mark along the\n"
                     "              drive direction (in), + if it ended ahead of the mark (forward), - if behind,\n"
                     "              also taken as --closure-in <in>\n"
                     "  slip        MPC_SLIP_* and MPC_SLIDE_LAG_*_S from auton runs with turns, the newest %d\n"
                     "              if no folders are given, --rate also fits MPC_SLIP_RATE_*\n",
                     argv[0], argv[0], EKF_LOG_ROOT, EKF_CALIB_SLIP_RUNS);
        return 2;
    }

    const char* routine = argv[1];

    // slip fits several auton runs at once, every other argument is a run folder
    if (std::strcmp(routine, "slip") == 0) {
        std::vector<std::string> dirs;
        bool rate = false;
        for (int i = 2; i < argc; ++i) {
            if (std::strcmp(argv[i], "--rate") == 0) {
                rate = true;
            }
            else {
                dirs.emplace_back(argv[i]);
            }
        }
        return fitSlip(dirs, rate) ? 0 : 1;
    }

    // a number is tracking_repeat's signed distance from the start mark (+ ahead), anything else is the log folder
    std::optional<double> closureIn;
    std::string logDir;
    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "--closure-in") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "missing value for --closure-in\n");
                return 2;
            }
            const char* arg = argv[++i];
            char* end = nullptr;
            const double value = std::strtod(arg, &end);
            if (end == arg || *end != '\0' || !std::isfinite(value)) {
                std::fprintf(stderr, "invalid --closure-in value: %s\n", arg);
                return 2;
            }
            closureIn = value;
            continue;
        }
        char* end = nullptr;
        const double value = std::strtod(argv[i], &end);
        if (end != argv[i] && *end == '\0' && std::isfinite(value)) {
            closureIn = value;
        }
        else {
            logDir = argv[i];
        }
    }

    // TuningId of the routine, nothing if the name isn't one
    std::optional<uint8_t> routineId;
    for (uint8_t id = 0; id < static_cast<uint8_t>(TuningId::COUNT); ++id) {
        if (std::strcmp(routine, tuningName(id)) == 0) {
            routineId = id;
        }
    }

    std::optional<EkfLog> log;
    if (logDir.empty()) {
        // if no folder was given use the newest of the last EKF_CALIB_SEARCH_RUNS runs that had the routine armed
        const std::vector<std::string> runs = runsNewestFirst(EKF_LOG_ROOT);
        if (runs.empty()) {
            std::fprintf(stderr, "no run folders under %s, run it from jetson-nano or give the folder\n", EKF_LOG_ROOT);
            return 1;
        }
        const std::size_t searched = std::min(runs.size(), static_cast<std::size_t>(EKF_CALIB_SEARCH_RUNS));
        for (std::size_t i = 0; i < searched; ++i) {
            if (routineId && hasRoutine(runs[i], *routineId)) {
                logDir = runs[i];
                log = readEkfLog(logDir);
                break;
            }
        }
        if (!log) {
            std::fprintf(stderr, "none of the last %zu runs under %s has %s armed, was MPCController running (tune run) "
                         "during it? an older run can be given as the folder\n", searched, EKF_LOG_ROOT, routine);
            return 1;
        }
    }
    else {
        // if the folder isn't an EKF log say which and return 1
        log = readEkfLog(logDir);
        if (!log) {
            std::fprintf(stderr, "couldn't read an EKF log from %s\n", logDir.c_str());
            return 1;
        }
        if (routineId && !hasRoutine(logDir, *routineId)) {
            std::printf("warning: %s doesn't have %s armed in any sample\n", logDir.c_str(), routine);
        }
    }
    std::printf("log %s\n", logDir.c_str());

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
    else if (std::strcmp(routine, "motor_step") == 0) {
        fitted = fitMotorStep(logDir, *log);
    }
    else {
        std::fprintf(stderr, "unknown routine %s\n", routine);
        return 2;
    }

    return fitted ? 0 : 1;
}
