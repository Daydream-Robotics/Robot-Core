// latency and replay: LiDAR runs recorded while MPCController logged odom_ekf_ on the same Nano clock

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "benchCommon.hpp"
#include "benchOdom.hpp"
#include "config/constants.h"
#include "icpBench.hpp"
#include "localization/ekf/ekfInterface.hpp"
#include "localization/ekf/se2.hpp"
#include "mapping/dynamicLayer.hpp"
#include "perception/lidar/lidarPipeline.hpp"
#include "perception/lidar/poseBuffer.hpp"
#include "utils/mathHelpers.hpp"

namespace {

/**
 * @brief Reads the --ekf-log folder.
 *
 * @param opts Command line.
 * @return std::optional<OdomLog> Nothing if the flag or odom.csv is missing.
 */
std::optional<OdomLog> ekfLog(const Options& opts) {
    if (!opts.has("ekf-log")) {
        std::fprintf(stderr, "pass --ekf-log <EKF log folder> recorded alongside the runs\n");
        return std::nullopt;
    }
    return readOdomLog(opts.text("ekf-log", ""));
}

/**
 * @brief One sweep as LidarTransform gives it: self-filtered, in the robot frame, stamps moved back by the latency
 * like LidarDriver does with LidarConfig::latencyUs.
 *
 * @param bench Mount, self-filter and range limits.
 * @param run The run the sweep is from.
 * @param sweep Recorded sweep.
 * @param latencyUs Subtracted from every stamp (us).
 * @return RobotScan The scan, its sensorId from the run's sensor key (A if the key isn't a sensor).
 */
RobotScan robotScanOf(const IcpBench& bench, const Run& run, const SweepRecord& sweep, int64_t latencyUs) {
    RobotScan scan;
    scan.sensorId = run.sensor() == 1 ? LidarSensor::B : LidarSensor::A;
    scan.tStartUs = static_cast<uint64_t>(static_cast<int64_t>(sweep.tStartUs) - latencyUs);
    scan.tEndUs = static_cast<uint64_t>(static_cast<int64_t>(sweep.tEndUs) - latencyUs);
    for (const BenchPoint& p : sweep.points) {
        if (bench.inRange(p) && !bench.selfHit(run, p)) {
            const Eigen::Vector2d r = robotPoint(bench.mountFor(run), p);
            scan.points.push_back({r.x(), r.y(), static_cast<uint64_t>(static_cast<int64_t>(p.stampUs) - latencyUs)});
        }
    }
    return scan;
}

/**
 * @brief Deskews a scan to its end time with odometry from the log, the math of ScanMerger::deskewScan(), then
 * voxels it like the pipeline.
 *
 * @param scan Robot-frame scan.
 * @param log EKF log.
 * @param shiftUs Odometry is read at each stamp minus this (us).
 * @return std::vector<Eigen::Vector2d> ICP cloud, points without odometry left out.
 */
std::vector<Eigen::Vector2d> deskewedCloud(const RobotScan& scan, const OdomLog& log, int64_t shiftUs) {
    std::vector<Eigen::Vector2d> out;
    const std::optional<Pose> end = odomAt(log, static_cast<int64_t>(scan.tEndUs) - shiftUs);
    for (const RobotPoint& p : scan.points) {
        const std::optional<Pose> at = odomAt(log, static_cast<int64_t>(p.stampUs) - shiftUs);
        if (end && at) {
            const Pose rel = se2::between(*end, *at);
            out.emplace_back(rel.x + std::cos(rel.theta) * p.xIn + std::sin(rel.theta) * p.yIn,
                             rel.y - std::sin(rel.theta) * p.xIn + std::cos(rel.theta) * p.yIn);
        }
    }
    return icpCloud(out, LIDAR_VOXEL_IN, LIDAR_VOXEL_ALPHA, LIDAR_VOXEL_BETA);
}

/**
 * @brief Reads "x,y,deg" into a pose.
 *
 * @param text The flag's value.
 * @return std::optional<Pose> Nothing if it isn't three numbers.
 */
std::optional<Pose> parsePose(const std::string& text) {
    double v[3] = {};
    if (std::sscanf(text.c_str(), "%lf,%lf,%lf", &v[0], &v[1], &v[2]) != 3) {
        return std::nullopt;
    }
    return Pose{v[0], v[1], utils::wrapAngle(toRad(v[2]))};
}

}

int cmdLatency(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    const std::optional<OdomLog> log = runs ? ekfLog(opts) : std::nullopt;
    if (!log) {
        return 1;
    }
    IcpBench bench(opts);
    const int rangeMs = static_cast<int>(opts.number("range-ms", 100.0));
    const int stepMs = std::max(1, static_cast<int>(opts.number("step-ms", 5.0)));
    const double tau = opts.number("tau", LIDAR_TAU_MIN);
    if (rangeMs < 0) {
        std::fprintf(stderr, "--range-ms can't be negative\n");
        return 2;
    }

    // the latency the recorder already took out of the stamps, the shift found here is on top of it. runs recorded
    // before the recorder wrote latency_us had 0
    const double recordedUs = runs->front().meta.number("latency_us").value_or(0.0);
    for (const Run& run : *runs) {
        if (run.meta.number("latency_us").value_or(0.0) != recordedUs) {
            std::fprintf(stderr, "the runs were recorded with different latency_us, give runs with one value\n");
            return 2;
        }
    }

    // sweeps that fit at no shift, each tracked from the last fit moved by odometry
    struct Fit {
        const Icp* icp; ///< the run's ICP
        RobotScan scan; ///< the sweep
        Pose pose; ///< ICP pose at no shift
    };
    std::vector<Fit> fits;
    for (const Run& run : *runs) {
        if (!isRobotPose(run) || !truthPose(run) || run.sweeps.empty()) {
            std::printf("%s: needs robot_pose=1 and the taped robot pose it starts at, skipped\n", run.name().c_str());
            continue;
        }
        const Icp* icp = bench.icpFor(run);
        if (!icp) {
            return 1;
        }
        Pose last = *truthPose(run);
        std::optional<Pose> lastOdom = odomAt(*log, static_cast<int64_t>(run.sweeps.front().tEndUs));
        for (const SweepRecord& sweep : run.sweeps) {
            const std::optional<Pose> odom = odomAt(*log, static_cast<int64_t>(sweep.tEndUs));
            if (!odom || !lastOdom) {
                continue;
            }
            RobotScan scan = robotScanOf(bench, run, sweep, 0);
            const Pose guess = se2::compose(last, se2::between(*lastOdom, *odom));
            const IcpResult r = settledFit(*icp, deskewedCloud(scan, *log, 0), guess, tau);
            if (r.converged && r.staticCorrespondences >= LIDAR_GATE_MIN_STATIC &&
                std::abs(utils::wrapAngle(r.pose.theta - guess.theta)) < toRad(10.0)) {
                fits.push_back({icp, std::move(scan), r.pose});
                last = r.pose;
                lastOdom = odom;
            }
        }
    }
    std::printf("%zu sweeps fit at no shift\n", fits.size());
    if (fits.size() < 20) {
        std::fprintf(stderr, "too few sweeps fit, check the taped start pose, the mount and that the runs are inside the "
                             "EKF log\n");
        return 1;
    }

    // for each shift: rms of ICP heading minus odometry heading, less one offset for the whole log
    std::printf("\nlatency is subtracted from the LiDAR stamps, like LidarConfig::latencyUs\n%8s %10s %6s\n", "ms", "rms deg",
                "n");
    std::vector<double> shifts;
    std::vector<double> rms;
    for (int ms = -rangeMs; ms <= rangeMs; ms += stepMs) {
        const int64_t shiftUs = static_cast<int64_t>(ms) * 1000;
        std::vector<double> diffs;
        double sumS = 0.0;
        double sumC = 0.0;
        for (const Fit& f : fits) {
            const std::optional<Pose> odom = odomAt(*log, static_cast<int64_t>(f.scan.tEndUs) - shiftUs);
            if (odom) {
                const IcpResult r = f.icp->align(deskewedCloud(f.scan, *log, shiftUs), f.pose, tau, tau / 3.0);
                diffs.push_back(utils::wrapAngle(r.pose.theta - odom->theta));
                sumS += std::sin(diffs.back());
                sumC += std::cos(diffs.back());
            }
        }
        double sumSq = 0.0;
        for (const double d : diffs) {
            sumSq += std::pow(utils::wrapAngle(d - std::atan2(sumS, sumC)), 2);
        }
        shifts.push_back(ms);
        rms.push_back(std::sqrt(sumSq / std::max<std::size_t>(1, diffs.size())));
        std::printf("%+8d %10.3f %6zu\n", ms, toDeg(rms.back()), diffs.size());
    }

    // smallest rms, refined with a parabola through it and its neighbors
    const std::size_t best = static_cast<std::size_t>(std::min_element(rms.begin(), rms.end()) - rms.begin());
    double bestMs = shifts[best];
    if (best > 0 && best + 1 < shifts.size() && rms[best - 1] - 2.0 * rms[best] + rms[best + 1] > 0.0) {
        bestMs += 0.5 * stepMs * (rms[best - 1] - rms[best + 1]) / (rms[best - 1] - 2.0 * rms[best] + rms[best + 1]);
    }
    std::printf("\nbest %.1f ms, rms %.3f deg\n", bestMs, toDeg(rms[best]));
    if (best == 0 || best + 1 == shifts.size()) {
        std::printf("WARNING: the best shift is at the edge, widen --range-ms\n");
    }
    if (std::min(rms.front(), rms.back()) < 2.0 * rms[best]) {
        std::printf("WARNING: the rms barely changes with the shift, spin faster and both ways\n");
    }

    // the stamps were already moved back by recordedUs, so the latency is that plus the best shift
    const double latencyUs = recordedUs + bestMs * 1000.0;
    std::printf("\nconstants:\n");
    if (latencyUs >= 0.0) {
        std::printf("  %-34s now %-10.0f  data says %-10.0f  %s\n", "LidarConfig::latencyUs", recordedUs, latencyUs,
                    "LiDAR stamps are this late against odometry (us), \"now\" is what the runs were recorded with");
    }
    else {
        std::printf("  %-34s the LiDAR stamps are %.1f ms early against odometry and latencyUs can't go below 0. "
                    "odometry's stamps are late by that much, give it to the EKF team\n",
                    "LidarConfig::latencyUs", -latencyUs / 1000.0);
    }
    return 0;
}

namespace {

/**
 * @brief Stands in for main_ekf_ in a replay: odom_ekf_ from the log moved by a correction that each LiDAR
 * measurement pulls toward itself by a fixed gain. Not FullEkf, a check on the LiDAR side only.
 */
class ReplayEkf : public EkfInterface {
public:
    /**
     * @brief Sets up the stand-in.
     *
     * @param log EKF log. Must outlive this object.
     * @param gain Share of each measurement's difference from main_ekf_ taken, 0 for none, 1 for all.
     */
    ReplayEkf(const OdomLog& log, double gain) : m_log(log), m_gain(gain) {}

    /**
     * @brief Does nothing, the replay pushes odometry into the pose buffer itself.
     */
    void onOdomPose(PoseCallback) override {}

    /**
     * @brief main_ekf_'s pose at a time up to now.
     *
     * @param tUs Query time (us).
     * @return std::optional<StampedPose> Nothing past now or outside the log.
     */
    std::optional<StampedPose> mainPoseAt(int64_t tUs) const override {
        const std::optional<Pose> odom = odomAt(m_log, tUs);
        if (tUs > m_nowUs || !odom) {
            return std::nullopt;
        }
        StampedPose out;
        out.tUs = tUs;
        out.pose = se2::compose(m_correction, *odom);
        return out;
    }

    /**
     * @brief main_ekf_'s pose now.
     *
     * @return StampedPose The pose, odometry's last row moved by the correction if now is outside the log.
     */
    StampedPose mainPoseLatest() const override {
        StampedPose out;
        out.tUs = m_nowUs;
        out.pose = se2::compose(m_correction, odomAt(m_log, m_nowUs).value_or(m_log.poses.back()));
        return out;
    }

    /**
     * @brief Moves main_ekf_ at the measurement's time the gain's share of the way to it.
     *
     * @param m The measurement.
     */
    void submitLidarMeasurement(const LidarMeasurement& m) override {
        const std::optional<Pose> odom = odomAt(m_log, m.tUs);
        if (odom) {
            const Pose main = se2::compose(m_correction, *odom);
            const Pose moved{main.x + m_gain * (m.pose.x - main.x), main.y + m_gain * (m.pose.y - main.y),
                             main.theta + m_gain * utils::wrapAngle(m.pose.theta - main.theta)};
            m_correction = se2::compose(moved, se2::inverse(*odom));
        }
    }

    /**
     * @brief Subscribes to pose resets.
     *
     * @param cb Called with each reset.
     */
    void onPoseReset(PoseCallback cb) override {
        m_resetCallbacks.push_back(std::move(cb));
    }

    /**
     * @brief Moves the clock to the pose's time, sets main_ekf_ there and tells the subscribers.
     *
     * @param pose The new pose and its time.
     * @return bool false if the log has no odometry at that time.
     */
    bool reset(const StampedPose& pose) {
        const std::optional<Pose> odom = odomAt(m_log, pose.tUs);
        if (!odom) {
            return false;
        }
        m_nowUs = pose.tUs;
        m_correction = se2::compose(pose.pose, se2::inverse(*odom));
        for (const PoseCallback& cb : m_resetCallbacks) {
            cb(pose);
        }
        return true;
    }

    int64_t m_nowUs = 0; ///< the replay's clock (us)

private:
    const OdomLog& m_log; ///< odometry rows
    double m_gain; ///< share of a measurement's difference taken
    Pose m_correction{0.0, 0.0, 0.0}; ///< main_ekf_ = compose(m_correction, odom_ekf_)
    std::vector<PoseCallback> m_resetCallbacks; ///< pose reset subscribers
};

}

int cmdReplay(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    const std::optional<OdomLog> log = runs ? ekfLog(opts) : std::nullopt;
    if (!log) {
        return 1;
    }
    IcpBench bench(opts);
    const int64_t latencyUs = static_cast<int64_t>(opts.number("latency-us", 0.0));
    const double gain = std::clamp(opts.number("gain", 0.5), 0.0, 1.0);
    const int64_t frameDelayUs = static_cast<int64_t>(opts.number("frame-delay-us", 0.0));
    if (frameDelayUs < 0) {
        std::fprintf(stderr, "--frame-delay-us can't be negative\n");
        return 2;
    }

    // every sweep of every on-robot run inside the log, in time order
    std::vector<RobotScan> scans;
    for (const Run& run : *runs) {
        if (!isOnRobot(run)) {
            std::printf("%s: sensor not on the robot (no robot_pose=1 or on_robot=1), skipped\n", run.name().c_str());
            continue;
        }
        if (run.sensor() < 0) {
            std::printf("%s: sensor=%s in meta.txt isn't A or B, skipped\n", run.name().c_str(), run.meta.text("sensor").c_str());
            continue;
        }
        for (const SweepRecord& sweep : run.sweeps) {
            RobotScan scan = robotScanOf(bench, run, sweep, latencyUs);
            if (odomAt(*log, static_cast<int64_t>(scan.tEndUs))) {
                scans.push_back(std::move(scan));
            }
        }
    }
    std::sort(scans.begin(), scans.end(), [](const RobotScan& a, const RobotScan& b) { return a.tEndUs < b.tEndUs; });
    if (scans.empty()) {
        std::fprintf(stderr, "no on-robot sweep inside the EKF log\n");
        return 1;
    }
    const int64_t firstUs = static_cast<int64_t>(scans.front().tStartUs);
    const int64_t lastUs = static_cast<int64_t>(scans.back().tEndUs);

    // start pose: --start, else the last reset before the first sweep
    std::vector<StampedPose> resets = log->resets;
    const auto later = std::find_if(resets.begin(), resets.end(), [&](const StampedPose& r) { return r.tUs > firstUs; });
    std::optional<StampedPose> start;
    if (later != resets.begin()) {
        start = *(later - 1);
    }
    if (opts.has("start")) {
        const std::optional<Pose> pose = parsePose(opts.text("start", ""));
        if (!pose) {
            std::fprintf(stderr, "--start is x,y,deg\n");
            return 2;
        }
        start = StampedPose{};
        start->tUs = firstUs;
        start->pose = *pose;
    }
    resets.erase(resets.begin(), later);
    if (!start) {
        std::fprintf(stderr, "no pose reset before the first sweep, pass --start x,y,deg (the taped start pose)\n");
        return 2;
    }

    // the robot's pipeline on the first run's map slice
    const StaticLayer* map = bench.mapFor(runs->front());
    if (!map) {
        return 1;
    }
    DynamicLayer localMap(map);
    PoseBuffer odomBuffer;
    ReplayEkf ekf(*log, gain);
    LidarPipeline pipeline(ekf, odomBuffer, map, &localMap);
    std::size_t odomNext = 0;
    const auto advance = [&](int64_t tUs) {
        for (; odomNext < log->tUs.size() && log->tUs[odomNext] <= tUs; ++odomNext) {
            odomBuffer.push(log->tUs[odomNext], log->poses[odomNext]);
        }
        ekf.m_nowUs = tUs;
    };
    advance(start->tUs);
    if (!ekf.reset(*start)) {
        std::fprintf(stderr, "the EKF log has no odometry at the start time\n");
        return 1;
    }

    std::FILE* csv = opts.has("csv") ? std::fopen(opts.text("csv", "").c_str(), "w") : nullptr;
    if (csv) {
        std::fprintf(csv, "tRefUs,outcome,fitX,fitY,fitTheta,staticShare,fitScore,totalUs\n");
    }
    std::vector<int> outcomes(FRAME_OUTCOME_COUNT, 0);
    std::vector<double> corrXy;
    std::vector<double> corrTh;
    std::vector<double> frameMs;
    int64_t lastPassUs = start->tUs;
    int64_t longestGapUs = 0;
    std::size_t nextReset = 0;
    for (const RobotScan& scan : scans) {
        // resets the robot made before this sweep
        for (; nextReset < resets.size() && resets[nextReset].tUs <= static_cast<int64_t>(scan.tEndUs); ++nextReset) {
            advance(resets[nextReset].tUs);
            ekf.reset(resets[nextReset]);
        }

        // the frame runs --frame-delay-us after the sweep's end, with only the odometry the robot would have by then
        const int64_t now = static_cast<int64_t>(scan.tEndUs) + frameDelayUs;
        advance(now);
        pipeline.addScan(scan);
        const FrameOutcome outcome = pipeline.step(now);
        const FrameDiagnostics d = pipeline.lastFrame();
        ++outcomes[static_cast<std::size_t>(outcome)];
        if (outcome == FrameOutcome::NO_CLOUD) {
            continue;
        }
        frameMs.push_back(d.totalUs / 1000.0);
        // a frame that passed every gate, or was recovered or re-localized, ends a stretch without a passing frame.
        // only gate passes have a correction against the guess, a rescue's guess was the rejected one
        const bool gatePass = outcome == FrameOutcome::PUBLISHED || outcome == FrameOutcome::NOT_PUBLISHING;
        if (gatePass || outcome == FrameOutcome::RECOVERED || outcome == FrameOutcome::RELOCALIZED) {
            if (d.guess && d.result && gatePass) {
                const Eigen::Vector3d e = poseError(d.result->pose, *d.guess);
                corrXy.push_back(std::hypot(e.x(), e.y()));
                corrTh.push_back(std::abs(e.z()));
            }
            longestGapUs = std::max(longestGapUs, static_cast<int64_t>(d.tRefUs) - lastPassUs);
            lastPassUs = static_cast<int64_t>(d.tRefUs);
        }
        if (csv) {
            const Pose f = d.result ? d.result->pose : Pose{0.0, 0.0, 0.0};
            std::fprintf(csv, "%lld,%d,%.4f,%.4f,%.6f,%.4f,%.4f,%lld\n", static_cast<long long>(d.tRefUs),
                         static_cast<int>(outcome), f.x, f.y, f.theta, d.staticShare, d.fitScore,
                         static_cast<long long>(d.totalUs));
        }
    }
    if (csv) {
        std::fclose(csv);
    }
    longestGapUs = std::max(longestGapUs, lastUs - lastPassUs);

    // outcome table, frames without a cloud left out
    const int frames = static_cast<int>(frameMs.size());
    std::printf("%zu sweeps over %.1f s, %d frames, gain %.2f, latency %lld us, frame delay %lld us\n\n", scans.size(),
                (lastUs - firstUs) / 1e6, frames, gain, static_cast<long long>(latencyUs),
                static_cast<long long>(frameDelayUs));
    for (std::size_t i = 0; i < FRAME_OUTCOME_COUNT; ++i) {
        if (outcomes[i] > 0 && i != static_cast<std::size_t>(FrameOutcome::NO_CLOUD)) {
            std::printf("%-22s %7d %6.1f%%\n", frameOutcomeName(static_cast<FrameOutcome>(i)), outcomes[i], 100.0 * outcomes[i] / std::max(1, frames));
        }
    }
    const Stats cxy = describe(corrXy);
    const Stats cth = describe(corrTh);
    const Stats frame = describe(frameMs);
    std::printf("\ncorrection on passing frames: p50 %.3f p95 %.3f max %.3f in, p50 %.3f p95 %.3f max %.3f deg\n", cxy.p50,
                cxy.p95, cxy.max, toDeg(cth.p50), toDeg(cth.p95), toDeg(cth.max));
    std::printf("longest stretch without a passing frame %.2f s, wide retries %lld\n", longestGapUs / 1e6,
                static_cast<long long>(pipeline.stats().wideRetries));
    std::printf("frame time on this machine p95 %.1f max %.1f ms\n", frame.p95, frame.max);

    const StampedPose end = ekf.mainPoseLatest();
    std::printf("\nend pose (%.2f, %.2f) %.2f deg\n", end.pose.x, end.pose.y, toDeg(end.pose.theta));
    const std::optional<Pose> taped = parsePose(opts.text("end", ""));
    if (taped) {
        const Eigen::Vector3d e = poseError(end.pose, *taped);
        std::printf("against the taped end: dx %+.2f dy %+.2f in, dtheta %+.2f deg\n", e.x(), e.y(), toDeg(e.z()));
    }

    // if frames that should be steady aren't say so. recovered and re-localized frames are rescues, not passes
    const int gatePasses = outcomes[static_cast<std::size_t>(FrameOutcome::PUBLISHED)] +
                           outcomes[static_cast<std::size_t>(FrameOutcome::NOT_PUBLISHING)];
    if (gatePasses < 0.8 * frames) {
        std::printf("WARNING: under 80%% of frames passed\n");
    }
    if (outcomes[static_cast<std::size_t>(FrameOutcome::HEADING_WRONG)] > 0) {
        std::printf("WARNING: a heading check found the heading wrong, check the start pose\n");
    }
    if (frame.max > LIDAR_SWEEP_US / 1000.0) {
        std::printf("WARNING: a frame took longer than a sweep on this machine\n");
    }
    std::printf("\nmain_ekf_ here is odometry pulled toward each measurement by --gain, not FullEkf. pipeline constants "
                "are compiled in: change constants.h, rebuild and replay again\n");
    return 0;
}
