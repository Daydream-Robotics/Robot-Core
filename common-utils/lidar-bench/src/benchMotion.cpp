// latency and replay: LiDAR runs recorded while MPCController logged odom_ekf_ on the same Nano clock

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "benchCommon.hpp"
#include "benchOdom.hpp"
#include "config/constants/lidarConstants.hpp"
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
            if (!odom) {
                continue;
            }
            // if the run started before the EKF log start from the first sweep inside it, the robot is still at the taped pose until auton moves it
            if (!lastOdom) {
                lastOdom = odom;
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
    // the first sweep's end, its start can be before the EKF log when the recorder started first
    const int64_t firstUs = static_cast<int64_t>(scans.front().tEndUs);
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
                "are compiled in: change constants/, rebuild and replay again\n");
    return 0;
}

namespace {

/**
 * @brief One still sweep of a spin: odometry's pose and the sensor's field pose from ICP.
 */
struct SpinFit {
    Pose odom; ///< odom_ekf_ pose at the sweep's end, odometry frame
    Pose sensor; ///< sensor field pose from ICP
    int segment = 0; ///< which still stop of the spin it's in, from 0
};

/**
 * @brief The mount and odometry's place in the field that fit a spin's sweeps best.
 */
struct SpinSolution {
    Pose fieldFromOdom; ///< odometry frame in the field frame, heading fixed by the start heading
    Pose mount; ///< sensor pose in the robot frame: x right, y forward (in), yaw CW+ (rad)
    double seXIn = 0.0; ///< standard error of mount x (in)
    double seYIn = 0.0; ///< standard error of mount y (in)
    double sePsiRad = 0.0; ///< standard error of mount psi (rad)
    double rmsXyIn = 0.0; ///< rms distance of the sweeps from the fit (in)
    double rmsPsiRad = 0.0; ///< rms heading of the sweeps from the fit (rad)
    double coverageRad = 0.0; ///< how much of a full turn the sweeps' headings cover (rad)
    std::vector<double> residualIn; ///< each fit's distance from the solution (in), in fits order
};

/**
 * @brief Robot headings spanned by fits, a full turn less the widest gap between them.
 *
 * @param fits Still sweeps.
 * @return double Coverage (rad), 0 for fewer than 2 fits.
 */
double headingCoverage(const std::vector<SpinFit>& fits) {
    if (fits.size() < 2) {
        return 0.0;
    }
    // every heading in [0, 2 pi), sorted
    std::vector<double> headings;
    for (const SpinFit& f : fits) {
        headings.push_back(std::remainder(f.odom.theta, 2.0 * utils::PI) + utils::PI);
    }
    std::sort(headings.begin(), headings.end());

    // the widest gap between neighbors, starting with the one across 0
    double gap = headings.front() + 2.0 * utils::PI - headings.back();
    for (std::size_t i = 1; i < headings.size(); ++i) {
        gap = std::max(gap, headings[i] - headings[i - 1]);
    }
    return 2.0 * utils::PI - gap;
}

/**
 * @brief Least squares mount and odometry position from still sweeps. Each sweep says sensor = fieldFromOdom ∘ odom
 * ∘ mount. With fieldFromOdom's heading fixed that's linear in fieldFromOdom's x and y and the mount's x and y. The
 * mount's psi is the mean of sensor heading minus robot heading.
 *
 * @param fits Still sweeps.
 * @param odomToFieldRad fieldFromOdom's heading, from the start heading (rad).
 * @return std::optional<SpinSolution> Nothing for fewer than 4 fits or if the headings don't separate the unknowns.
 */
std::optional<SpinSolution> solveSpin(const std::vector<SpinFit>& fits, double odomToFieldRad) {
    if (fits.size() < 4) {
        return std::nullopt;
    }

    // a vector turned by a heading the way se2::compose turns b by a's heading
    auto turn = [](double heading, const Eigen::Vector2d& v) {
        return Eigen::Vector2d(v.x() * std::cos(heading) + v.y() * std::sin(heading),
                               -v.x() * std::sin(heading) + v.y() * std::cos(heading));
    };
    // one sweep's two rows: field position = fieldFromOdom x, y + the mount x, y turned by the robot's field heading
    auto rows = [](double heading) {
        Eigen::Matrix<double, 2, 4> a;
        a << 1.0, 0.0, std::cos(heading), std::sin(heading), 0.0, 1.0, -std::sin(heading), std::cos(heading);
        return a;
    };

    // normal equations for (fieldFromOdom x, y, mount x, y). b is the sensor's field position less odometry's
    // position turned into the field. psi is summed as sin and cos for a mean that doesn't break at ±180 deg
    Eigen::Matrix4d ata = Eigen::Matrix4d::Zero();
    Eigen::Vector4d atb = Eigen::Vector4d::Zero();
    double sumS = 0.0;
    double sumC = 0.0;
    for (const SpinFit& f : fits) {
        const double heading = odomToFieldRad + f.odom.theta;
        const Eigen::Matrix<double, 2, 4> a = rows(heading);
        const Eigen::Vector2d b = Eigen::Vector2d(f.sensor.x, f.sensor.y) - turn(odomToFieldRad, {f.odom.x, f.odom.y});
        ata += a.transpose() * a;
        atb += a.transpose() * b;
        const double psi = utils::wrapAngle(f.sensor.theta - heading);
        sumS += std::sin(psi);
        sumC += std::cos(psi);
    }

    // if the smallest eigenvalue is tiny next to the largest the headings don't separate the four unknowns
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eig(ata);
    if (eig.eigenvalues().minCoeff() < 1e-3 * eig.eigenvalues().maxCoeff()) {
        return std::nullopt;
    }
    const Eigen::Vector4d x = ata.ldlt().solve(atb);

    SpinSolution s;
    s.fieldFromOdom = Pose{x(0), x(1), odomToFieldRad};
    s.mount = Pose{x(2), x(3), std::atan2(sumS, sumC)};
    s.coverageRad = headingCoverage(fits);

    // residuals, and the still stops each sweep came from
    double sumSq = 0.0;
    double sumPsiSq = 0.0;
    std::vector<int> segments;
    for (const SpinFit& f : fits) {
        const double heading = odomToFieldRad + f.odom.theta;
        const Eigen::Vector2d b = Eigen::Vector2d(f.sensor.x, f.sensor.y) - turn(odomToFieldRad, {f.odom.x, f.odom.y});
        const double r = (b - rows(heading) * x).norm();
        s.residualIn.push_back(r);
        sumSq += r * r;
        sumPsiSq += std::pow(utils::wrapAngle(f.sensor.theta - heading - s.mount.theta), 2);
        segments.push_back(f.segment);
    }
    const double n = static_cast<double>(fits.size());
    s.rmsXyIn = std::sqrt(sumSq / n);
    s.rmsPsiRad = std::sqrt(sumPsiSq / n);

    // standard errors from the residuals, scaled up by the sweeps per stop so they count stops, not sweeps
    std::sort(segments.begin(), segments.end());
    const double stops = static_cast<double>(std::unique(segments.begin(), segments.end()) - segments.begin());
    const double inflate = n / std::max(1.0, stops);
    const double sigma2 = sumSq / std::max(1.0, 2.0 * n - 4.0);
    const Eigen::Matrix4d cov = sigma2 * inflate * ata.inverse();
    s.seXIn = std::sqrt(cov(2, 2));
    s.seYIn = std::sqrt(cov(3, 3));
    s.sePsiRad = s.rmsPsiRad / std::sqrt(std::max(1.0, stops));
    return s;
}

/**
 * @brief Whether odometry shows the robot still from before a sweep to after it.
 *
 * @param log EKF log.
 * @param sweep Recorded sweep.
 * @param marginUs Checked this far before the start and after the end (us).
 * @param maxIn Most the robot may move (in).
 * @param maxRad Most the robot may turn (rad).
 * @return bool true if still, false if it moved or the log doesn't cover the sweep.
 */
bool stillOver(const OdomLog& log, const SweepRecord& sweep, int64_t marginUs, double maxIn, double maxRad) {
    // odometry at the window's start, middle and end
    const int64_t from = static_cast<int64_t>(sweep.tStartUs) - marginUs;
    const int64_t to = static_cast<int64_t>(sweep.tEndUs) + marginUs;
    const std::optional<Pose> a = odomAt(log, from);
    const std::optional<Pose> b = odomAt(log, (from + to) / 2);
    const std::optional<Pose> c = odomAt(log, to);
    if (!a || !b || !c) {
        return false;
    }

    // if any two of the three are farther apart than the limits the robot moved
    for (const Pose* p : {&*b, &*c}) {
        if (std::hypot(p->x - a->x, p->y - a->y) > maxIn || std::abs(utils::wrapAngle(p->theta - a->theta)) > maxRad) {
            return false;
        }
    }
    return std::hypot(c->x - b->x, c->y - b->y) <= maxIn && std::abs(utils::wrapAngle(c->theta - b->theta)) <= maxRad;
}

/**
 * @brief Whether a fit is usable: converged, enough static matches, and close to the guess.
 *
 * @param r ICP result.
 * @param guess Where it started.
 * @param maxJumpIn Farthest it may move from the guess (in).
 * @param maxJumpRad Most it may turn from the guess (rad).
 * @return bool true if it's kept.
 */
bool goodFit(const IcpResult& r, const Pose& guess, double maxJumpIn, double maxJumpRad) {
    return r.converged && r.staticCorrespondences >= LIDAR_GATE_MIN_STATIC &&
           std::hypot(r.pose.x - guess.x, r.pose.y - guess.y) <= maxJumpIn &&
           std::abs(utils::wrapAngle(r.pose.theta - guess.theta)) <= maxJumpRad;
}

/**
 * @brief Everything one spin run gave.
 */
struct SpinRun {
    const Run* run = nullptr; ///< the run
    Pose start; ///< the start pose it was given
    Pose odomStart; ///< odometry at the run's first sweep
    std::size_t stillSweeps = 0; ///< sweeps odometry showed still
    std::vector<SpinFit> fits; ///< still sweeps that fit
    std::optional<SpinSolution> solution; ///< the answer, nothing if it couldn't be solved
};

}

int cmdSpin(const Options& opts) {
    const std::optional<std::vector<Run>> runs = readRuns(opts, true);
    const std::optional<OdomLog> log = runs ? ekfLog(opts) : std::nullopt;
    if (!log) {
        return 1;
    }
    IcpBench bench(opts);

    // the flags, defaults as in README.md
    const double tau = opts.number("tau", LIDAR_TAU_MIN);
    const int64_t marginUs = static_cast<int64_t>(opts.number("still-margin-ms", 50.0) * 1000.0);
    const double stillIn = opts.number("still-in", 0.1);
    const double stillRad = toRad(opts.number("still-deg", 0.2));
    const double searchIn = opts.number("search-in", 6.0);
    const double searchStepIn = std::max(0.5, opts.number("search-step-in", 3.0));
    const double searchStepRad = toRad(std::max(1.0, opts.number("search-step-deg", 15.0)));
    const double maxJumpIn = opts.number("max-jump-in", 6.0);
    const double maxJumpRad = toRad(opts.number("max-jump-deg", 10.0));
    const std::optional<Pose> startFlag = opts.has("start") ? parsePose(opts.text("start", "")) : std::nullopt;
    if (opts.has("start") && !startFlag) {
        std::fprintf(stderr, "--start is x,y,deg\n");
        return 2;
    }

    std::vector<SpinRun> results;
    for (const Run& run : *runs) {
        SpinRun out;
        out.run = &run;

        // if the run has no start pose, isn't on the robot, has no sweeps or isn't inside the EKF log skip it
        const std::optional<Pose> start = startFlag ? startFlag : truthPose(run);
        if (!start || !isOnRobot(run) || run.sweeps.empty()) {
            std::printf("%s: needs on_robot=1 or robot_pose=1, and the start pose (x_in, y_in, theta_deg or --start), "
                        "skipped\n",
                        run.name().c_str());
            continue;
        }
        // odometry at the first sweep inside the EKF log, the robot is still at the start pose until auton moves it
        std::optional<Pose> odom0;
        for (const SweepRecord& sweep : run.sweeps) {
            odom0 = odomAt(*log, static_cast<int64_t>(sweep.tEndUs));
            if (odom0) {
                break;
            }
        }
        if (!odom0) {
            std::printf("%s: starts outside the EKF log, record it while MPCController runs, skipped\n", run.name().c_str());
            continue;
        }
        const Icp* icp = bench.icpFor(run);
        if (!icp) {
            return 1;
        }
        out.start = *start;
        out.odomStart = *odom0;

        // odometry's frame in the field from the start pose. Its heading stays fixed, the fit solves its x and y
        const Pose fieldFromOdom0 = se2::compose(*start, se2::inverse(*odom0));
        const double odomToField = fieldFromOdom0.theta;

        // the still sweeps, numbered by the stop they're in. A new stop starts after any moving sweep
        std::vector<std::pair<const SweepRecord*, int>> still;
        int segment = -1;
        bool wasStill = false;
        for (const SweepRecord& sweep : run.sweeps) {
            const bool isStill = stillOver(*log, sweep, marginUs, stillIn, stillRad);
            if (isStill && !wasStill) {
                ++segment;
            }
            wasStill = isStill;
            if (isStill) {
                still.emplace_back(&sweep, segment);
            }
        }
        out.stillSweeps = still.size();

        // first pass: search the first still sweep for the mount, then fit each still sweep from the best guess so far
        Pose mountGuess = bench.mountFor(run);
        int searches = 0;
        for (const auto& [sweep, seg] : still) {
            const Pose odom = *odomAt(*log, static_cast<int64_t>(sweep->tEndUs));
            const std::vector<Eigen::Vector2d> cloud = bench.frame(run, *sweep);
            if (out.fits.empty()) {
                // if nothing fit yet search the mount around the guess, the best scoring fit wins.
                // if 5 sweeps in a row find nothing stop
                if (++searches > 5) {
                    break;
                }

                // try every x and y offset and every psi step from the robot's start-based field pose
                const Pose robot = se2::compose(fieldFromOdom0, odom);
                std::optional<IcpResult> best;
                for (double dx = -searchIn; dx <= searchIn + 1e-9; dx += searchStepIn) {
                    for (double dy = -searchIn; dy <= searchIn + 1e-9; dy += searchStepIn) {
                        for (double dpsi = -utils::PI; dpsi < utils::PI - 1e-9; dpsi += searchStepRad) {
                            const Pose m{mountGuess.x + dx, mountGuess.y + dy, mountGuess.theta + dpsi};
                            const IcpResult r = settledFit(*icp, cloud, se2::compose(robot, m), tau);
                            if (r.converged && r.staticCorrespondences >= LIDAR_GATE_MIN_STATIC &&
                                (!best || fitScore(r) > fitScore(*best))) {
                                best = r;
                            }
                        }
                    }
                }
                // if a fit was found keep it and make the mount it implies the new guess
                if (best) {
                    out.fits.push_back({odom, best->pose, seg});
                    mountGuess = se2::between(robot, best->pose);
                }
                continue;
            }

            // the solution once the headings pin it down, else the last fit moved by odometry
            Pose guess;
            if (out.solution) {
                guess = se2::compose(se2::compose(out.solution->fieldFromOdom, odom), out.solution->mount);
            }
            else {
                const SpinFit& last = out.fits.back();
                guess = se2::compose(last.sensor, se2::between(se2::compose(last.odom, mountGuess), se2::compose(odom, mountGuess)));
            }
            // if the fit is good keep it, and once the headings cover 30 deg solve with every fit so far
            const IcpResult r = settledFit(*icp, cloud, guess, tau);
            if (goodFit(r, guess, maxJumpIn, maxJumpRad)) {
                out.fits.push_back({odom, r.pose, seg});
                if (headingCoverage(out.fits) > toRad(30.0)) {
                    if (const std::optional<SpinSolution> s = solveSpin(out.fits, odomToField)) {
                        out.solution = s;
                    }
                }
            }
        }

        // second pass: every still sweep again from the first pass's answer, then drop fits past 3 rms and solve again
        if (out.solution) {
            std::vector<SpinFit> refit;
            for (const auto& [sweep, seg] : still) {
                const Pose odom = *odomAt(*log, static_cast<int64_t>(sweep->tEndUs));
                const Pose guess = se2::compose(se2::compose(out.solution->fieldFromOdom, odom), out.solution->mount);
                const IcpResult r = settledFit(*icp, bench.frame(run, *sweep), guess, tau);
                if (goodFit(r, guess, maxJumpIn, maxJumpRad)) {
                    refit.push_back({odom, r.pose, seg});
                }
            }
            // solve, keep fits within 3 rms and solve again. If the trimmed set can't be solved keep the untrimmed one
            if (const std::optional<SpinSolution> s = solveSpin(refit, odomToField)) {
                std::vector<SpinFit> kept;
                for (std::size_t i = 0; i < refit.size(); ++i) {
                    if (s->residualIn[i] <= 3.0 * s->rmsXyIn) {
                        kept.push_back(refit[i]);
                    }
                }
                const std::optional<SpinSolution> trimmed = solveSpin(kept, odomToField);
                out.fits = trimmed ? kept : refit;
                out.solution = trimmed ? trimmed : s;
            }
        }
        results.push_back(std::move(out));
    }
    if (results.empty()) {
        std::fprintf(stderr, "no run to fit\n");
        return 1;
    }

    // each run's mount, its errors and coverage, warnings and the suggested constants
    for (const SpinRun& r : results) {
        // the stops that have at least one fit
        std::set<int> stops;
        for (const SpinFit& f : r.fits) {
            stops.insert(f.segment);
        }
        std::printf("\n%s, sensor %s: %zu still sweeps, %zu fit, in %zu stops\n", r.run->name().c_str(),
                    sensorLetter(r.run->sensor()), r.stillSweeps, r.fits.size(), stops.size());
        if (!r.solution) {
            std::printf("  couldn't solve: %s\n",
                        r.fits.empty() ? "no sweep fit the map, check the start pose and pass a rough --mount-a or --mount-b"
                                       : "the still sweeps' headings are too close together, stop at more headings");
            continue;
        }
        // the mount, then the start the fit found next to the one given
        const SpinSolution& s = *r.solution;
        std::printf("  mount: x %+.3f in, y %+.3f in, psi %+.3f deg (%.5f rad)\n", s.mount.x, s.mount.y,
                    toDeg(s.mount.theta), s.mount.theta);
        std::printf("  standard error: x %.3f in, y %.3f in, psi %.3f deg. rms of the sweeps from the fit: %.3f in, %.3f deg\n",
                    s.seXIn, s.seYIn, toDeg(s.sePsiRad), s.rmsXyIn, toDeg(s.rmsPsiRad));
        const Pose fitStart = se2::compose(s.fieldFromOdom, r.odomStart);
        std::printf("  headings cover %.0f deg. the robot started at x %+.2f in, y %+.2f in (given %+.2f, %+.2f)\n",
                    toDeg(s.coverageRad), fitStart.x, fitStart.y, r.start.x, r.start.y);
        // if the coverage, stops or fit quality are low warn
        if (s.coverageRad < toRad(270.0)) {
            std::printf("  WARNING: the headings cover less than 270 deg, spin a full turn\n");
        }
        if (stops.size() < 6) {
            std::printf("  WARNING: fewer than 6 stops, stop at more headings\n");
        }
        if (s.rmsXyIn > 0.5 || s.rmsPsiRad > toRad(0.5)) {
            std::printf("  WARNING: the sweeps are more than 0.5 in or 0.5 deg from the fit. check the self-filter "
                        "masks and that odometry's heading follows the spin\n");
        }

        std::printf("  constants:\n");
        const bool second = r.run->sensor() == 1;
        suggest(second ? "LIDAR_1_X_IN" : "LIDAR_0_X_IN", second ? LIDAR_1_X_IN : LIDAR_0_X_IN, s.mount.x, "from the spin");
        suggest(second ? "LIDAR_1_Y_IN" : "LIDAR_0_Y_IN", second ? LIDAR_1_Y_IN : LIDAR_0_Y_IN, s.mount.y, "from the spin");
        suggest(second ? "LIDAR_1_PSI_RAD" : "LIDAR_0_PSI_RAD", second ? LIDAR_1_PSI_RAD : LIDAR_0_PSI_RAD, s.mount.theta,
                "mount yaw plus the C1 zero offset, as good as the start heading");
    }

    // for each pair of runs from different sensors the distance between the starts they found, both at sensor A's
    // first odometry pose. If it's over 0.5 in warn
    for (std::size_t i = 0; i < results.size(); ++i) {
        for (std::size_t j = i + 1; j < results.size(); ++j) {
            const SpinRun& a = results[i];
            const SpinRun& b = results[j];
            if (!a.solution || !b.solution || a.run->sensor() == b.run->sensor()) {
                continue;
            }
            const Pose sa = se2::compose(a.solution->fieldFromOdom, a.odomStart);
            const Pose sb = se2::compose(b.solution->fieldFromOdom, a.odomStart);
            const double gap = std::hypot(sa.x - sb.x, sa.y - sb.y);
            std::printf("\n%s and %s put the robot's start %.3f in apart\n", a.run->name().c_str(), b.run->name().c_str(), gap);
            if (gap > 0.5) {
                std::printf("WARNING: more than 0.5 in, one sensor's fit is off. the one with the larger rms is the likely one\n");
            }
        }
    }
    return 0;
}
