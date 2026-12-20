#include "localization/ekf/ekfLoop.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>

#include "config/constants/ekfConstants.hpp"
#include "config/constants/mathConstants.hpp"
#include "config/constants/nanoConstants.hpp"
#include "utils/helpers.hpp"

EkfLoop::EkfLoop(SerialLink& link, const BNO085& imu, EkfLogger* log)
    : m_link(link),
      m_imu(imu),
      m_log(log),
      m_heading(imu, log),
      m_main(FullEkfNoise{}) {
    // every odom_ekf_ step moves main_ekf_ forward by the same increment
    m_odom.onIncrement([this](const PoseIncrement& inc) {
        m_main.predict(inc);

        // if logging write main_ekf_'s pose after this predict
        if (m_log != nullptr) {
            m_log->logMain(m_main.latest());
        }
    });

    // if logging write every measurement main_ekf_ takes and every pose reset
    if (m_log != nullptr) {
        m_main.onUpdate([this](const UpdateRecord& record) { m_log->logUpdate(record); });
        m_main.onPoseReset([this](const StampedPose& pose) { m_log->logReset(pose); });
    }

    // queue every link sample for the EKF thread and wake it. runs on the link's reader thread, so it only copies.
    // captures the queue, not this, because the link can outlive this EkfLoop and has no way to unsubscribe
    m_link.onSample([queue = m_queue](const SerialLink::Sample& sample) {
        {
            std::lock_guard<std::mutex> lock(queue->mutex);
            // if the EKF thread isn't running or fell behind, drop the oldest
            if (queue->samples.size() >= EKF_SAMPLE_QUEUE_MAX) {
                queue->samples.pop_front();
            }
            queue->samples.push_back(sample);
        }
        queue->ready.notify_one();
    });
}

EkfLoop::~EkfLoop() {
    stop();
}

bool EkfLoop::start(const Pose& startPose) {
    if (m_running) {
        return false;
    }

    // seed main_ekf_ at the start pose, reset() goes back to it at each auton start
    m_startPose = startPose;
    reset();

    // forget any sample from before the start
    m_adapter.reset();
    {
        std::lock_guard<std::mutex> lock(m_queue->mutex);
        m_queue->samples.clear();
    }
    m_predictOnlyCycles = 0;
    m_seeded = true;

    m_running = true;
    m_thread = std::thread(&EkfLoop::run, this);
    return true;
}

void EkfLoop::stop() {
    // run() exits after its current cycle. set under the queue lock so run() can't miss the wake between checking
    // m_running and waiting
    {
        std::lock_guard<std::mutex> lock(m_queue->mutex);
        m_running = false;
    }
    m_queue->ready.notify_all();

    // the destructor calls this even if start() never ran
    if (m_thread.joinable()) {
        m_thread.join();
    }

    // no pose for the MPC once stopped
    m_seeded = false;
}

std::optional<StampedPose> EkfLoop::mainPose(int64_t nowUs) const {
    // read once, cycle() can write it at any time
    const int64_t lastSampleUs = m_lastSampleUs;

    // unhealthy: not started, link down, no sample yet, or the EKF stopped getting samples
    if (!m_seeded || !m_link.linkUp() || lastSampleUs == 0 || nowUs - lastSampleUs > EKF_STALE_US) {
        return std::nullopt;
    }

    // read once so the stamp checked is the one returned
    const StampedPose latest = m_main.latest();

    // if main_ekf_ stopped getting increments return nullopt (a still robot still moves the stamp forward)
    if (nowUs - latest.tUs > EKF_STALE_US) {
        return std::nullopt;
    }

    // if odom_ekf_ has been predicting with no measurement (every sensor missing or rejected), main_ekf_'s stamp still
    // moves but it is only coasting on its last velocity, so don't drive on it
    if (m_predictOnlyCycles > EKF_PREDICT_ONLY_MAX_CYCLES) {
        return std::nullopt;
    }

    return latest;
}

packets::NanoStatus EkfLoop::brainStatus(bool imuTriesDone, uint8_t lidarFlags, const std::optional<Pose>& lidarPose,
                                          const Pose& startPose) const {
    packets::NanoStatus status{};
    status.flags = lidarFlags & (packets::nanoStatus::LIDAR_ACTIVE | packets::nanoStatus::LIDAR_OFF);
    // the LiDAR's pose and how far it is from the start pose, in 0.1 in and 0.1 deg
    if ((lidarFlags & packets::nanoStatus::LIDAR_ACTIVE) && lidarPose) {
        const auto tenths = [](double v) {
            return static_cast<int16_t>(std::clamp(std::lround(v * 10.0), -32767L, 32767L));
        };
        const double toStartX = startPose.x - lidarPose->x;
        const double toStartY = startPose.y - lidarPose->y;
        const double toStartTheta = std::remainder(startPose.theta - lidarPose->theta, TWO_PI);
        status.lidarX = tenths(lidarPose->x);
        status.lidarY = tenths(lidarPose->y);
        status.lidarTheta = tenths(std::remainder(lidarPose->theta, TWO_PI) / RAD_PER_DEG);
        status.toStartX = tenths(toStartX);
        status.toStartY = tenths(toStartY);
        status.toStartTheta = tenths(toStartTheta / RAD_PER_DEG);
        if (std::hypot(toStartX, toStartY) <= NANO_STATUS_START_TOLERANCE_IN
            && std::abs(toStartTheta) <= NANO_STATUS_START_TOLERANCE_RAD) {
            status.flags |= packets::nanoStatus::ON_START;
        }
    }
    const BNO085::Health health = m_imu.health();
    const bool reporting = health.lastRateHz > 0.0;
    if (reporting) {
        status.flags |= packets::nanoStatus::IMU_STARTED;
    }
    if (health.valid) {
        status.flags |= packets::nanoStatus::IMU_VALID;
    }
    // if the start tries are over and the IMU isn't reporting it failed
    if (imuTriesDone && !reporting && !health.valid) {
        status.flags |= packets::nanoStatus::IMU_FAILED;
    }
    const int64_t nowUs = utils::nowUs();
    if (mainPose(nowUs).has_value()) {
        status.flags |= packets::nanoStatus::EKF_READY;
    }
    status.imuAccuracy = health.accuracy;
    return status;
}

Twist EkfLoop::odomTwist() const {
    return m_odom.twist();
}

void EkfLoop::run() {
    while (m_running) {
        // wait for samples, or EKF_SAMPLE_WAIT_MS so stop() is seen even with the link down
        std::deque<SerialLink::Sample> batch;
        {
            std::unique_lock<std::mutex> lock(m_queue->mutex);
            m_queue->ready.wait_for(lock, std::chrono::milliseconds(EKF_SAMPLE_WAIT_MS),
                                    [this] { return !m_queue->samples.empty() || !m_running; });
            batch.swap(m_queue->samples);
        }

        // every sample, in order, so none are merged and each is one odom_ekf_ step
        for (const SerialLink::Sample& sample : batch) {
            if (!m_running) {
                break;
            }
            cycle(sample);
        }
    }
}

void EkfLoop::cycle(const SerialLink::Sample& sample) {
    // newest sample time, for mainPose()'s stale check
    if (sample.tNanoUs > m_lastSampleUs) {
        m_lastSampleUs = sample.tNanoUs;

        // if logging pause while the brain is disabled, resume when it's enabled, then write the sample
        if (m_log != nullptr) {
            m_log->setPaused((sample.status & packets::status::DISABLED) != 0, sample.tNanoUs);
            m_log->logSample(sample);
        }
    }

    // the commands sent since the last cycle, written to the log if there is one
    const std::vector<SerialLink::SentCommand> sent = m_link.takeSentCommands();
    if (m_log != nullptr) {
        for (const SerialLink::SentCommand& cmd : sent) {
            m_log->logCommand(cmd);
        }
    }

    // the adapter skips repeats and restarts after a stall, onIncrement then feeds main_ekf_
    // m_heading answers from m_imu and logs each answer for replay
    const std::optional<OdomInputs> inputs = m_adapter.convert(sample, m_heading);
    if (inputs != std::nullopt) {
        // if logging write the inputs odom_ekf_ is about to step with
        if (m_log != nullptr) {
            m_log->logInputs(*inputs);
        }

        m_odom.step(*inputs);

        // count steps in a row where odom_ekf_ only predicted, for mainPose()
        const OdomHealth health = m_odom.health();
        m_predictOnlyCycles = health.predictOnly ? m_predictOnlyCycles + 1 : 0;

        // if logging write odom_ekf_'s state, covariance and health after this step
        if (m_log != nullptr) {
            m_log->logOdom(inputs->tUs, m_odom.state(), m_odom.covariance(), health);
        }
    }
}

void EkfLoop::reset() {
    // seed main_ekf_ at the start pose with the known start uncertainty
    const Eigen::Matrix3d cov = Eigen::Vector3d(FULL_EKF_INIT_XY_SIGMA * FULL_EKF_INIT_XY_SIGMA,
                                                FULL_EKF_INIT_XY_SIGMA * FULL_EKF_INIT_XY_SIGMA,
                                                FULL_EKF_INIT_THETA_SIGMA * FULL_EKF_INIT_THETA_SIGMA).asDiagonal();
    // stamped at the newest sample, so the first increment after the reset starts at the stamp and isn't dropped.
    // before the first sample, now
    const int64_t lastSampleUs = m_lastSampleUs;
    const StampedPose pose = {lastSampleUs != 0 ? lastSampleUs : utils::nowUs(), m_startPose, cov};

    // also clears main_ekf_'s history and queued measurements
    m_main.setPose(pose);
}

void EkfLoop::reset(const Pose& startPose) {
    m_startPose = startPose;
    reset();
}

std::optional<StampedPose> EkfLoop::latestPose() const {
    // same clock as the link samples and main_ekf_'s stamps
    const int64_t timeUs = utils::nowUs();

    // unhealthy or not started yet
    const std::optional<StampedPose> stamped = mainPose(timeUs);
    if (!stamped) {
        return std::nullopt;
    }

    // if the pose is older than EKF_POSE_MAX_AGE_US, count it
    const int64_t ageUs = timeUs - stamped->tUs;
    if (ageUs > EKF_POSE_MAX_AGE_US) {
        ++m_ageWarnsSinceLog;

        // if nothing was printed yet or the last warning was EKF_POSE_AGE_WARN_US ago, print it with the count and reset the count
        if (m_lastAgeWarnUs == 0 || timeUs - m_lastAgeWarnUs >= EKF_POSE_AGE_WARN_US) {
            std::cerr << "EKF pose is " << ageUs << " us old, over the " << EKF_POSE_MAX_AGE_US << " us limit ("
                      << m_ageWarnsSinceLog << " since the last warning)\n";
            m_lastAgeWarnUs = timeUs;
            m_ageWarnsSinceLog = 0;
        }
    }

    return stamped;
}

std::function<std::optional<StampedPose>()> EkfLoop::poseSource() {
    // PathFollower calls this every MPC step
    return [this]() {
        return latestPose();
    };
}

std::function<void(const Pose&)> EkfLoop::resetCallback() {
    // Autonomous calls this at the start of each auton with the alliance's start pose
    return [this](const Pose& startPose) {
        reset(startPose);
    };
}

EkfInterface& EkfLoop::dualEkf() {
    return m_dual;
}
