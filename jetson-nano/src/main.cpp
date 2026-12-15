#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>
#include <vector>

#include "autonomous/autonomous.hpp"
#include "config/constants.h"
#include "localization/ekf/ekfLoop.hpp"
#include "localization/imu/bno085.hpp"
#include "localization/odometry.hpp"
#include "motion/control/mpc.hpp"
#include "motion/pathFollower.hpp"
#include "motion/pathing/paths.hpp"
#include "perception/lidar/lidarLocalization.hpp"
#include "protocol/serial.hpp"
#include "tuning/tuningRunner.hpp"
#include "utils/helpers.hpp"

// The Nano runs everything: it reads the brain's STATE through SerialLink, runs the path
// following controller and sends drive commands back in COMMAND. the brain only does I/O.

namespace {

/**
 * @brief Clears the link's status source when it goes out of scope, before the IMU and EKF loop it reads are destroyed.
 */
struct StatusSourceGuard {
    SerialLink& link; ///< link whose status source is cleared

    /**
     * @brief Clears the status source, waiting for a status being built to finish.
     */
    ~StatusSourceGuard() {
        link.setStatusSource(nullptr);
    }
};

}

int main() {
    // link and path file settings are in config/constants.h ([NANO])
    Pose startPose{0.0, 0.0, 0.0};
    std::vector<PathFlag> pathFlags;
    const std::vector<ALS_Path> paths = Path::buildAllPathsFromJerryIO(NANO_PATH_FILE, startPose, pathFlags);
    if (paths.empty()) {
        std::cerr << "No paths loaded from " << NANO_PATH_FILE << "\n";
        return 1;
    }

    const SerialProtocol::Transport transport = NANO_LINK_USE_USB ? SerialProtocol::Transport::USB : SerialProtocol::Transport::RS485;
    SerialLink link(NANO_LINK_DEVICE, NANO_LINK_BAUD, NANO_DE_GPIO, packets::buildLinkConfig(), transport);
    BNO085 imu(BNO085::Config{});

    // a folder for this run's EKF log, if it can't be opened warn and run without logging
    EkfLogger ekfLog;
    if (!ekfLog.open(EkfLogger::runDir(EKF_LOG_ROOT))) {
        std::cerr << "Could not open the EKF log under " << EKF_LOG_ROOT << ", running without logging\n";
    }

    // loads the static map, declared before ekfLoop so its pose buffer outlives the EKF's callbacks
    LidarLocalization lidar;
    EkfLoop ekfLoop(link, imu, &ekfLog);
    // subscribes the pose buffer and builds the pipeline, before ekfLoop.start() so it sees every pose and the start reset
    lidar.attach(ekfLoop.dualEkf());

    // main_ekf_'s pose drives the MPC, each auton start reseeds main_ekf_ at the start pose
    MPC mpc;
    PathFollower pathFollower(mpc, link, ekfLoop.poseSource());

    // the cascade, toggle and claw through their link groups
    Mechanisms mechanisms(link);

    // runs the tuning routine armed on the brain's screen
    TuningRunner tuning(link, ekfLoop, imu);

    // runs autonRoutine() (src/autonomous/routine.cpp), reseeds main_ekf_ at the start pose when each auton starts,
    // or runs an armed tuning routine instead. the BNO085's heading change is only read by step::measureTrackWidth()
    Autonomous autonomous(pathFollower, mechanisms, link, paths, pathFlags, autonRoutine(), ekfLoop.resetCallback(),
                          [&imu, chain = HeadingSource::Chain{}](int64_t t0Us, int64_t t1Us) mutable {
                              return imu.headingIncrement(t0Us, t1Us, chain);
                          },
                          &tuning);

    installShutdownHandlers();

    // IMU start result for the status the brain shows on its screen
    std::atomic<bool> imuStarted{false};
    std::atomic<bool> imuFailed{false};

    // status for the brain's screen: whether the IMU started and is trusted, and whether main_ekf_ has a pose
    link.setStatusSource([&imu, &ekfLoop, &imuStarted, &imuFailed] {
        packets::NanoStatus status{};
        const BNO085::Health health = imu.health();
        const int64_t nowUs = std::chrono::duration_cast<std::chrono::microseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch()).count();
        if (imuStarted && health.lastRateHz > 0.0) {
            status.flags |= packets::nanoStatus::IMU_STARTED;
        }
        if (health.valid) {
            status.flags |= packets::nanoStatus::IMU_VALID;
        }
        if (imuFailed) {
            status.flags |= packets::nanoStatus::IMU_FAILED;
        }
        if (ekfLoop.mainPose(nowUs).has_value()) {
            status.flags |= packets::nanoStatus::EKF_READY;
        }
        status.imuAccuracy = health.accuracy;
        return status;
    });
    // clears the status source on every return, before imu and ekfLoop go away
    StatusSourceGuard statusGuard{link};

    if (!link.startWithRetry(shutdownRequested)) {
        return 0;
    }

    // the IMU starts on its own thread, so a missing or slow IMU (1-2 s per try) doesn't hold up the EKF and autons.
    // until it's up odom_ekf_ runs on the wheels only, then picks up the IMU's heading. BNO085::start() is safe while
    // the EKF thread calls headingIncrement()
    // when the tries are over the brain's screen shows the IMU started if it reports, failed if it doesn't
    std::thread imuStarter([&imu, &imuStarted, &imuFailed] {
        imu.startWithRetry(shutdownRequested);
        imuStarted = true;
        imuFailed = imu.health().lastRateHz <= 0.0 && !imu.health().valid;
    });

    ekfLoop.start(startPose); // main_ekf_ at the auton's first pose
    lidar.start();            // drivers and registration thread, prints whether it's on and why not

    autonomous.run();

    // feeders before what they feed: LiDAR before the EKF, the EKF before the IMU, then flush the log. the IMU's
    // start thread is joined first so stop() can't run while a start() is still going (at most one try, 1-2 s)
    lidar.stop();
    ekfLoop.stop();
    imuStarter.join();
    imu.stop();
    ekfLog.close();

    // give the link a few ticks to send the final stop
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    return 0;
}
