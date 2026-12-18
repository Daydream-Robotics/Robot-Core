#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>
#include <vector>

#include "autonomous/autonomous.hpp"
#include "config/constants/nanoConstants.hpp"
#include "config/constants/ekfConstants.hpp"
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

int main() {
    // link and path file settings are in config/constants/nanoConstants.hpp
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
    if (!link.startWithRetry(shutdownRequested)) {
        return 0;
    }

    // the IMU starts on its own thread, so a missing or slow IMU (1-2 s per try) doesn't hold up the EKF and autons.
    // until it's up odom_ekf_ runs on the wheels only, then picks up the IMU's heading. BNO085::start() is safe while
    // the EKF thread calls headingIncrement()
    std::atomic<bool> imuTriesDone{false};
    std::thread imuStarter([&imu, &imuTriesDone] {
        imu.startWithRetry(shutdownRequested);
        imuTriesDone = true;
    });

    // the brain's screen shows whether the IMU started, whether main_ekf_ has a pose, whether the LiDAR is active,
    // its pose and whether that's on the start pose. startPose is copied, it doesn't change after the paths load
    link.setStatusSource([&ekfLoop, &lidar, &imuTriesDone, startPose] {
        return ekfLoop.brainStatus(imuTriesDone, lidar.statusFlags(), lidar.activePose(), startPose);
    });

    ekfLoop.start(startPose); // main_ekf_ at the auton's first pose
    lidar.start(); // drivers and registration thread, prints whether it's on and why not

    autonomous.run();

    // stop sending status before the IMU and EKF it reads stop
    link.setStatusSource(nullptr);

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
