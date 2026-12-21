#include <atomic>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <thread>
#include <utility>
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
    // the path file is written for red, blue's copy is rotated 180 deg about the field center
    // if a test path file is where the program runs follow every path in it with no routine, else the match routine
    const bool testPaths = std::filesystem::exists(NANO_TEST_PATH_FILE);
    const char* pathFile = testPaths ? NANO_TEST_PATH_FILE : NANO_PATH_FILE;
    std::cerr << "Paths from " << pathFile << (testPaths ? ", running every path in it" : ", running the match routine") << "\n";
    Autonomous::AllianceAuton red;
    red.paths = Path::buildAllPathsFromJerryIO(pathFile, red.startPose, red.flags);
    if (!testPaths) {
        red.routine = autonRoutine(packets::Alliance::RED);
    }
    if (red.paths.empty()) {
        std::cerr << "No paths loaded from " << pathFile << "\n";
        return 1;
    }
    Autonomous::AllianceAuton blue;
    blue.paths = Path::buildAllPathsFromJerryIO(pathFile, blue.startPose, blue.flags, true);
    if (!testPaths) {
        blue.routine = autonRoutine(packets::Alliance::BLUE);
    }
    const Pose redStart = red.startPose;
    const Pose blueStart = blue.startPose;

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

    // runs autonRoutine() (src/autonomous/routine.cpp) for the alliance on the brain's screen, reseeds main_ekf_ at that
    // alliance's start pose when each auton starts, or runs an armed tuning routine instead. the BNO085's heading
    // change is only read by step::measureTrackWidth()
    Autonomous autonomous(pathFollower, mechanisms, link, std::move(red), std::move(blue), ekfLoop.resetCallback(),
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
    // its pose and whether that's on the start pose of the alliance picked on the brain's screen
    link.setStatusSource([&ekfLoop, &lidar, &imuTriesDone, &link, redStart, blueStart] {
        const bool isBlue = link.alliance() == packets::Alliance::BLUE;
        return ekfLoop.brainStatus(imuTriesDone, lidar.statusFlags(), lidar.activePose(), isBlue ? blueStart : redStart);
    });

    ekfLoop.start(redStart); // main_ekf_ at red's first pose, each auton start reseeds it at its alliance's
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
