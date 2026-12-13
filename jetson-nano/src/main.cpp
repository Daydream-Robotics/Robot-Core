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
#include "protocol/serial.hpp"
#include "tuning/tuningRunner.hpp"
#include "utils/helpers.hpp"

// The Nano runs everything: it reads the brain's STATE through SerialLink, runs the path
// following controller and sends drive commands back in COMMAND. the brain only does I/O.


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
    EkfLoop ekfLoop(link, imu, &ekfLog);

    // motion controllers (tuning in config/constants.h).
    MPC mpc;

    // main_ekf_'s pose in the field frame for the MPC
    PathFollower pathFollower(mpc, link, ekfLoop.poseSource());

    // the cascade, toggle and claw through their link groups
    Mechanisms mechanisms(link);

    // runs the tuning routine armed on the brain's screen
    TuningRunner tuning(link, ekfLoop, imu);

    // runs autonRoutine() (src/autonomous/routine.cpp), reseeds main_ekf_ at the start pose when each auton starts,
    // or runs an armed tuning routine instead. the BNO085's heading change is only read by step::measureTrackWidth()
    Autonomous autonomous(pathFollower, mechanisms, link, paths, pathFlags, autonRoutine(), ekfLoop.resetCallback(),
                          [&imu](int64_t t0Us, int64_t t1Us) { return imu.headingIncrement(t0Us, t1Us); }, &tuning);

    installShutdownHandlers();

    // keep trying until the brain link opens
    while (!link.start()) {
        if (shutdownRequested()) {
            return 0;
        }
        std::cerr << "Could not start the brain link, retrying\n";
        std::this_thread::sleep_for(std::chrono::milliseconds(NANO_START_RETRY_MS));
    }

    // heading for odom_ekf_, tried NANO_IMU_START_TRIES times. if it never starts, run without it, odom_ekf_ marks
    // the IMU invalid every cycle and uses the wheels, so a loose IMU cable doesn't stop the auton
    bool imuStarted = false;
    for (int attempt = 1; attempt <= NANO_IMU_START_TRIES && !imuStarted; ++attempt) {
        if (shutdownRequested()) {
            return 0;
        }
        imuStarted = imu.start();
        if (!imuStarted && attempt < NANO_IMU_START_TRIES) {
            std::cerr << "Could not start the BNO085 (try " << attempt << " of " << NANO_IMU_START_TRIES << "), retrying\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(NANO_START_RETRY_MS));
        }
    }
    if (!imuStarted) {
        std::cerr << "WARNING: the BNO085 didn't start after " << NANO_IMU_START_TRIES
                  << " tries, running without the IMU (odometry heading from the wheels only)\n";
    }

    // start main_ekf_ at the auton's first pose
    ekfLoop.start(startPose);

    autonomous.run();

    // stop the loop before the IMU it reads
    ekfLoop.stop();
    imu.stop();

    // write what's still queued now that the loop has stopped
    ekfLog.close();

    // give the link a few ticks to send the final stop
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    return 0;
}
