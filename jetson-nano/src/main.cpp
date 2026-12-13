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

    // loads the static map, declared before ekfLoop so its pose buffer outlives the EKF's callbacks
    LidarLocalization lidar;
    EkfLoop ekfLoop(link, imu, &ekfLog);
    // subscribes the pose buffer and builds the pipeline, before ekfLoop.start() so it sees every pose and the start reset
    lidar.attach(ekfLoop.dualEkf());

    // main_ekf_'s pose drives the MPC, each auton start reseeds main_ekf_ at the start pose
    MPC mpc;
    PathFollower pathFollower(mpc, link, ekfLoop.poseSource());
    Autonomous autonomous(pathFollower, link, paths, pathFlags, ekfLoop.resetCallback());

    installShutdownHandlers();
    if (!link.startWithRetry(shutdownRequested) || !imu.startWithRetry(shutdownRequested)) {
        return 0;
    }

    ekfLoop.start(startPose); // main_ekf_ at the auton's first pose
    lidar.start();            // drivers and registration thread, prints whether it's on and why not

    autonomous.run();

    // feeders before what they feed: LiDAR before the EKF, the EKF before the IMU, then flush the log
    lidar.stop();
    ekfLoop.stop();
    imu.stop();
    ekfLog.close();

    // give the link a few ticks to send the final stop
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    return 0;
}
