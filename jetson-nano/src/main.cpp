#include <chrono>
#include <iostream>
#include <optional>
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
    EkfLoop ekfLoop(link, imu);

    // motion controllers (tuning in config/constants.h).
    MPC mpc;
    
    // main_ekf_'s pose in the field frame for the MPC
    PathFollower pathFollower(mpc, link, [&ekfLoop]() -> std::optional<Pose> {
        const int64_t nowUs = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();

        const std::optional<StampedPose> stamped = ekfLoop.mainPose(nowUs);
        // unhealthy or not started yet
        if (!stamped) {
            return std::nullopt;
        }

        // should stay under one EKF cycle
        const int64_t ageUs = nowUs - stamped->tUs;
        if (ageUs > EKF_POSE_MAX_AGE_US) {
            std::cerr << "EKF pose is " << ageUs << " us old, over the " << EKF_POSE_MAX_AGE_US << " us limit\n";
        }

        return stamped->pose;
    });
    Autonomous autonomous(pathFollower, link, paths, pathFlags);

    if (!link.start()) {
        std::cerr << "Could not start the brain link\n";
        return 1;
    }
    installShutdownHandlers();

    if (!imu.start()) {
        std::cerr << "Could not start the BNO085\n";
        return 1;
    }

    ekfLoop.start(startPose);

    autonomous.run();

    ekfLoop.stop();
    imu.stop();

    // give the link a few ticks to send the final stop
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    return 0;
}
