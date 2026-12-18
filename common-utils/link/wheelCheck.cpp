// Tracking wheel and drive IME check by hand, runs on the Nano with the brain disabled (#193).
//
//   wheel_check
//
// Opens the brain link with the same config as MPCController and prints how far each tracking wheel and
// each drive side has counted since it started, in inches as the brain reports them. Push the robot forward by
// hand, then sideways, and see which port counts which way. With the signs right the parallel wheel counts up
// driving forward and the perpendicular wheel counts up moving right, the same signs the odom EKF uses.
// Stop MPCController first, both can't open the link at once.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <optional>
#include <thread>
#include <vector>

#include "config/constants/driveConstants.hpp"
#include "config/constants/nanoConstants.hpp"
#include "config/constants/odomConstants.hpp"
#include "config/constants/tuningConstants.hpp"
#include "protocol/packets.hpp"
#include "protocol/serial.hpp"
#include "utils/helpers.hpp"

int main() {
    // Ctrl+C sets shutdownRequested() so the loop below ends and the link closes
    installShutdownHandlers();

    // open the link with the same port, baud, transport and device config as MPCController
    const SerialProtocol::Transport transport =
        NANO_LINK_USE_USB ? SerialProtocol::Transport::USB : SerialProtocol::Transport::RS485;
    SerialLink link(NANO_LINK_DEVICE, NANO_LINK_BAUD, NANO_DE_GPIO, packets::buildLinkConfig(), transport);

    // if the link doesn't open retry every NANO_START_RETRY_MS until it does or Ctrl+C is pressed
    while (!link.start()) {
        if (shutdownRequested()) {
            return 0;
        }
        std::fprintf(stderr, "Could not start the brain link, is MPCController still running? retrying\n");
        std::this_thread::sleep_for(std::chrono::milliseconds(NANO_START_RETRY_MS));
    }

    // ports and wheel diameters for the parallel (ODOM_PAR_WHEEL) and perpendicular (ODOM_PERP_WHEEL) slots
    const int ports[] = {PARALLEL_TRACKING_WHEEL_PORT, PERPENDICULAR_TRACKING_WHEEL_PORT};
    const double diameters[] = {PARALLEL_TRACKING_WHEEL_DIAMETER, PERPENDICULAR_TRACKING_WHEEL_DIAMETER};

    // inches of drive wheel travel per radian of motor output shaft, the same conversion odomInputs uses
    const double imeInPerRad = DRIVE_GEAR_RATIO * (DRIVE_WHEEL_DIAMETER_INCHES / 2.0);

    std::printf("Keep the brain disabled. Push the robot forward by hand, then sideways, and watch which wheel counts.\n"
                "parallel = port %d, perpendicular = port %d (negative = reversed). Ctrl+C to stop.\n",
                ports[0], ports[1]);

    // first sample with known positions, every printed distance is counted from it
    std::optional<SerialLink::Sample> base;

    // what the last skipped print was waiting for, printed once each time it changes
    const char* waitingFor = nullptr;

    // print every IMU_TURNS_PRINT_PERIOD_SEC until Ctrl+C
    Ticker ticker(IMU_TURNS_PRINT_PERIOD_SEC);
    while (!shutdownRequested()) {
        ticker.wait();

        // if there's no sample yet, its positions aren't known or it's missing a wheel or drive group skip this print
        const std::optional<SerialLink::Sample> sample = link.latestSample();
        const char* missing = nullptr;
        if (!sample) {
            missing = "no data from the brain yet, is the robot program running on it?";
        }
        else if (!sample->positionsKnown) {
            missing = "the brain sends data but hasn't confirmed the link config, is its program built from the same "
                      "branch as the Nano's?";
        }
        else if (sample->wheelRad.size() <= static_cast<size_t>(std::max(ODOM_PAR_WHEEL, ODOM_PERP_WHEEL))) {
            missing = "the brain doesn't report both tracking wheels";
        }
        else if (sample->imeRad.size() <= static_cast<size_t>(std::max(ODOM_LEFT_GROUP, ODOM_RIGHT_GROUP))) {
            missing = "the brain doesn't report both drive sides";
        }

        // if something is missing say what once and skip this print
        if (missing != nullptr) {
            if (missing != waitingFor) {
                std::printf("waiting: %s\n", missing);
                std::fflush(stdout);
                waitingFor = missing;
            }
            continue;
        }
        waitingFor = nullptr;

        // if there's no base yet or the brain restarted its counts (a new positionEpoch) start over from this sample
        if (!base || base->positionEpoch != sample->positionEpoch) {
            base = sample;
            std::printf("\ncounting from here\n");
            continue;
        }

        // tracking wheels: angle turned since the base times the wheel radius gives inches rolled, the parallel wheel
        // uses PARALLEL_TRACKING_WHEEL_DIAMETER_BACK if it's behind the base
        const double parRad = sample->wheelRad[ODOM_PAR_WHEEL] - base->wheelRad[ODOM_PAR_WHEEL];
        const double par = parRad * (parRad >= 0.0 ? diameters[0] : PARALLEL_TRACKING_WHEEL_DIAMETER_BACK) / 2.0;
        const double perp = (sample->wheelRad[ODOM_PERP_WHEEL] - base->wheelRad[ODOM_PERP_WHEEL]) * diameters[1] / 2.0;

        // drive sides: motor shaft angle turned since the base times imeInPerRad gives inches of wheel travel
        const double left = (sample->imeRad[ODOM_LEFT_GROUP] - base->imeRad[ODOM_LEFT_GROUP]) * imeInPerRad;
        const double right = (sample->imeRad[ODOM_RIGHT_GROUP] - base->imeRad[ODOM_RIGHT_GROUP]) * imeInPerRad;

        // write over the same line each time, padded so a shorter line doesn't leave old characters behind
        std::printf("\rport %d (par) %+7.2f in   port %d (perp) %+7.2f in   left drive %+7.2f in   right drive %+7.2f in   ",
                    ports[0], par, ports[1], perp, left, right);
        std::fflush(stdout);
    }

    // end the running line before the shell prompt
    std::printf("\n");
    return 0;
}
