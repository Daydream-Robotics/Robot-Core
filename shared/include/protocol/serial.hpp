/**
 * @file serial.hpp
 * @brief link layer for the V5 Brain ⇄ Jetson Nano serial link
 *
 * runs the protocol's behavior on top of SerialProtocol
 * both sides compile the same file. the build selects the Brain or Nano half
 *
 * each side runs one global reader and one global writer:
 * - Brain: the writer sends state every tick, the reader applies config and command.
 * - Nano: the reader takes state and log, the writer replies to each state
 */
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include <initializer_list>

#include "config/constants/driveConstants.hpp"
#include "config/constants/mechanismConstants.hpp"
#include "config/constants/odomConstants.hpp"
#include "config/robotDrive.hpp"
#include "protocol/packets.hpp"
#include "protocol/serialProtocol.hpp"

#ifdef __v5_brain__
    #include "pros/adi.hpp"
    #include "pros/misc.hpp"
    #include "pros/motor_group.hpp"
    #include "pros/rotation.hpp"
    #include "pros/rtos.hpp"
#endif

#ifdef __jetson_nano__
    #include <chrono>
    #include <condition_variable>
    #include <deque>
    #include <functional>
    #include <mutex>
    #include <string>
    #include <thread>
#endif

/*
 * built-in config, shared by the brain and the Nano
 *
 * the brain applies it at boot, and the Nano passes the same bytes to
 * SerialLink. A config only goes out when the Nano's copy
 * differs from what the brain is running
 *
 * its configId is computed from the config's bytes so ids are 
 * automatically generated,
 */
namespace packets {
    /// @brief group packet slot of one of RobotDrive's motor groups
    /// the drive groups come first in the config, in RobotDrive's group order (see mpc/drivetrain.hpp):
    /// diff L, R / X FL, FR, BL, BR / H L, R, strafe
    constexpr uint8_t driveSlot(std::size_t group) { return static_cast<uint8_t>(group); }
    constexpr uint8_t DRIVE_GROUPS = static_cast<uint8_t>(RobotDrive::N_GROUPS); ///< number of drive groups in the config
    constexpr uint8_t CASCADE_SLOT = DRIVE_GROUPS; ///< group packet slot of the cascade motors, after the drive groups
    constexpr uint8_t TOGGLE_SLOT = DRIVE_GROUPS + 1; ///< group packet slot of the toggle motor
    constexpr uint8_t CLAW_SLOT = DRIVE_GROUPS + 2; ///< group packet slot of the claw motor
    constexpr uint8_t MECHANISM_GROUPS = 3; ///< number of mechanism groups in the config, after the drive groups
    constexpr uint8_t PARALLEL_WHEEL_SLOT = 0; ///< rotation packet slot of the parallel tracking wheel
    constexpr uint8_t PERPENDICULAR_WHEEL_SLOT = 1; ///< rotation packet slot of the perpendicular tracking wheel

    /**
     * @brief ADI mask bit for one of the brain's own ports
     *
     * @param port Brain ADI port, 'A'–'H'
     * @return uint16_t the bit for that slot
     */
    constexpr uint16_t adiBit(char port) {
        return static_cast<uint16_t>(1u << (port - 'A'));
    }

    /**
     * @brief one motor group
     *
     * @param ports smart ports, negative = reversed. 1–MAX_MOTORS of them
     * @param gearset the motors' cartridge
     * @param brakeMode how the group stops
     * @return GroupCfg the group, with nMotors set from the port count
     */
    inline GroupCfg motorGroup(std::initializer_list<int8_t> ports, Gearset gearset, BrakeMode brakeMode) {
        GroupCfg group{};
        group.nMotors = static_cast<uint8_t>(ports.size());
        group.gearset = static_cast<uint8_t>(gearset);
        group.brakeMode = static_cast<uint8_t>(brakeMode);
        std::size_t i = 0;
        for (int8_t port : ports) {
            if (i < MAX_MOTORS) {
                group.ports[i++] = port;
            }
        }
        return group;
    }

    /**
     * @brief one blue-cartridge drive group that brakes when stopped, the brain sets it back to coast in driver control
     *
     * @param ports smart ports, negative = reversed. 1–MAX_MOTORS of them
     * @return GroupCfg the group, with nMotors set from the port count
     */
    inline GroupCfg driveGroup(std::initializer_list<int8_t> ports) {
        return motorGroup(ports, Gearset::BLUE, BrakeMode::BRAKE);
    }

    /**
     * @brief the mechanism groups, in slot order (CASCADE_SLOT, TOGGLE_SLOT, CLAW_SLOT)
     *
     * green motors that brake when stopped, the same as the brain's own Cascade, Toggle and Claw set
     *
     * @return std::array<GroupCfg, MECHANISM_GROUPS> one group per slot
     */
    inline std::array<GroupCfg, MECHANISM_GROUPS> mechanismGroupConfigs() {
        return {motorGroup(CASCADE_PORTS, Gearset::GREEN, BrakeMode::BRAKE),
                motorGroup({static_cast<int8_t>(TOGGLE_PORT)}, Gearset::GREEN, BrakeMode::BRAKE),
                motorGroup({static_cast<int8_t>(CLAW_PORT)}, Gearset::GREEN, BrakeMode::BRAKE)};
    }

    /**
     * @brief a drive's motor groups, in its group order (slot order)
     *
     * @tparam Drive drivetrain, normally RobotDrive
     * @return std::array<GroupCfg, Drive::N_GROUPS> one group per drive group
     */
    template<class Drive>
    inline std::array<GroupCfg, Drive::N_GROUPS> driveGroupConfigs() {
        if constexpr (Drive::MODE == kinematics::DriveMode::DIFF) {
            return {driveGroup(LEFT_DRIVE_WHEEL_PORTS), driveGroup(RIGHT_DRIVE_WHEEL_PORTS)};
        }
        else if constexpr (Drive::MODE == kinematics::DriveMode::X) {
            return {driveGroup(XDRIVE_FL_PORTS), driveGroup(XDRIVE_FR_PORTS), driveGroup(XDRIVE_BL_PORTS), driveGroup(XDRIVE_BR_PORTS)};
        }
        else {
            return {driveGroup(HDRIVE_LEFT_PORTS), driveGroup(HDRIVE_RIGHT_PORTS), driveGroup(HDRIVE_STRAFE_PORTS)};
        }
    }

    /**
     * @brief builds the robot's built-in config payload
     *
     * the configId comes from the rest of the payload, so it changes
     * whenever the config does
     *
     * @return std::vector<uint8_t> config payload: fixed part, groups, then rotations
     */
    inline std::vector<uint8_t> buildLinkConfig() {
        constexpr uint8_t GROUPS = DRIVE_GROUPS + MECHANISM_GROUPS;
        constexpr uint8_t ROTATIONS = 2;
        std::vector<uint8_t> config(configSize(GROUPS, ROTATIONS));
        PayloadWriter writer{config.data()};

        ConfigFixed fixed{};
        fixed.statePeriodMs = 10;
        fixed.watchdogMs = 100;
        fixed.nGroups = GROUPS;
        fixed.nRotations = ROTATIONS;
        // no expander, so only the brain's ports A–H can be used
        fixed.adiExpanderPort = 0;
        // no ADI outputs are used
        fixed.adiOutEnable = 0;
        writer.put(fixed);

        // drive groups, in slot order
        for (const GroupCfg& group : driveGroupConfigs<RobotDrive>()) {
            writer.put(group);
        }
        // mechanism groups, in slot order
        for (const GroupCfg& group : mechanismGroupConfigs()) {
            writer.put(group);
        }

        // tracking wheels, in slot order, a negative port is sent as the port with the reversed bit
        for (const int port : {PARALLEL_TRACKING_WHEEL_PORT, PERPENDICULAR_TRACKING_WHEEL_PORT}) {
            writer.put(RotationCfg{static_cast<uint8_t>(port < 0 ? -port : port), port < 0 ? uint8_t{1} : uint8_t{0}});
        }

        // configId (byte 0) = CRC of everything after it
        uint16_t crc = SerialProtocol::crc16(config.data() + 1, config.size() - 1);
        config[0] = static_cast<uint8_t>(crc % 255 + 1);
        return config;
    }
}

/**
 * @brief runs one side of the brain ⇄ Nano link
 *
 * create one global instance per side and call start() once
 */
class SerialLink {
public:
    #ifdef __jetson_nano__
    /// @brief one decoded state, with positions rebuilt from the deltas
    struct Sample {
        int64_t tNanoUs = 0; ///< when the brain sampled, on the Nano's steady_clock, in µs
        uint16_t stateSeq = 0; ///< StateFixed::stateSeq
        std::vector<double> imeRad; ///< per group: cumulative IME position within positionEpoch, radians
        std::vector<double> wheelRad; ///< per tracking wheel: cumulative position within positionEpoch, radians
        std::vector<double> imeStepRad; ///< per group: change since the previous Sample, radians
        std::vector<double> wheelStepRad; ///< per tracking wheel: change since the previous Sample, radians
        std::vector<double> positionDeg; ///< per group: IME position on the motors' own zero (GroupState::positionDeg), degrees, NaN if no motor read. unlike imeRad it doesn't restart with the config, so it's the frame POSITION commands use
        bool positionsKnown = true; ///< false when the delta base wasn't found, the steps are then 0
        uint32_t positionEpoch = 0; ///< goes up each time the positions restart or shift (brain reboot, config change, or lost delta base), compare imeRad and wheelRad only within one epoch
        std::vector<float> omegaRadS; ///< per group: output shaft speed, rad/s
        std::vector<uint8_t> groupFlags; ///< per group: packets::fault bits
        std::vector<uint8_t> wheelFlags; ///< per tracking wheel: packets::fault bits
        uint8_t status = 0; ///< packets::status bits
        uint8_t lastRequestId = 0; ///< last one-shot request the brain ran
        uint8_t lastError = 0; ///< packets::Error
        uint16_t batteryMv = 0; ///< battery voltage
        int8_t ctrlAxes[4] = {}; ///< master controller LX, LY, RX, RY
        uint16_t ctrlButtons = 0; ///< master controller buttons, see StateFixed::ctrlButtons
        uint16_t rxErrors = 0; ///< frames the brain dropped. wraps
        uint8_t tuningId = 0; ///< StateFixed::tuningId, the TuningId armed on the brain's screen
    };

    /// @brief one command as it was sent to the brain
    struct SentCommand {
        int64_t tUs = 0; ///< when it started going out, on the Nano's steady_clock, in µs
        uint16_t cmdSeq = 0; ///< CommandFixed::cmdSeq
        std::vector<packets::GroupCmd> groups; ///< every group's command, by slot
    };

    std::atomic<uint32_t> skippedReplies{0}; ///< ticks where the reply couldn't start within REPLY_START_MAX_US
    std::atomic<uint32_t> unknownBases{0}; ///< states whose delta base wasn't in the history
    #endif

    #ifdef __v5_brain__
    /// @brief what the brain has heard from the Nano, for the status screen
    struct NanoHealth {
        bool heard = false; ///< a valid frame came from the Nano since start()
        uint32_t frameAgeMs = 0; ///< ms since the last valid frame from the Nano. 0 if none yet
        bool haveStatus = false; ///< a status came from the Nano since start()
        uint32_t statusAgeMs = 0; ///< ms since the last status. 0 if none yet
        packets::NanoStatus status{}; ///< the last status
        bool quiet = false; ///< driver control with the robot enabled, no state goes out so the Nano doesn't reply
    };

    /**
     * @brief creates the link with nothing open until start()
     *
     * @param port smart port wired to the RS-485 transceiver
     * @param baud link baud rate, e.g. 921600
     * @param config built-in config payload, applied by start(). normally packets::buildLinkConfig()
     * @param transport RS485 (the default) or USB. over USB, `port` and `baud` are ignored
     */
    SerialLink(uint8_t port, int32_t baud, std::vector<uint8_t> config,
               SerialProtocol::Transport transport = SerialProtocol::Transport::RS485);
    #endif

    #ifdef __jetson_nano__
    /**
     * @brief creates the link. nothing is opened until start()
     *
     * @param port UART device: "/dev/ttyTHS1" for RS-485, or "/dev/ttyACM1" for the brain's USB port
     * @param baud link baud rate, e.g. 921600. over USB any supported rate works
     * @param deGpio sysfs GPIO wired to the transceiver's DE and /RE pins. -1 = auto-direction transceiver or USB
     * @param config config payload to apply on the brain, built with packets::PayloadWriter.
     *        its configId must not be 0
     * @param transport RS485 (the default) or USB. over USB, time sync skips the airtime correction
     */
    SerialLink(const char* port, int32_t baud, int deGpio, std::vector<uint8_t> config,
               SerialProtocol::Transport transport = SerialProtocol::Transport::RS485);
    #endif

    /// @brief stops the reader and writer
    ~SerialLink();

    SerialLink(const SerialLink&) = delete;
    SerialLink& operator=(const SerialLink&) = delete;

    /**
     * @brief opens the port and starts the reader and writer
     *
     * Brain: call it from initialize(). it applies the built-in config, then
     * starts sending state. the Nano only sends config if its config differs
     *
     * @return bool false if the port couldn't be opened (Nano: or the baud or config is invalid)
     */
    bool start();

    #ifdef __v5_brain__
    /**
     * @brief queues a line of text for the Nano. sent as log, at most one per tick, in every mode including driver control
     *
     * safe to call from any task. text past MAX_LOG_TEXT is cut off, and the
     * line is dropped if LOG_QUEUE_SIZE lines are already waiting
     *
     * @param level log level, passed through to the Nano as-is
     * @param format printf-style format string
     */
    void log(uint8_t level, const char* format, ...);

    /**
     * @brief sets whether the Nano drives the motors and pneumatics
     *
     * true (the default): the Nano drives them through command, for autonomous.
     * false: brain code drives them, for driver control. switching to false sends
     * the Nano a one-line log notice. after that, while the robot is enabled, the
     * link goes quiet: no state, so no command. log lines from log() still go out.
     * while the robot is disabled the link runs normally either way
     *
     * @param enabled true = the Nano is in control
     */
    void setNanoControl(bool enabled);

    /**
     * @brief sets the tuning routine sent to the Nano in every state, run by the Nano in the next autonomous
     *
     * safe to call from any task
     *
     * @param id TuningId value. 0 = none, the Nano runs the paths
     */
    void setTuningId(uint8_t id);

    /**
     * @brief Sets the alliance sent to the Nano in every state, the Nano picks the red or blue routine with it.
     *
     * Safe to call from any task.
     *
     * @param alliance Alliance picked on the screen.
     */
    void setAlliance(packets::Alliance alliance);

    /**
     * @brief what the brain has heard from the Nano: when the last frame and status came, and the last status
     *
     * safe to call from any task
     *
     * @return NanoHealth the link and status ages and the last status
     */
    NanoHealth nanoHealth() const;
    #endif

    #ifdef __jetson_nano__
    /**
     * @brief sets the function that builds the status sent to the brain every NANO_STATUS_PERIOD_MS
     *
     * it runs on the writer thread right after a command goes out, so keep it short. safe to call at any time,
     * and once it returns the old function isn't running and doesn't run again
     *
     * @param source returns the Nano's current status. empty (nullptr) sends no status
     */
    void setStatusSource(std::function<packets::NanoStatus()> source);

    /**
     * @brief Keeps trying to open the brain link until it opens or stopRequested returns true.
     *
     * @param stopRequested Optional predicate checked between retries; returning true aborts startup.
     * @return bool True once open, false if stopRequested returned true first.
     */
    bool startWithRetry(const std::function<bool()>& stopRequested = {});

    /**
     * @brief sets a group's command. sent in every command until changed
     *
     * @param slot group slot, the group's index in config
     * @param mode how `value` and `aux` are read
     * @param value see packets::GroupMode
     * @param aux max rpm in position mode. unused otherwise
     */
    void setGroup(uint8_t slot, packets::GroupMode mode, float value, int16_t aux = 0);

    /**
     * @brief sets an ADI output. re-sent in every command from then on
     *
     * @param slot ADI slot, 0–7 brain A–H, 8–15 expander A–H
     * @param on logical state. the brain applies adiActiveLow
     */
    void setAdi(uint8_t slot, bool on);

    /**
     * @brief starts a one-shot request. replaces any request still in flight
     *
     * @param type what to run
     * @param target group slot for GROUP_TARE. unused for CONTROLLER_RUMBLE
     * @param value pattern index for CONTROLLER_RUMBLE. unused for GROUP_TARE
     * @return uint8_t the requestId. pass it to requestDone()
     */
    uint8_t request(packets::Request type, uint8_t target, float value = 0);

    /**
     * @brief whether the brain has run a request
     *
     * @param id id returned by request()
     * @return bool true once the brain echoes the id in StateFixed::lastRequestId
     */
    bool requestDone(uint8_t id) const;

    /**
     * @brief registers a callback that runs on every new Sample
     *
     * it runs on the reader thread, so keep it short or hand off to another
     * thread. calling any other SerialLink function from it is fine
     *
     * @param callback called with each Sample
     */
    void onSample(std::function<void(const Sample&)> callback);

    /**
     * @brief returns the most recent Sample
     *
     * @return std::optional<Sample> the Sample, or std::nullopt before the first one
     */
    std::optional<Sample> latestSample() const;

    /**
     * @brief The alliance picked on the brain's screen, from the latest state.
     *
     * @return packets::Alliance BLUE if the latest state says blue, RED otherwise or before the first state.
     */
    packets::Alliance alliance() const;

    /**
     * @brief takes the commands sent since the last call, oldest first. keeps at most SENT_COMMANDS_MAX, dropping
     * the oldest
     *
     * @return std::vector<SentCommand> the commands, empty if none were sent
     */
    std::vector<SentCommand> takeSentCommands();

    /**
     * @brief whether state is arriving
     *
     * @return bool false if no state arrived in the last 5 state periods
     */
    bool linkUp() const;

    /**
     * @brief when the latest state arrived
     *
     * @return int64_t Nano µs (utils::nowUs()), 0 if no state ever arrived
     */
    int64_t lastStateUs() const { return m_lastStateUs; }
    #endif

private:
    #ifdef __v5_brain__
    static constexpr size_t HISTORY_SIZE = 8; ///< state snapshots kept for moving the delta base
    static constexpr size_t LOG_QUEUE_SIZE = 8; ///< log lines waiting to be sent
    static constexpr size_t MAX_CHANNELS = packets::MAX_GROUPS + packets::MAX_ROTATIONS; ///< delta channels: groups, then rotations

    /// @brief one configured motor group
    struct Group {
        std::unique_ptr<pros::MotorGroup> motors; ///< the group's motors
        std::vector<double> lastPos; ///< per motor: last good position, degrees
        std::vector<bool> lastValid; ///< per motor: whether the last read worked
        std::vector<bool> present; ///< per motor: plugged in at the last check, a motor that comes back is set up again
        double accumRad = 0; ///< averaged IME position since config, radians
        bool counted = false; ///< at least one motor's change went into accumRad this tick
        double positionDeg = 0; ///< averaged IME position on the motors' own zero this tick, degrees, NaN if none read
        bool missing = false; ///< no port has a motor. checked at config and every state
        pros::MotorGears gears = pros::MotorGears::green; ///< cartridge, resent when a motor comes back
        pros::MotorBrake brake = pros::MotorBrake::coast; ///< brake mode, resent when a motor comes back
    };

    /// @brief one configured tracking wheel
    struct Wheel {
        std::unique_ptr<pros::Rotation> sensor; ///< the rotation sensor
        double last = 0; ///< last good raw reading, radians
        bool hasLast = false; ///< true once a good reading has been stored (cleared while missing)
        bool readFailed = true; ///< the last read failed, or there was none yet
        double accumRad = 0; ///< position since config, radians. only good-to-good read changes are added
        bool reversed = false; ///< RotationCfg bit0, resent when the sensor comes back
        bool missing = false; ///< no rotation sensor on the port. checked at config and every state
    };

    /// @brief every channel's position at one state
    struct Snapshot {
        uint16_t seq = 0; ///< stateSeq. 0 = config origin, or an empty slot
        double ch[MAX_CHANNELS] = {}; ///< groups, then rotations, radians
    };

    /// @brief one queued log line
    struct LogEntry {
        uint8_t level = 0; ///< log level
        uint8_t length = 0; ///< text bytes, 1–MAX_LOG_TEXT
        char text[packets::MAX_LOG_TEXT + 1] = {}; ///< text, +1 for vsnprintf's terminator
    };

    /// @brief reader task: applies every config and command as it arrives and stores each status
    void readerLoop();

    /// @brief writer task: every tick, checks the watchdog, samples, sends one log if queued, then state. in driver control only the log
    void writerLoop();

    /**
     * @brief validates a config and, if valid, rebuilds every device
     *
     * @param payload config payload. its size was already checked by SerialProtocol
     * @param size payload size in bytes
     * @return packets::Error NONE if applied or already applied, otherwise why it was rejected
     */
    packets::Error applyConfig(const uint8_t* payload, uint16_t size);

    /**
     * @brief validates a command and applies it to the groups, the ADI outputs and the delta base
     *
     * @param payload command payload. its size was already checked by SerialProtocol
     * @param size payload size in bytes
     * @return packets::Error NONE if applied, otherwise why it was rejected
     */
    packets::Error applyCommand(const uint8_t* payload, uint16_t size);

    /**
     * @brief runs a one-shot request
     *
     * @param command command carrying the request
     * @return packets::Error NONE, or REQ_TARGET / REQ_TYPE / REQ_DEVICE / RANGE
     */
    packets::Error runRequest(const packets::CommandFixed& command);

    /**
     * @brief reads every channel's current position
     *
     * @param channels filled with groups then rotations, radians. must hold MAX_CHANNELS
     */
    void sampleChannels(double* channels);

    /**
     * @brief trips when no valid command has arrived for watchdogMs, counted from the config if none since
     *
     * sets packets::status::WATCHDOG in any mode, but only brakes every group
     * (once) during autonomous. in driver control the groups are left alone
     */
    void checkWatchdog();

    /**
     * @brief updates Group::missing, Wheel::missing and m_expanderMissing from what is plugged in now
     *
     * a device that comes back gets its settings again, since settings sent
     * while it was gone never reached it: a group's cartridge, encoder units and
     * brake mode, a rotation sensor's direction, or the expander's outputs at their current level
     */
    void checkDevices();

    /**
     * @brief builds StateFixed::status
     *
     * @return uint8_t packets::status bits
     */
    uint8_t statusBits();


    /**
     * @brief copies the master controller's axes and buttons into state
     *
     * @param fixed state fixed part to fill
     */
    void readController(packets::StateFixed& fixed);

    /// @brief sends the oldest queued log line, if any
    void flushOneLog();

    /**
     * @brief whether the link is quiet: Nano control is off and the robot is enabled (driver control)
     *
     * @return bool true = send no state (log lines still go out)
     */
    bool linkQuiet() const;

    SerialProtocol m_serial; ///< framing and the smart port
    uint8_t m_linkPort; ///< smart port of the link. no device may use it
    int32_t m_baud; ///< link baud rate
    SerialProtocol::Transport m_transport; ///< what the link runs over
    pros::Controller m_controller; ///< master controller, read into every state
    std::unique_ptr<pros::Task> m_readerTask; ///< runs readerLoop()
    std::unique_ptr<pros::Task> m_writerTask; ///< runs writerLoop()

    pros::Mutex m_mutex; ///< guards the device and delta state below
    std::vector<Group> m_groups; ///< configured groups, by slot
    std::vector<Wheel> m_wheels; ///< configured tracking wheels, by slot
    std::array<std::unique_ptr<pros::adi::DigitalOut>, packets::MAX_ADI> m_adi; ///< ADI outputs by slot. null = not enabled
    uint16_t m_adiEnable = 0; ///< ConfigFixed::adiOutEnable
    uint16_t m_adiActiveLow = 0; ///< ConfigFixed::adiActiveLow
    uint16_t m_adiLevel = 0; ///< physical level last set on each enabled output, by slot
    uint8_t m_expanderPort = 0; ///< ConfigFixed::adiExpanderPort. 0 = none
    bool m_expanderMissing = false; ///< the configured ADI expander isn't plugged in. checked at config and every state
    std::array<Snapshot, HISTORY_SIZE> m_history; ///< recent state snapshots, by stateSeq % HISTORY_SIZE
    Snapshot m_base; ///< what the deltas are measured from
    uint8_t m_configId = 0; ///< applied config. 0 = not configured
    uint8_t m_statePeriodMs = 10; ///< state interval
    uint16_t m_watchdogMs = 100; ///< watchdog timeout
    uint16_t m_stateSeq = 1; ///< stateSeq of the next state. never 0
    uint16_t m_lastCmdSeq = 0; ///< cmdSeq of the last command applied
    uint8_t m_lastRequestId = 0; ///< id of the last request run
    packets::Error m_lastError = packets::Error::NONE; ///< latest error since the previous state
    bool m_haveCmd = false; ///< a valid command arrived since the config was applied
    bool m_watchdogTripped = false; ///< no valid command for watchdogMs
    bool m_watchdogBraked = false; ///< the watchdog has braked the groups since it tripped
    bool m_booted = true; ///< no valid command since the program started. reported as status::BOOTED
    std::vector<uint8_t> m_bootConfig; ///< built-in config payload, applied by start()
    uint32_t m_cmdRxUs = 0; ///< when the last valid command arrived, pros::c::micros()
    uint32_t m_cmdRxMs = 0; ///< when the last valid command arrived, or the config was applied if none since, pros::millis()

    std::atomic<bool> m_nanoControl{true}; ///< the Nano drives the motors and pneumatics. see setNanoControl()
    std::atomic<int8_t> m_clawLimitOut{-1}; ///< 1 if the claw has the out current limit from a command, 0 the normal one, -1 not set since the Nano took control
    std::atomic<uint8_t> m_tuningId{0}; ///< StateFixed::tuningId. see setTuningId()
    std::atomic<uint8_t> m_alliance{0}; ///< StateFixed::alliance. see setAlliance()

    pros::Mutex m_logMutex; ///< guards the log queue
    std::array<LogEntry, LOG_QUEUE_SIZE> m_logQueue; ///< ring buffer of queued lines
    size_t m_logHead = 0; ///< index of the oldest queued line
    size_t m_logCount = 0; ///< lines queued

    std::atomic<bool> m_heardNano{false}; ///< a valid frame came from the Nano since start()
    std::atomic<uint32_t> m_nanoRxMs{0}; ///< when the last valid frame from the Nano arrived, pros::millis()
    std::atomic<bool> m_haveStatus{false}; ///< a status came from the Nano since start()
    std::atomic<uint32_t> m_statusRxMs{0}; ///< when the last status arrived, pros::millis()
    mutable pros::Mutex m_statusMutex; ///< guards m_status, so the screen never gets a pose from two statuses
    packets::NanoStatus m_status{}; ///< the last status
    #endif

    #ifdef __jetson_nano__
    using Clock = std::chrono::steady_clock;

    static constexpr size_t POS_HISTORY_SIZE = 128; ///< received positions kept, by stateSeq, covers a gap up to ODOM_INPUT_STALL_DT
    static constexpr size_t CMD_TIMES_SIZE = 64; ///< command send times kept, by cmdSeq
    static constexpr int CONFIG_RETRY_TICKS = 20; ///< ticks between config resends
    static constexpr int LINK_DOWN_PERIODS = 5; ///< state periods without state before the link is down
    static constexpr int64_t SYNC_WINDOW_US = 1000000; ///< how long time-sync samples are kept

    /// @brief rebuilt positions at one received state
    struct PosEntry {
        uint16_t seq = 0; ///< stateSeq. 0 = empty slot
        std::vector<double> pos; ///< groups, then rotations, radians
    };

    /// @brief one NTP-style time-sync measurement
    struct SyncSample {
        int64_t t3; ///< when the state arrived, Nano µs
        int64_t rtt; ///< round trip minus the brain's hold time, µs
        int64_t offset; ///< brain clock − Nano clock, µs
    };

    /// @brief reader thread: takes state and log, wakes the writer on each state
    void readerLoop();

    /// @brief writer thread: after each state, waits GUARD_US and sends config or the latest command, then a status every NANO_STATUS_PERIOD_MS
    void writerLoop();

    /**
     * @brief decodes a STATE: session tracking, request echo, time sync, positions, then publishes a Sample
     *
     * @param frame the state frame
     * @param end when the reader got the end of the frame
     */
    void handleState(const SerialProtocol::Frame& frame, Clock::time_point end);

    /**
     * @brief prints a log line to stderr
     *
     * @param frame the log frame
     */
    void handleLog(const SerialProtocol::Frame& frame);

    /**
     * @brief adds a time-sync measurement if this state closes a new round trip
     *
     * @param fixed state fixed part
     * @param stateBytes state payload size in bytes
     * @param t3 when the state arrived, Nano µs
     * @return int64_t when the brain sampled, on the Nano clock, µs
     */
    int64_t syncTime(const packets::StateFixed& fixed, uint16_t stateBytes, int64_t t3);

    /// @brief forgets everything tied to the brain's previous program run
    void resetBrainSession();

    /// @brief restarts positions from the config origin
    void resetPositions();

    SerialProtocol m_serial; ///< framing and the UART
    std::string m_device; ///< UART device path
    int32_t m_baud; ///< link baud rate
    SerialProtocol::Transport m_transport; ///< what the link runs over
    int m_deGpio; ///< DE GPIO, -1 = none
    std::vector<uint8_t> m_config; ///< config payload
    uint8_t m_myConfigId = 0; ///< configId inside `m_config`
    uint8_t m_nGroups = 0; ///< group count inside `m_config`
    uint8_t m_statePeriodMs = 10; ///< state period inside `m_config`

    std::atomic<bool> m_running{false}; ///< cleared to stop both threads
    std::thread m_reader; ///< runs readerLoop()
    std::thread m_writer; ///< runs writerLoop()

    std::mutex m_replyMutex; ///< guards the reply handoff
    std::condition_variable m_replyCv; ///< wakes the writer on each state
    Clock::time_point m_stateEnd; ///< end of the latest state
    bool m_statePending = false; ///< a state arrived that the writer hasn't replied to

    std::mutex m_commandMutex; ///< guards the command mailbox
    packets::CommandFixed m_commandFixed{}; ///< latest command fixed part, minus the sequence fields
    std::vector<packets::GroupCmd> m_groupCmds; ///< latest command per group
    uint8_t m_nextRequestId = 0; ///< last requestId handed out
    uint16_t m_cmdSeq = 0; ///< cmdSeq of the last command sent. writer only

    std::atomic<uint8_t> m_brainConfigId{0}; ///< StateFixed::configId of the latest state
    std::atomic<uint8_t> m_brainAlliance{0}; ///< StateFixed::alliance of the latest state
    bool m_brainBooted = false; ///< status::BOOTED of the latest state. reader thread only
    std::atomic<uint8_t> m_brainRequestId{0}; ///< StateFixed::lastRequestId of the latest state
    std::atomic<uint16_t> m_ackStateSeq{0}; ///< newest stateSeq recorded, sent as COMMAND::ackStateSeq
    std::atomic<int64_t> m_lastStateUs{0}; ///< when the latest state arrived, Nano µs. 0 = never
    std::array<std::atomic<int64_t>, CMD_TIMES_SIZE> m_cmdSentUs{}; ///< command send times by cmdSeq % CMD_TIMES_SIZE

    // reader thread only
    std::array<PosEntry, POS_HISTORY_SIZE> m_posHistory; ///< rebuilt positions by stateSeq % POS_HISTORY_SIZE
    std::vector<double> m_lastPos; ///< positions at the previous Sample. empty = none yet
    uint32_t m_positionEpoch = 0; ///< bumped by resetPositions(), copied into each Sample
    std::deque<SyncSample> m_syncWindow; ///< time-sync samples from the last SYNC_WINDOW_US
    int64_t m_bestOffset = 0; ///< offset of the best recent sample
    bool m_haveOffset = false; ///< m_bestOffset is valid
    uint16_t m_lastSyncedCmd = 0; ///< cmdSeq of the last command used for time sync
    uint32_t m_lastBrainTUs = 0; ///< previous StateFixed::tUs, for unwrapping
    int64_t m_brainTimeHigh = 0; ///< wraps of StateFixed::tUs so far, × 2^32
    bool m_haveBrainTime = false; ///< m_lastBrainTUs is valid

    mutable std::mutex m_sampleMutex; ///< guards m_latest and m_callbacks
    std::optional<Sample> m_latest; ///< most recent Sample
    std::vector<std::function<void(const Sample&)>> m_callbacks; ///< onSample() callbacks

    static constexpr std::size_t SENT_COMMANDS_MAX = 64; ///< sent commands kept until takeSentCommands()
    std::mutex m_sentMutex; ///< guards m_sent
    std::deque<SentCommand> m_sent; ///< commands sent since the last takeSentCommands(), oldest first

    std::mutex m_statusMutex; ///< guards m_statusSource, held while it runs
    std::function<packets::NanoStatus()> m_statusSource; ///< builds each status, empty = no status sent. see setStatusSource()
    Clock::time_point m_lastStatusSent{}; ///< when the last status went out. writer only
    #endif
};
