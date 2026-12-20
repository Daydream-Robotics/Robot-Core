/**
 * @file packets.hpp
 * @brief wire format for the V5 Brain ⇄ Jetson Nano serial protocol
 *
 * both the brain and the Nano compile it, so it must 
 * stay byte-for-byte identical on both sides.
 * it has no I/O and no platform #ifdefs
 *
 * every multi-byte field is little-endian, and every struct is packed with no
 * padding. fields are often unaligned, so read and write them with memcpy,
 * never reinterpret_cast
 */

#pragma once
#include <cstdint>
#include <cstddef>
#include <cstring>

namespace packets {
    constexpr uint16_t MAX_PAYLOAD = 1024; ///< largest legal frame `size`, in bytes
    constexpr uint8_t MAX_GROUPS = 21; ///< max motor groups in one config
    constexpr uint8_t MAX_MOTORS = 8; ///< max motors per group (length of GroupCfg::ports)
    constexpr uint8_t MAX_ROTATIONS = 21; ///< max tracking-wheel rotation sensors
    constexpr uint8_t MAX_ADI = 16; ///< ADI output slots: 0–7 brain A–H, 8–15 expander A–H
    constexpr uint8_t MAX_LOG_TEXT = 62; ///< max log text bytes (payload = 1 level byte + text)
    constexpr uint32_t GUARD_US = 200; ///< minimum wait after state ends before the nano may transmit
    constexpr uint32_t REPLY_START_MAX_US = 2000; ///< latest the nano may start its reply. if it's later, it skips the tick
    constexpr uint32_t NO_COMMAND = 0xFFFFFFFF; ///< StateFixed::cmdAgeUs value meaning "no command since config"


    /**
    * @brief value of the frame header's `type` field
    *
    * unscoped so it compares directly against the raw uint16_t
    * read from the header. A receiver drops any type meant for the other side
    */
    enum PacketType : uint16_t {
        CONFIG = 0, ///< nano → brain. sent instead of command until the config is applied
        STATE = 1, ///< brain → nano. sent every tick. once it finishes sending, the nano may reply
        COMMAND = 2, ///< nano → brain. the reply to every state
        LOG = 3, ///< brain → nano. logging text only, at most one per tick, before state
        STATUS = 4 ///< nano → brain. Nano readiness for the brain's screen, right after a command every NANO_STATUS_PERIOD_MS
    };

    /// @brief GroupCmd::mode. the meaning of GroupCmd::value and ::aux depends on the mode
    /// an unknown mode is treated as stop
    enum class GroupMode : uint8_t {
        STOP = 0, ///< stop using the group's brakeMode. value and aux are ignored
        VOLTAGE = 1, ///< value = mV, −12000..12000
        VELOCITY = 2, ///< value = rpm at the output shaft (motor's internal PID)
        POSITION = 3 ///< value = absolute degrees, aux = max rpm
    };

    /// @brief GroupCfg::gearset, the motor cartridge
    enum class Gearset : uint8_t { 
        RED = 0, ///< 100 rpm
        GREEN = 1, ///< 200 rpm
        BLUE = 2 ///< 600 rpm
    };

    /// @brief GroupCfg::brakeMode. used by GroupMode::STOP and when the watchdog trips in autonomous
    enum class BrakeMode : uint8_t { 
        COAST = 0, 
        BRAKE = 1, 
        HOLD = 2 
    };

    /// @brief CommandFixed::requestType for one-shot requests
    enum class Request : uint8_t { 
        NONE = 0, 
        GROUP_TARE = 1, ///< target = group slot. zeroes each motor's absolute position for position mode
        CONTROLLER_RUMBLE = 2 ///< value = pattern index from the shared rumble table
    };

    /// @brief StateFixed::lastError. holds the most recent error
    enum class Error : uint8_t {
        NONE = 0, 
        NOT_CONFIGURED = 1, ///< command arrived before any config
        SIZE = 2, ///< payload size didn't match what its counts imply
        CONFIG_ID = 3, ///< command configId didn't match the applied config
        GROUP_COUNT = 4, ///< command nGroups didn't match the applied config
        RANGE = 5, ///< a field was out of range
        UNKNOWN_TYPE = 6, 
        CFG_PORT = 7, ///< port out of range, or an expander slot enabled with no expander
        CFG_DUPLICATE = 8, ///< smart port used twice, or the RS-485 link port was used
        CFG_LIMIT = 9, ///< more than 21 motors in total, or another limit exceeded
        REQ_TARGET = 10, ///< request had a bad target slot
        REQ_TYPE = 11, ///< request had an unknown type
        REQ_DEVICE = 12 ///< the device failed while running the request
    };

    /// @brief bits of StateFixed::status
    namespace status {
        constexpr uint8_t DISABLED = 1 << 0; ///< robot disabled
        constexpr uint8_t AUTON = 1 << 1; ///< autonomous period
        constexpr uint8_t COMP = 1 << 2; ///< competition switch or field connected
        constexpr uint8_t FIELD = 1 << 3; ///< field control connected
        constexpr uint8_t WATCHDOG = 1 << 4; ///< watchdog tripped. cleared by the next valid command
        constexpr uint8_t CONTROLLER = 1 << 5; ///< master controller connected
        constexpr uint8_t NO_EXPANDER = 1 << 6; ///< ADI expander configured but not detected
        constexpr uint8_t BOOTED = 1 << 7; ///< brain program just started. set until its first valid command
    }

    /// @brief bits of NanoStatus::flags
    namespace nanoStatus {
        constexpr uint8_t IMU_STARTED = 1 << 0; ///< the BNO085 started and sent heading reports in the last second
        constexpr uint8_t IMU_VALID = 1 << 1; ///< the BNO085's heading is trusted (accuracy reached NANO_IMU_ACCURACY_TRUSTED)
        constexpr uint8_t IMU_FAILED = 1 << 2; ///< the NANO_IMU_START_TRIES start tries are over and the BNO085 isn't reporting, it didn't start or it stopped later, the Nano runs without it
        constexpr uint8_t EKF_READY = 1 << 3; ///< main_ekf_ has a fresh pose for the MPC
        constexpr uint8_t LIDAR_ACTIVE = 1 << 4; ///< a LiDAR frame passed every gate within NANO_STATUS_LIDAR_ACTIVE_MS, NanoStatus's LiDAR pose fields are set
        constexpr uint8_t LIDAR_OFF = 1 << 5; ///< LiDAR localization was turned off (not enabled, no map, no driver started), main_ekf_ runs on odometry only
        constexpr uint8_t ON_START = 1 << 6; ///< LIDAR_ACTIVE and the LiDAR's pose is within NANO_STATUS_START_TOLERANCE_IN and _RAD of the auton's start pose
    }

    /// @brief bits of GroupState::flags and RotationState::flags
    /// for a group, a fault bit is set if any motor in it reports that fault
    namespace fault {   
        constexpr uint8_t OVER_TEMP = 1 << 0;
        constexpr uint8_t DRIVER = 1 << 1;
        constexpr uint8_t OVER_CURRENT = 1 << 2;
        constexpr uint8_t DRV_OVER_CURRENT = 1 << 3;
        constexpr uint8_t MISSING = 1 << 7; ///< device disconnected or the read failed. left out of group averages
                                        ///< a rotation sensor keeps its last good reading
    }

    #pragma pack(push, 1)

    /// @brief config fixed part (13 bytes). followed by GroupCfg[nGroups] and RotationCfg[nRotations]
    struct ConfigFixed {
        uint8_t configId; ///< 1–255. must change whenever the content changes. resending the same id is ignored
        uint8_t statePeriodMs; ///< state interval, 5–50. default 10
        uint16_t watchdogMs; ///< in autonomous, stop all groups after this long with no valid command. 20–1000, default 100
        uint8_t nGroups; ///< 1–MAX_GROUPS
        uint8_t nRotations; ///< 0–MAX_ROTATIONS
        uint8_t adiExpanderPort; ///< smart port of the 3-wire expander. 0 = none
        uint16_t adiOutEnable; ///< bit k set = ADI slot k is a digital output
        uint16_t adiInitial; ///< bit k = state of slot k when the config is applied
        uint16_t adiActiveLow; ///< bit k set = slot k inverts the logic level
    };

    /// @brief one motor group in config (11 bytes). its position in the array is its slot number
    struct GroupCfg {
        uint8_t nMotors; ///< 1–MAX_MOTORS
        uint8_t gearset; ///< Gearset
        uint8_t brakeMode; ///< BrakeMode
        int8_t ports[MAX_MOTORS]; ///< smart ports 1–21. negative = reversed. unused entries must be 0
    };

    /// @brief one tracking wheel in config (2 bytes)
    struct RotationCfg {
        uint8_t port; ///< smart port 1–21
        uint8_t flags; ///< bit0 = reversed
    };

    /// @brief StateFixed::alliance, picked on the brain's screen before the match
    enum class Alliance : uint8_t {
        RED = 0, ///< the routine runs as written
        BLUE = 1 ///< the routine runs rotated 180 deg about the field center, docs/FIELD_FRAME.md
    };

    /// @brief state fixed part (32 bytes). followed by GroupState[nGroups] and RotationState[nRotations]
    struct StateFixed {
        uint32_t tUs; ///< brain µs clock, taken after device reads, just before sending. wraps every ~71.6 min
        uint32_t cmdAgeUs; ///< µs from the end of the last valid command to tUs. NO_COMMAND = none since config
        uint16_t stateSeq; ///< +1 per state. runs 1–65535, then wraps to 1 (0 is never used)
        uint16_t deltaBaseSeq; ///< the state the deltas are measured from. 0 = when the config was applied
        uint16_t lastCmdSeq; ///< cmdSeq of the last command applied
        uint8_t configId; ///< applied config. 0 = not configured, or the brain program restarted
        uint8_t lastRequestId; ///< id of the last one-shot request executed
        uint8_t lastError; ///< Error
        uint8_t status; ///< status:: bits
        uint16_t batteryMv; ///< battery voltage
        int8_t ctrlAxes[4]; ///< master controller LX, LY, RX, RY, −127..127
        uint16_t ctrlButtons; ///< bits 0–11: L1 L2 R1 R2 up down left right X B Y A
        uint16_t rxErrors; ///< running count of frames the brain dropped. wraps
        uint8_t tuningId; ///< TuningId armed on the brain's screen. 0 = none
        uint8_t alliance; ///< Alliance picked on the brain's screen
        uint8_t nGroups;
        uint8_t nRotations;
    };

    /// @brief one group in state (13 bytes). values are averaged over the group's working motors
    struct GroupState {
        float imeDeltaRad; ///< IME change since deltaBaseSeq, in radians at the output shaft. reversal already applied
        float positionDeg; ///< IME position on the motors' own zero, degrees at the output shaft, the frame POSITION commands use (the brain's subsystems tare it at startup). reversal applied, NaN if no motor read
        float omegaRadS; ///< rad/s at the output shaft. multiply by the external gear ratio to get wheel ω
        uint8_t flags; ///< fault:: bits
    };
    /// @brief one tracking wheel in state (5 bytes)
    struct RotationState {
        float deltaRad; ///< change since deltaBaseSeq, in radians
        uint8_t flags; ///< fault::MISSING only
    };

    /// @brief command fixed part (17 bytes). followed by GroupCmd[nGroups]
    /// the newest command is taken. each valid one resets the watchdog
    struct CommandFixed {
        uint16_t cmdSeq; ///< +1 per command. wraps
        uint16_t ackStateSeq; ///< newest stateSeq the nano has received and recorded. moves the brain's delta base
        uint8_t configId; ///< must equal StateFixed::configId, or the frame is ignored
        uint8_t nGroups; ///< must equal the configured group count
        uint8_t requestId; ///< one-shot request, 1–255. 0 = none. repeat it until it's echoed in lastRequestId
        uint8_t requestType; ///< Request
        uint8_t requestTarget; ///< slot index
        float requestValue; ///< request argument (see Request)
        uint16_t adiOutMask; ///< bit k set = apply bit k of adiOutState. clear = leave slot k unchanged
        uint16_t adiOutState; ///< bit k = logical state of ADI slot k
    };

    /// @brief one group's command (7 bytes). every motor in the group gets the same command
    struct GroupCmd {
        uint8_t mode; ///< GroupMode. sets the units of value and aux
        int16_t aux; ///< max rpm in position mode. unused otherwise
        float value; ///< see GroupMode
    };

    /// @brief status payload (14 bytes). what the Nano has ready, shown on the brain's screen
    /// the LiDAR fields are only set with nanoStatus::LIDAR_ACTIVE, field frame, x and y in 0.1 in, headings in 0.1 deg
    struct NanoStatus {
        uint8_t flags; ///< nanoStatus:: bits
        uint8_t imuAccuracy; ///< BNO085 game rotation vector accuracy, 0 unreliable to 3 high
        int16_t lidarX; ///< the last passing LiDAR frame's pose (0.1 in)
        int16_t lidarY; ///< (0.1 in)
        int16_t lidarTheta; ///< (0.1 deg, -1800 to 1800)
        int16_t toStartX; ///< start pose minus the LiDAR pose, how far to move the robot (0.1 in)
        int16_t toStartY; ///< (0.1 in)
        int16_t toStartTheta; ///< how far to turn it, wrapped (0.1 deg, -1800 to 1800)
    };
    #pragma pack(pop)

    // layout checks: fail the build if packing or a field type changes a wire size
    static_assert(sizeof(ConfigFixed) == 13 && sizeof(GroupCfg) == 11 && sizeof(RotationCfg) == 2);
    static_assert(sizeof(StateFixed) == 32 && sizeof(GroupState) == 13 && sizeof(RotationState) == 5);
    static_assert(sizeof(CommandFixed) == 17 && sizeof(GroupCmd) == 7);
    static_assert(sizeof(NanoStatus) == 14);
    static_assert(sizeof(float) == 4, "float fields must be IEEE-754 binary32");

    /**
     * @brief payload size of a config with the given device counts
     *
     * @param g number of motor groups
     * @param r number of rotation sensors
     * @return size_t payload bytes: fixed part + g GroupCfg + r RotationCfg
     */
    constexpr size_t configSize(size_t g, size_t r) {
        return sizeof(ConfigFixed) + g * sizeof(GroupCfg) + r * sizeof(RotationCfg);
    }

     /**
     * @brief payload size of a state with the given device counts
     *
     * @param g number of motor groups
     * @param r number of rotation sensors
     * @return size_t payload bytes: fixed part + g GroupState + r RotationState
     */
    constexpr size_t stateSize(size_t g, size_t r) {
        return sizeof(StateFixed) + g * sizeof(GroupState) + r * sizeof(RotationState);
    }

    /**
     * @brief payload size of a command for the given group count
     *
     * @param g number of motor groups in the applied config
     * @return size_t payload bytes: fixed part + g GroupCmd
     */
    constexpr size_t commandSize(size_t g) { 
        return sizeof(CommandFixed) + g * sizeof(GroupCmd); 
    }

    // the largest possible config and state must still fit in one frame
    static_assert(configSize(MAX_GROUPS, MAX_ROTATIONS) <= MAX_PAYLOAD);
    static_assert(stateSize(MAX_GROUPS, MAX_ROTATIONS) <= MAX_PAYLOAD);
    static_assert(commandSize(MAX_GROUPS) <= MAX_PAYLOAD);

    /**
     * @brief rough size check, run as soon as the 6-byte header is in
     *
     * rejects a frame whose `size` can't be valid for its type before
     * reading payload. exact size is checked later, once the counts in
     * the fixed part are known (Error::SIZE)
     *
     * @param type header `type` field
     * @param size header `size` field, in bytes
     * @return bool true if `size` is between the smallest and largest legal payload for `type`.
     *         false for an unknown type
     */
    constexpr bool sizeInRange(uint16_t type, uint16_t size) {
        switch (type) {
            case CONFIG: // at least 1 group, rotations optional
                return size >= configSize(1, 0) && size <= configSize(MAX_GROUPS, MAX_ROTATIONS);
            case STATE: // 0 groups when not configured
                return size >= stateSize(0, 0)  && size <= stateSize(MAX_GROUPS, MAX_ROTATIONS);
            case COMMAND: // at least 1 group, since the config needs one
                return size >= commandSize(1)   && size <= commandSize(MAX_GROUPS);
            case LOG: // 1 level byte + 1–MAX_LOG_TEXT text bytes
                return size >= 2 && size <= 1 + MAX_LOG_TEXT;
            case STATUS: // fixed size
                return size == sizeof(NanoStatus);
            default:
                return false;
        }
    }

    /**
     * @brief exact size check
     *
     * compares `size` against the size implied by the payload's counts.
     * call it only after sizeInRange() passes, which guarantees the fixed part
     * is there to read. A mismatch is reported as Error::SIZE
     *
     * @param type header `type` field
     * @param p start of the payload
     * @param size header `size` field, in bytes
     * @param appliedGroups group count of the applied config. only used for command.
     *        0 = not configured
     * @return bool true if `size` matches the counts. false for an unknown type
     */
    inline bool sizeExact(uint16_t type, const uint8_t* p, uint16_t size, uint8_t appliedGroups) {
        switch (type) {
            case CONFIG: {
                // copy the fixed part out to read its counts
                ConfigFixed f;
                std::memcpy(&f, p, sizeof f);
                // the counts say how many GroupCfg and RotationCfg follow. size must cover exactly that
                return size == configSize(f.nGroups, f.nRotations);
            }
            case STATE: {
                // same as CONFIG: the fixed part says how many GroupState and RotationState follow
                StateFixed f;
                std::memcpy(&f, p, sizeof f);
                return size == stateSize(f.nGroups, f.nRotations);
            }
            case COMMAND:
                // the group count comes from the applied config, not payload
                // not configured (0) passes so the caller reports Error::NOT_CONFIGURED instead of SIZE
                return appliedGroups == 0 || size == commandSize(appliedGroups);
            case LOG:
                // 1 level byte + text of any length. sizeInRange() already bounded it to MAX_LOG_TEXT
                return true;
            case STATUS:
                // sizeInRange() already checked the one legal size
                return true;
            default:
                return false;
        }
    }

    /**
     * @brief write cursor for building a payload into a byte buffer
     *
     * copies each value in with memcpy.
     * does no bounds checking, so `buf` must be big enough for everything put
     */
    struct PayloadWriter {
        uint8_t* buf; ///< destination buffer
        size_t n = 0; ///< bytes written so far

        /**
         * @brief appends `v` at the cursor and advances it
         *
         * @param v value to write. its bytes are copied as-is (little-endian on both sides)
         */
        template <class T>
        void put(const T& v) {
            // copy v's raw bytes to the cursor
            std::memcpy(buf + n, &v, sizeof v);
            // move the cursor past what was just written, so the next put() lands right after it
            n += sizeof v;
        }
    };

    /**
     * @brief read cursor for parsing a received payload
     *
     * copies each value out with memcpy, since packed fields are unaligned
     */
    struct PayloadReader {
        const uint8_t* buf; ///< received payload
        size_t size; ///< payload length, in bytes
        size_t n = 0; ///< bytes read so far

        /**
         * @brief reads the next value at the cursor and advances it
         *
         * @param v filled with the value read. left unchanged on failure
         * @return bool false if fewer than sizeof(T) bytes are left. the cursor doesn't move
         */
        template <class T>
        bool get(T& v) {
            // not enough bytes left for a whole T
            if (n + sizeof v > size) {
                return false;
            }
            // copy the bytes at the cursor into v
            std::memcpy(&v, buf + n, sizeof v);
            // move the cursor past what was just read, so the next get() starts right after it
            n += sizeof v;
            return true;
        }
    };
}