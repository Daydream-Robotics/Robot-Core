#pragma once
#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include "localization/ekf/se2.hpp"
#include "motion/pathing/arclengthSplining.hpp"
#include "motion/control/motionController.hpp"
#include "motion/control/turnProfile.hpp"
#include "protocol/serial.hpp"

/**
 * @class PathFollower
 * @brief Manages following a trajectory: a path, a straight it builds itself, or a turn in place
 * @note drive commands go to the brain through the SerialLink, measurements come from its latest Sample
 */
class PathFollower {
    public:
        /// @brief returns the robot's latest pose with its time on the Nano's steady_clock (us), or nothing if there
        /// isn't a good one. the time lets the controller move the pose forward over its age
        using PoseSource = std::function<std::optional<StampedPose>()>;

        /**
         * @brief Initializes the tracker with a motion controller
         * @param controller Motion controller to use to compute motor speeds
         * @param link Brain link: drive speeds and battery in, drive commands out, one slot per RobotDrive group
         * @param poseSource Where the robot's pose comes from (see Pose for the frame)
         */
        PathFollower(MotionController& controller, SerialLink& link, PoseSource poseSource);
        ~PathFollower() = default;

        /**
         * @brief Loads new trajectory and resets parameters
         * @note If the drive is still running from the last path, the controller keeps its last command (startPath()), otherwise it resets fully
         * @param path Splined path containing information along the path. must outlive the follower's use of it
         * @param flag Direction of travel
         */
        void setPath(const ALS_Path& path, PathFlag flag = PathFlag::FORWARDS);

        /// @brief what setStraightRelative() or setStraightAbsolute() did
        enum class StraightStart {
            STARTED, ///< the straight is loaded
            NO_POSE, ///< no pose yet, nothing loaded. try again once there is one
            BAD_DISTANCE, ///< the distance is 0, or the point is so close the line is too short to build a path, nothing loaded. retrying won't help
            BAD_TARGET ///< the distance or point isn't a finite number, nothing loaded. retrying won't help
        };

        /**
         * @brief Builds a straight path from the robot's pose the way it faces and loads it like setPath()
         * @param distanceIn Distance to drive (in), negative drives backwards
         * @returns STARTED, or why nothing was loaded
         */
        StraightStart setStraightRelative(double distanceIn);

        /**
         * @brief Builds a straight path from the robot's position to a field point and loads it like setPath()
         * @param xIn Field x of the point (in)
         * @param yIn Field y of the point (in)
         * @param forwards true drives to it front first, false backs to it
         * @returns STARTED, or why nothing was loaded
         */
        StraightStart setStraightAbsolute(double xIn, double yIn, bool forwards);

        /**
         * @brief Starts a turn in place to a heading, on a TurnProfile from the robot's heading the shorter way round
         * @param targetTheta Heading to turn to (rad), Pose convention: 0 along +y, pi/2 along +x, clockwise positive
         * @param speed fraction of the profile's top rate, accel scales by its square
         * @returns false if there's no pose, so the turn didn't start
         */
        bool setTurn(double targetTheta, double speed = 1.0);

        /**
         * @brief Starts a turn in place by an angle from the robot's heading, the way its sign gives, past 180 deg too
         * @param deltaTheta Angle to turn (rad), clockwise positive
         * @param speed fraction of the profile's top rate, accel scales by its square
         * @returns false if there's no pose, so the turn didn't start
         */
        bool setTurnBy(double deltaTheta, double speed = 1.0);

        /**
         * @brief Executes a single clock step of the tracking controller
         * @returns Boolean true if the path, straight or turn is done
         * @note Doesn't stop the drive at the end, the last command keeps running. Call stop() after the last one
         */
        bool step();

        /**
         * @brief Stops every drive group (STOP, using the group's brake mode)
         */
        void stop();

        /**
         * @brief Makes the move just started end loose: a path or straight ends where its settle would start (within
         * END_TOLERANCE of the end, or stopped or slowed within PATH_SETTLE_STALL_IN of it) at any heading, and a turn
         * ends once its profile is over within AUTON_TURN_LOOSE_TOLERANCE_RAD, neither settles. For moves the next one
         * corrects anyway, such as a back off before a turn. setPath(), the straights and the turns start strict, call
         * this after them.
         *
         * @param loose true ends the current move loose.
         */
        void setLoose(bool loose);

        /**
         * @brief Gives the path, straight or turn just loaded its own settle timeout in place of PATH_SETTLE_TIMEOUT_S.
         * setPath(), the straights and the turns put it back to PATH_SETTLE_TIMEOUT_S, call this after them.
         *
         * @param seconds Settle timeout (s), 0 or less keeps PATH_SETTLE_TIMEOUT_S.
         */
        void setSettleTimeout(double seconds);

        /**
         * @brief Whether the current move is a turn from setTurn() or setTurnBy()
         * @returns false for a path or a straight
         */
        bool isTurn() const;

        /**
         * @brief How far the current move has got: arc length of the closest path sample to the robot (in), or the angle
         * turned (rad). measured along the path, so it's the same spot on the path even if the robot strays from it
         * @returns progress, the whole move once it's done
         */
        double progress() const;

        /**
         * @brief How much of the current move is left: arc length from the closest path sample to the end (in), or the
         * angle left to turn (rad)
         * @returns what's left, 0 once it's done
         */
        double remaining() const;

    private:
        /// @brief what step() is following
        enum class Mode {
            PATH, ///< a path from setPath(), setStraightRelative() or setStraightAbsolute()
            TURN ///< a turn from setTurn()
        };

        /**
         * @brief Stops the drive and resets the controller, for when the drive was stopped mid-path
         */
        void stopAndReset();

        /**
         * @brief Resets the controller for a new move, keeping its last command if the drive is still running
         */
        void startMove();

        /**
         * @brief Builds the straight path between two points into m_straightPath and loads it like setPath()
         * @param fromX start x (in), the robot's position
         * @param fromY start y (in)
         * @param toX end x (in)
         * @param toY end y (in)
         * @param reverse true drives it backwards
         * @returns STARTED, or BAD_DISTANCE if the line is too short to build
         */
        StraightStart loadStraight(double fromX, double fromY, double toX, double toY, bool reverse);

        /**
         * @brief Reads the latest state and pose, moved forward to when the next command applies
         * @param pose filled with the robot's pose
         * @param drive filled with the drivetrain measurements
         * @param nowUs filled with the current time (us)
         * @returns false if the link, the state or the pose is missing. the drive is then stopped and the controller reset
         */
        bool readState(Pose& pose, DriveState& drive, int64_t& nowUs);

        /**
         * @brief The pose source's pose without its time, for starting a straight or a turn
         * @returns the pose, or nothing if there isn't a good one
         */
        std::optional<Pose> currentPose() const;

        /**
         * @brief Sends a drive command to every drive group and marks the drive as running
         * @param command one value per drive group
         */
        void sendCommand(const DriveCommand& command);

        /**
         * @brief Starts a turn in place from a pose by an angle, for setTurn() and setTurnBy()
         * @param pose the robot's pose, the turn holds its x and y
         * @param angle angle to turn (rad), clockwise positive
         * @param speed fraction of the profile's top rate, accel scales by its square
         */
        void startTurn(const Pose& pose, double angle, double speed);

        /**
         * @brief step() for a turn
         * @returns true once the turn is done
         */
        bool stepTurn();

        /**
         * @brief Prints the finished turn's size, how far it ended from its target, how far it went past it, how many
         * times it crossed it and how long it took
         * @param error target minus the robot's heading (rad)
         * @param elapsed time since the turn started (s)
         * @param timedOut true if AUTON_TURN_TIMEOUT_S ran out
         */
        void printTurnResult(double error, double elapsed, bool timedOut) const;

        /**
         * @brief Starts the settle on a pose, for a path that reached its end or a turn whose profile ended short
         * @param target position to hold and heading to turn to
         * @param nowUs the current time (us)
         * @param alongDone true skips driving to the position along the heading
         */
        void startSettle(const Pose& target, int64_t nowUs, bool alongDone);

        /**
         * @brief step() once a path reaches its end: holds the position it reached the end at and turns to the end heading until the heading is within
         * PATH_SETTLE_TOLERANCE_RAD and turning slower than PATH_SETTLE_RATE_RAD_S, or PATH_SETTLE_TIMEOUT_S runs out, the heading checks use the measured pose
         * @param pose the robot's pose, moved forward to when the command applies
         * @param drive the drivetrain measurements
         * @param nowUs the current time (us)
         * @returns true once the path is done
         */
        bool stepSettle(const Pose& pose, const DriveState& drive, int64_t nowUs);

        /**
         * @brief Prints the finished path's sideways rms and max off the path, how far it ended from the end point and end heading, and how long it settled
         * @param pose the robot's pose when the path finished
         * @param headingError end heading minus the robot's heading (rad)
         * @param nowUs the current time (us)
         */
        void printPathResult(const Pose& pose, double headingError, int64_t nowUs) const;

        /**
         * @brief Updates m_turnRate from the heading change since the last call
         * @param theta the robot's heading (rad)
         * @param nowUs the current time (us)
         */
        void updateTurnRate(double theta, int64_t nowUs);

        MotionController& m_controller; /**< Reference to motion controller */
        SerialLink& m_link; /**< Brain link */
        PoseSource m_poseSource; /**< Robot pose */
        Mode m_mode = Mode::PATH; ///< what step() is following
        const ALS_Path* m_path = nullptr; /**< Pointer to current path being tracked */
        ALS_Path m_straightPath; ///< path built by setStraightRelative() or setStraightAbsolute(), m_path points at it while it runs

        std::size_t m_currentSampleIdx = 0; /**< index of the current closest sample on the path */
        double m_lastSearchX = 0.0; ///< x of the pose the last closest-sample search used (in)
        double m_lastSearchY = 0.0; ///< y of the pose the last closest-sample search used (in)
        bool m_haveLastSearch = false; ///< true once a search ran on the current path
        double m_progressS = 0.0; ///< arc length of the closest sample when progress last grew by PATH_ABORT_PROGRESS_IN (in)
        int64_t m_progressUs = 0; ///< when progress last grew by PATH_ABORT_PROGRESS_IN, 0 before the first step (us)
        Pose m_kickPose{0.0, 0.0, 0.0}; ///< measured pose when the robot last moved PATH_KICK_MOVE_IN or turned PATH_KICK_TURN_RAD
        int64_t m_kickUs = 0; ///< when m_kickPose was taken, 0 before the first step of a path (us)
        double m_distanceFromEnd = 999.0; /**< arc length to the end of the path in inches */
        bool m_isFinished = false; /**< Boolean true if end of path reached */
        bool m_loose = false; ///< the current move ends without a settle, see setLoose()
        double m_settleTimeoutS = 0.0; ///< the current move's settle timeout (s), every move start sets it, see setSettleTimeout()
        bool m_settling = false; ///< true once the path reached its end and step() turns to the end heading
        Pose m_settleTarget{0.0, 0.0, 0.0}; ///< position the robot reached the end at and the end heading, held while settling, the heading is flipped for a reverse path
        int64_t m_settleStartUs = 0; ///< when the settle started (us)
        int64_t m_settlePushStartUs = 0; ///< when the settle's least push last started ramping from PATH_SETTLE_MIN_MV (us)
        double m_settlePushSign = 0.0; ///< turning direction of the settle's push, 1 clockwise, -1 counterclockwise, 0 before the first step
        bool m_settleTurnFlipped = false; ///< true once the settle's turning direction flipped, PATH_SETTLE_FLIP_TOLERANCE_RAD then counts as on the end heading
        int m_settlePulses = 0; ///< pulses in the current turning direction that stopped short of the end heading
        bool m_settlePulsed = false; ///< true while the settle coasts after a pulse under PATH_SETTLE_PULSE_RAD
        int64_t m_settleCoastUs = 0; ///< when the settle's current coast started (us)
        Pose m_measuredPose{0.0, 0.0, 0.0}; ///< pose from the pose source at the last readState(), before predict() moves it forward
        int64_t m_lastAlongUs = 0; ///< when m_lastAlongLeft was measured, 0 before the settle's first step (us)
        double m_lastAlongLeft = 0.0; ///< distance left to the end point along the end heading at the last settle step (in)
        double m_alongSpeed = 0.0; ///< speed toward the end point along the end heading between the last two settle steps (in/s)
        bool m_settleAlongDone = false; ///< true once the settle is within PATH_SETTLE_ALONG_TOLERANCE_IN of the end point along the end heading and stopped
        double m_alongPushSign = 0.0; ///< direction of the settle's last push along the end heading, 1 forward, -1 back, 0 before the first push
        int64_t m_alongPushStartUs = 0; ///< when the push along the end heading last started ramping from PATH_SETTLE_ALONG_FORWARD_MV or PATH_SETTLE_ALONG_REVERSE_MV (us)
        int64_t m_stallStartUs = 0; ///< when the distance to the end last dropped by PATH_SETTLE_STALL_PROGRESS_IN within PATH_SETTLE_STALL_IN of the end, 0 before (us)
        double m_stallDistance = 0.0; ///< distance to the end at m_stallStartUs (in)
        std::array<double, 2> m_approachLeft{}; ///< distance left to the end point along the end heading on the last 2 steps within PATH_SETTLE_STALL_IN, newest first (in)
        std::array<int64_t, 2> m_approachUs{}; ///< when each m_approachLeft was measured, 0 = not yet (us)
        double m_approachSpeed = 0.0; ///< closing speed toward the end point along the end heading over the last 2 steps (in/s)
        double m_trackSqSum = 0.0; ///< sum of squared sideways distances from the path over the steps before the settle (in^2)
        double m_trackMax = 0.0; ///< largest sideways distance from the path before the settle (in)
        std::size_t m_trackCount = 0; ///< steps summed into m_trackSqSum
        bool m_settleCoasting = false; ///< true once the settle stopped pushing to coast into the end heading

        PathFlag flag = PathFlag::FORWARDS; /**< Direction config parameter */

        bool m_driveStopped = true; ///< true if the last thing sent to the drive was STOP

        Pose m_turnStart{0.0, 0.0, 0.0}; ///< pose the turn started from, its x and y are held
        double m_turnTarget = 0.0; ///< heading the turn ends on (rad)
        double m_turnTotal = 0.0; ///< size of the turn (rad)
        TurnProfile m_turnProfile; ///< angle turned over time
        int64_t m_turnStartUs = 0; ///< when the turn started (us), moved later by each pause so the profile resumes where it stopped
        int64_t m_turnPausedAtUs = 0; ///< when the state or pose dropped out mid-turn (us), 0 while not paused
        double m_lastTurnTheta = 0.0; ///< heading at the last turn or settle step (rad)
        int64_t m_lastTurnUs = 0; ///< time of the last turn or settle step (us), 0 before the first
        double m_turnRate = 0.0; ///< turn rate between the last two turn or settle steps (rad/s)
        double m_turnSign = 0.0; ///< direction of the turn, 1 clockwise, -1 counterclockwise
        double m_turnOvershoot = 0.0; ///< farthest the turn went past its target (rad)
        int m_turnCrossings = 0; ///< times the heading crossed the target
        double m_lastTurnError = 0.0; ///< target minus the heading at the last turn step (rad)
        double m_turnTurned = 0.0; ///< heading change since the turn started, not wrapped so it goes past 180 deg (rad)
        double m_turnLastHeading = 0.0; ///< measured heading at the last turn step, for m_turnTurned (rad)
};
