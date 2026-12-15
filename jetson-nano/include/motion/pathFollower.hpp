#pragma once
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
         * @returns false if there's no pose, so the turn didn't start
         */
        bool setTurn(double targetTheta);

        /**
         * @brief setTurn() to the robot's heading plus an angle
         * @param deltaTheta Angle to turn (rad), clockwise positive. the turn takes the shorter way round to the heading
         * @returns false if there's no pose, so the turn didn't start
         */
        bool setTurnBy(double deltaTheta);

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
         * @brief step() for a turn
         * @returns true once the turn is done
         */
        bool stepTurn();

        MotionController& m_controller; /**< Reference to motion controller */
        SerialLink& m_link; /**< Brain link */
        PoseSource m_poseSource; /**< Robot pose */
        Mode m_mode = Mode::PATH; ///< what step() is following
        const ALS_Path* m_path = nullptr; /**< Pointer to current path being tracked */
        ALS_Path m_straightPath; ///< path built by setStraightRelative() or setStraightAbsolute(), m_path points at it while it runs

        std::size_t m_currentSampleIdx = 0; /**< index of the current closest sample on the path */
        double m_distanceFromEnd = 999.0; /**< arc length to the end of the path in inches */
        bool m_isFinished = false; /**< Boolean true if end of path reached */

        PathFlag flag = PathFlag::FORWARDS; /**< Direction config parameter */

        bool m_driveStopped = true; ///< true if the last thing sent to the drive was STOP

        Pose m_turnStart{0.0, 0.0, 0.0}; ///< pose the turn started from, its x and y are held
        double m_turnTarget = 0.0; ///< heading the turn ends on (rad)
        double m_turnTotal = 0.0; ///< size of the turn (rad)
        TurnProfile m_turnProfile; ///< angle turned over time
        int64_t m_turnStartUs = 0; ///< when the turn started (us), moved later by each pause so the profile resumes where it stopped
        int64_t m_turnPausedAtUs = 0; ///< when the state or pose dropped out mid-turn (us), 0 while not paused
        double m_lastTurnTheta = 0.0; ///< heading at the last turn step (rad)
        int64_t m_lastTurnUs = 0; ///< time of the last turn step (us), 0 before the first
        double m_turnRate = 0.0; ///< turn rate between the last two turn steps (rad/s)
};
