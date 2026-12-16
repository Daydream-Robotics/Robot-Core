#ifndef _VELOCITY_PROFILE_HPP_
#define _VELOCITY_PROFILE_HPP_

#include "motion/pathing/arclengthSplining.hpp"
#include "config/constants/mpcConstants.hpp"
#include "mpc/drivetrain.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

/**
 * @brief How the reference heading is chosen along the path.
 */
enum class HeadingMode : uint8_t {
    TANGENT, ///< face along the path (backwards on a reverse path), the only mode a diff drive can follow
    HOLD ///< keep the heading the robot had on the first build after reset(), X and H drives only
};

/**
 * @brief One point of the profile, one per path sample.
 */
struct ProfilePoint {
    double s = 0.0; ///< arc length (in)
    double v = 0.0; ///< planned speed (in/s)
    double t = 0.0; ///< time from the path start (s)
};

/**
 * @brief Speed and time along one path, planned once when the path is set.
 *
 * Caps come only from the robot: group top speed (with the turn the heading needs), grip, and accel.
 *
 * @tparam Drive Drivetrain kinematics (kinematics::DiffDrive, XDrive or HDrive).
 */
template<class Drive>
class VelocityProfile {
    public:
        static constexpr std::size_t N = Drive::N_GROUPS; ///< motor groups in this drivetrain

        /**
         * @brief Drivetrain and limits the profile plans with.
         */
        struct Limits {
            kinematics::DriveGeometry geom; ///< drivetrain geometry, read by Drive::G
            std::array<double, N> a{}; ///< motor time-constant per group (1/s)
            std::array<double, N> b{}; ///< motor gain constant per group (rad/s^2 per V)
            double a_max = MPC_A_MAX; ///< accel and decel ceiling (in/s^2)
            double a_lat_max = MPC_A_LAT_MAX; ///< max sideways accel in corners (in/s^2)
        };

        /**
         * @brief Sets up the limits.
         *
         * @param limits Drivetrain and accel limits.
         */
        explicit VelocityProfile(const Limits& limits);

        /**
         * @brief Plans a path: cap per sample, backward pass to 0 at the end, forward pass from vStart, then timestamps.
         *
         * @param path Path to plan.
         * @param reverse True when the robot drives the path backwards.
         * @param mode How the heading is chosen, sets the turn each sample needs.
         * @param holdTheta Heading HOLD keeps (rad), ignored for TANGENT.
         * @param vStart Speed at the path start, capped at the braking limit there (in/s).
         */
        void build(const ALS_Path& path, bool reverse, HeadingMode mode, double holdTheta, double vStart);

        /**
         * @brief Re-runs the forward pass from the profile point at or before arc length s, starting at speed v.
         *
         * Points before it keep their speeds and times, and the point itself keeps its time.
         *
         * @param s Arc length to replan from (in).
         * @param v Speed to start from there, capped at the braking limit (in/s).
         */
        void replanFrom(double s, double v);

        /**
         * @brief Whether a path has been planned.
         *
         * @return bool True once build() has run on a path with samples.
         */
        bool valid() const;

        /**
         * @brief Time to drive the whole path.
         *
         * @return double Duration (s), 0 if nothing is planned.
         */
        double duration() const;

        /**
         * @brief Arc length the profile is at a time.
         *
         * @param t Time from the path start (s).
         * @return double Arc length (in), clamped to the path.
         */
        double sAt(double t) const;

        /**
         * @brief Planned speed at a time.
         *
         * @param t Time from the path start (s).
         * @return double Speed (in/s).
         */
        double vAt(double t) const;

        /**
         * @brief Time the profile reaches an arc length.
         *
         * @param s Arc length (in).
         * @return double Time from the path start (s).
         */
        double timeAtS(double s) const;

    private:
        /**
         * @brief Speed cap at one path sample: every group under its top speed, and sideways accel under a_lat_max.
         *
         * @param smp Path sample.
         * @param reverse True when the robot drives the path backwards.
         * @param mode How the heading is chosen.
         * @param holdTheta Heading HOLD keeps (rad).
         * @return double Cap (in/s).
         */
        double capAt(const Sample& smp, bool reverse, HeadingMode mode, double holdTheta) const;

        /**
         * @brief Most forward accel available at a speed, falls off toward top speed (motor model).
         *
         * @param v Speed (in/s).
         * @return double Accel (in/s^2), at most a_max.
         */
        double accelAt(double v) const;

        /**
         * @brief The profile at a time, interpolated between the two points around it at constant accel.
         *
         * @param t Time from the path start (s).
         * @return ProfilePoint Arc length, speed and time at t, clamped to the first and last points. All 0 if nothing is planned.
         */
        ProfilePoint pointAt(double t) const;

        Limits m_limits; ///< limits from the constructor
        kinematics::Mat<N, 3> m_G; ///< group speeds from body twist
        std::array<double, N> m_wheelMax{}; ///< top speed each group plans for (rad/s)
        std::vector<ProfilePoint> m_pts; ///< one per path sample
        std::vector<double> m_vMax; ///< fastest allowed at each point after the braking pass
};

#endif
