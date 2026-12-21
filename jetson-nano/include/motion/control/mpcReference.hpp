#ifndef _MPC_REFERENCE_HPP_
#define _MPC_REFERENCE_HPP_

#include "motion/pathing/arclengthSplining.hpp"
#include "motion/control/velocityProfile.hpp"
#include "config/constants/mpcConstants.hpp"
#include "localization/odometry.hpp"
#include "mpc/drivetrain.hpp"

#ifndef EIGEN_STACK_ALLOCATION_LIMIT
#define EIGEN_STACK_ALLOCATION_LIMIT 1048576
#endif
#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <cstdint>

//builds the MPC reference trajectory: F+1 target poses (x, y, theta) read off a speed profile planned along an ALS path
//headings use the Pose convention (0 along +y, pi/2 along +x), the same as ALS_Path headings
template<class Drive, std::size_t F>
class MPCReference {
    public:
        static constexpr std::size_t N = Drive::N_GROUPS;
        using VecM = Eigen::Matrix<double, N, 1>;

        //timing, drivetrain, and reference-gen limits (the controller fills these from its own params)
        struct Params {
            double h = MPC_SAMPLE_PERIOD; //sample period (s)
            kinematics::DriveGeometry geom; //drivetrain geometry, read by Drive::G and Drive::K
            std::array<double, N> a{}; //motor time-constant per group
            std::array<double, N> b{}; //motor gain constant per group
            double a_max = MPC_A_MAX; //accel and decel ceiling of the profile (in/s^2)
            double a_lat_max = MPC_A_LAT_MAX; //max sideways accel in corners, every drive and heading mode (in/s^2)
            HeadingMode heading = HeadingMode::TANGENT; //forced to TANGENT on a diff drive
        };

        static constexpr std::size_t r_states = 3; //x, y, theta per stage
        using ZRef = Eigen::Matrix<double, r_states * (F + 1), 1>;

        explicit MPCReference(const Params& params);

        /**
         * @brief Forgets the held heading and the profile, so the next build() plans the profile again from the
         * robot's position on the path and its speed.
         *
         * MPCController::reset() calls it on a new path and whenever the drive was stopped, which can be mid-path.
         */
        void reset() {
            m_have_hold = false;
            m_path = nullptr;
            m_tau = 0.0;
        }

        /**
         * @brief Builds the F+1 reference poses for this MPC tick.
         *
         * Plans a speed profile (VelocityProfile) when the path changes or after reset(). Each tick moves the trajectory clock forward one
         * sample period, holding it MPC_REF_MAX_LAG_IN ahead of the robot when it falls behind, replanning from the
         * robot's speed when the plan is more than MPC_REF_REPLAN_DV faster than it, and catching up when the robot is
         * ahead. Stage i is the path pose where the profile is at clock + i sample periods. Headings are rate-limited so
         * the reference doesn't ask for an infeasible turn rate.
         *
         * @param currentPose Robot pose, Pose convention.
         * @param path Path being followed.
         * @param idx Index of the path sample closest to the robot, must be valid.
         * @param reverse True when the robot drives the path backwards.
         * @param omega Measured group speeds (rad/s).
         * @return ZRef F+1 stages of (x, y, theta).
         */
        ZRef build(const Pose& currentPose, const ALS_Path& path, std::size_t idx, bool reverse, const VecM& omega);

    private:
        Params m_params;
        //group speeds from body twist, and body twist from group speeds (see mpc/drivetrain.hpp)
        kinematics::Mat<N, 3> m_G;
        kinematics::Mat<3, N> m_K;
        //heading HOLD keeps, latched on the first build after reset()
        double m_hold_theta = 0.0;
        bool m_have_hold = false;
        VelocityProfile<Drive> m_profile; ///< speed and time along the current path, planned once per path
        const ALS_Path* m_path = nullptr; ///< path the profile was planned for, nullptr plans on the next build()
        double m_tau = 0.0; ///< trajectory clock: time along the profile the first stage targets (s)
        bool m_endLatched = false; ///< the end approach latched its offset this path, cleared when the profile is replanned for a path
        double m_endOffset = 0.0; ///< robot's offset right of the path when it came within MPC_END_APPROACH_IN of the end (in)
        double m_endEntryLeft = 0.0; ///< distance to the end when the offset was latched (in)
};

#endif
