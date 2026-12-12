#pragma once

// Pose types shared by the EKFs, the MPC and the LiDAR pipeline. Std only, no PROS, so the
// replay tool and the simulators build off the robot.

/**
 * @struct Position
 * @brief Stores the global position of the robot
 */
struct Position {
    double x; /**< The x-position of the robot in inches */
    double y; /**< The y-position of the robot in inches */
};

/**
 * @brief stores a pose of the robot
 * @note Frame: +X forward, +Y left. Heading is compass style: 0 = facing +Y,
 *       pi/2 (90 deg) = facing +X, clockwise positive. Heading h points along (sin h, cos h)
 */
struct Pose {
    double x; /**< The x-position of the robot in inches */
    double y; /**< The y-position of the robot in inches */
    double theta; /**< The heading of the robot in radians (0 = +Y, pi/2 = +X, CW positive) */
};
