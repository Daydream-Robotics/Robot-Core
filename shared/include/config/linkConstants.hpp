#pragma once

// Robot device assignments shared by both ends of the link.
constexpr int PARALLEL_TRACKING_WHEEL_PORT = 5;
constexpr int PERPENDICULAR_TRACKING_WHEEL_PORT = 6;
#define LEFT_DRIVE_WHEEL_PORTS {10, 9, 8, -7}
#define RIGHT_DRIVE_WHEEL_PORTS {-1, -2, 3, -4}
constexpr char BALL_BLOCKER_PORT = 'A';
constexpr char SCORING_LIFTER = 'B';
constexpr char MATCHLOADER_PORT = 'C';
constexpr char DESCORE_PORT = 'D';
