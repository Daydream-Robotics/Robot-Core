#pragma once

// Robot device assignments shared by both ends of the link.
constexpr int PARALLEL_TRACKING_WHEEL_PORT = 5;
constexpr int PERPENDICULAR_TRACKING_WHEEL_PORT = 6;
#define LEFT_DRIVE_WHEEL_PORTS {10, 9, 8, -7}
#define RIGHT_DRIVE_WHEEL_PORTS {-1, -2, 3, -4}
#define CASCADE_PORTS {-11, -12, 13, 14} // cascade motors, negative reverses one
#define CASCADE_RED_PORTS {11, 13} // cascade ports with red cartridges, the rest are green
constexpr int TOGGLE_PORT = 21; // toggle spinner motor, negative reverses it
constexpr int CLAW_PORT = 15; // claw motor, negative reverses it
