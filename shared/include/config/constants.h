/**
 * \file constants.h
 *
 * Contains constants used throughout the robot.
 */

#ifndef CONSTANTS_H
#define CONSTANTS_H

#include <cstddef>
#include <cstdint>

#include "config/linkConstants.hpp"
#include <cstddef>

/* - - - - - - - - - - - - - - [PORTS] - - - - - - - - - - - - - - */


constexpr int INITIAL_INTAKE_PORT = 22;
constexpr int INITIAL_INTAKE_PORT2 = -22;
constexpr int LEVER_ONE_PORT = -22;
constexpr int LEVER_TWO_PORT = 22;

constexpr int IMU_PORT = 1; 

// MCL distance sensors (from dev/odomUpdates).
constexpr int FRONT_DISTANCE_PORT = 3;
constexpr int LEFT_DISTANCE_PORT = 2;
constexpr int BACK_DISTANCE_PORT = 8;
constexpr int RIGHT_DISTANCE_PORT = 9;


/* - - - - - - - - - - - - - - [ODOMETRY] - - - - - - - - - - - - - - */

// diameter of tracking wheels in inches
constexpr double PARALLEL_TRACKING_WHEEL_DIAMETER = 2.03895;
constexpr double PERPENDICULAR_TRACKING_WHEEL_DIAMETER = 2.0425;

// distance from tracking center to wheels
constexpr double PARALLEL_TRACKING_WHEEL_OFFSET = 0.0; // positive is to the right of tracking center
constexpr double PERPENDICULAR_TRACKING_WHEEL_OFFSET = 0.0; // positive is behind tracking center

/* - - - - - - - - - - - - - - [ROBOT DIMS] - - - - - - - - - - - - - - */

constexpr double DRIVE_WHEEL_DIAMETER_INCHES = 3.25;
constexpr double DRIVE_GEAR_RATIO = 450.0/600.0; // 450 rpm wheel / 600 rpm cartridge
constexpr double TRACK_WIDTH = 10.5; // drive wheel track width (in), also used by the Nano's MPC

/* - - - - - - - - - - - - - - [DRIVE] - - - - - - - - - - - - - - */

constexpr int DEADZONE = 2;

/* - - - - - - - - - - - - - - [GENERAL] - - - - - - - - - - - - - - */

constexpr int MAX_VOLTAGE = 127;
constexpr int HIGH_VOLTAGE = 100;
constexpr int MID_VOLTAGE = 60;
constexpr int LOW_VOLTAGE = 40;
constexpr int STOP = 0;
constexpr double MM_TO_IN = 1.0 / 25.4;

/* - - - - - - - - - - - - - - [PIDS] - - - - - - - - - - - - - - */

constexpr double DISTANCE_KP = 4.25;
constexpr double DISTANCE_KI = 0.0; 
constexpr double DISTANCE_KD = 0.0; 
constexpr double DISTANCE_KI_THRESHOLD = 1.0;

constexpr double HEADING_KP = 0.01; 
constexpr double HEADING_KI = 0.0;
constexpr double HEADING_KD = 0.0;  
constexpr double HEADING_KI_THRESHOLD = 0.0;

constexpr double TURN_KP = 1.2; 
constexpr double TURN_KI = 0.01; 
constexpr double TURN_KD = 0.001; 
constexpr double TURN_KI_THRESHOLD = 15.0;


/* - - - - - - - - - - - - - - [Motion Controllers] - - - - - - - - - - - - - - */
constexpr double END_TOLERANCE = 0.5;
constexpr double PATH_SEARCH_AHEAD = 6.0; // in, how far past the last progress the closest-point search looks

/* - - - - - - - - - - - - - - [NANO] - - - - - - - - - - - - - - */
// brain <-> Nano link and Nano program settings, used by both sides. the link hardware isn't confirmed yet (docs/SERIAL_PROTOCOL_INTEGRATION_STATUS.md)

constexpr bool NANO_LINK_USE_USB = true; // true: brain USB port, false: RS-485
constexpr const char* NANO_LINK_DEVICE = "/dev/ttyACM1"; // brain USB port, or the RS-485 UART
constexpr int NANO_LINK_BAUD = 921600; // RS-485 baud, ignored over USB
constexpr int NANO_DE_GPIO = -1; // sysfs GPIO for the RS-485 DE and /RE pins, -1 = none
constexpr const char* NANO_PATH_FILE = "path.jerryio.txt"; // JerryIO path file, relative to where the program runs
constexpr int BRAIN_LINK_PORT = 0; // brain smart port of the RS-485 link, ignored over USB. not confirmed yet

/* - - - - - - - - - - - - - - [MPC] - - - - - - - - - - - - - - */
// used by the Nano's MPC. wheel size, track width and gear ratio come from [ROBOT DIMS]. tuning notes in docs/MPC_DOCS.md

// horizons (compile-time, the controller's matrix sizes depend on them)
constexpr std::size_t MPC_PREDICTION_HORIZON = 15; // F, steps
constexpr std::size_t MPC_CONTROL_HORIZON = 15; // V, steps
constexpr double MPC_SAMPLE_PERIOD = 0.02; // control step (s)
constexpr double MPC_COMMAND_DELAY = 0.01; // s from solving to the brain applying the command (it goes out with the next state)

// motor model at the wheel: omega_dot = -a*omega + b*V
// a doesn't depend on the gear ratio, b scales with it (identifyMotorModel fits b on motor speed * gear ratio)
// fit on the 450 rpm diff / H drive bot
constexpr double MPC_MOTOR_A = 9.1; // motor time-constant (1/s)
constexpr double MPC_MOTOR_B = 41.0; // motor gain constant (rad/s^2 per V)

// reference generation
constexpr double MPC_A_MAX = 85.0; // max accel/decel of the reference (in/s^2)
constexpr double MPC_REF_MAX_LAG_IN = 1.0; // robot more than this far behind the reference: move the trajectory clock back so the plan is only this far ahead (in)
constexpr double MPC_REF_REPLAN_DV = 15.0; // planned speed this far above the measured speed: replan from the robot's speed (in/s)
constexpr double MPC_A_LAT_MAX = 80.0; // max sideways accel in corners (in/s^2), every drive and heading mode: caps corner speed at sqrt(a_lat / curvature)

// cost weights
constexpr double MPC_P_X = 300.0; // output weight for x
constexpr double MPC_P_Y = 300.0; // output weight for y
constexpr double MPC_P_THETA = 60.0; // output weight for theta
constexpr double MPC_Q_U = 0.1; // input change penalty
constexpr double MPC_Q_ZERO_MULT = 2.0; // multiplier for the first input change penalty
constexpr double MPC_Q_FINAL_MULT = 1.0; // multiplier for the last input change penalty
constexpr double MPC_P_FINAL_MULT = 20.0; // multiplier for the last output weight

// limits
constexpr double MPC_V_MAX = 12.0; // max drive voltage (V)
constexpr double MPC_DELTA_U_MAX = 8.0; // max voltage increase per step (V)
constexpr double MPC_DELTA_U_MIN = -8.0; // max voltage decrease per step (V)
constexpr double MPC_X_FIELD_MAX = 200.0; // max |x| from field center (in), past the 72in field edge so the bound stays inactive
constexpr double MPC_Y_FIELD_MAX = 200.0; // max |y| from field center (in), past the 72in field edge so the bound stays inactive
constexpr double MPC_OMEGA_WHEEL_MAX = 100.0; // max wheel speed (rad/s)

/* - - - - - - - - - - - - - - [MPC X DRIVE] - - - - - - - - - - - - - - */
// used by the Nano's MPC when it runs kinematics::XDrive. group order FL, FR, BL, BR (see mpc/drivetrain.hpp)
// PLACEHOLDERS until the X drive is built: measure the geometry, identify a and b per wheel
// the motor model is the diff drive's, geared from its ratio to XDRIVE_GEAR_RATIO
constexpr double XDRIVE_WHEEL_DIAMETER_INCHES = 3.25; // omni wheel diameter (in)
constexpr double XDRIVE_GEAR_RATIO = 450.0/600.0; // 450 rpm wheel / 600 rpm cartridge
constexpr double XDRIVE_RHO = 7.0; // robot center to each wheel's contact point (in)
constexpr double XDRIVE_MOTOR_A = MPC_MOTOR_A; // motor time-constant per wheel (1/s)
constexpr double XDRIVE_MOTOR_B = MPC_MOTOR_B * XDRIVE_GEAR_RATIO / DRIVE_GEAR_RATIO; // motor gain constant per wheel (rad/s^2 per V)

/* - - - - - - - - - - - - - - [MPC H DRIVE] - - - - - - - - - - - - - - */
// used by the Nano's MPC when it runs kinematics::HDrive. group order L, R, strafe (see mpc/drivetrain.hpp)
// positive strafe voltage must push the robot left, reverse the strafe motor on the brain if it doesn't
// side groups use the measured diff drive fit (same 450 rpm bot), the strafe group is still a PLACEHOLDER: identify a and b on the robot
// the motor model is the diff drive's, geared from its ratio to each group's ratio
constexpr double HDRIVE_WHEEL_DIAMETER_INCHES = 3.25; // side wheel diameter (in)
constexpr double HDRIVE_GEAR_RATIO = 450.0/600.0; // side wheel rpm / cartridge rpm
constexpr double HDRIVE_STRAFE_GEAR_RATIO = 600.0/600.0; // strafe wheel rpm / cartridge rpm
constexpr double HDRIVE_TRACK_WIDTH = 10.5; // side wheel track width (in)
constexpr double HDRIVE_STRAFE_WHEEL_DIAMETER_INCHES = 3.25; // strafe wheel diameter (in)
constexpr double HDRIVE_STRAFE_OFFSET = 0.0; // strafe wheel forward offset from the robot center (in)
constexpr double HDRIVE_SIDE_MOTOR_A = MPC_MOTOR_A; // side groups motor time-constant (1/s)
constexpr double HDRIVE_SIDE_MOTOR_B = MPC_MOTOR_B * HDRIVE_GEAR_RATIO / DRIVE_GEAR_RATIO; // side groups motor gain constant (rad/s^2 per V)
constexpr double HDRIVE_STRAFE_MOTOR_A = MPC_MOTOR_A; // strafe group motor time-constant (1/s), TODO: identify on the robot
constexpr double HDRIVE_STRAFE_MOTOR_B = MPC_MOTOR_B * HDRIVE_STRAFE_GEAR_RATIO / DRIVE_GEAR_RATIO; // strafe group motor gain constant (rad/s^2 per V), TODO: identify on the robot

enum class DriveType {
    SPLIT_ARCADE,
    TANK
};

/* - - - - - - - - - - - - - - [LIDAR] - - - - - - - - - - - - - - */
// starting values from the LiDAR plan's parameter table; tune with the simulator and robot logs

constexpr std::size_t LIDAR_NUM_SENSORS = 2; // sensors 0 and 1

constexpr double LIDAR_TAU_0 = 6.0;       // starting ICP max match distance before any data (in)
constexpr double LIDAR_THRESHOLD_DECAY = 0.1; // weight of each new correction in the adaptive threshold, ~1/frames it remembers
constexpr double LIDAR_TAU_MIN = 3.0;     // floor on the ICP max match distance (in), the P_hat cell size beta * v
constexpr double LIDAR_TAU_MAX = 12.0;    // ceiling on the ICP max match distance (in), LIDAR_RELOC_TAU_IN; past it is re-localization's job
constexpr double LIDAR_R_MAX = 204.0;     // max range considered, ~ diagonal of a 12 ft field (in)

constexpr int LIDAR_ICP_MIN_CORRESPONDENCES = 3; // fewer matches than this and the 3×3 system isn't solved
constexpr double LIDAR_ICP_MIN_RELATIVE_PIVOT = 1e-9; // eigenvalues of the scaled H below this fraction of the largest are left out as degenerate
constexpr int LIDAR_ICP_MAX_ITERS = 30; // ICP iteration cap for real-time safety
constexpr double LIDAR_ICP_CONVERGENCE = 1e-4; // stop when |delta| is below this (in, rad)

// robot footprint for the self-filter, from the EKF origin (in), TODO (#139/#154): measure on the robot
constexpr double LIDAR_FOOTPRINT_FRONT_IN = 12.0;
constexpr double LIDAR_FOOTPRINT_REAR_IN = 12.0;
constexpr double LIDAR_FOOTPRINT_LEFT_IN = 9.0;
constexpr double LIDAR_FOOTPRINT_RIGHT_IN = 9.0;
constexpr double LIDAR_FOOTPRINT_MARGIN_IN = 1.0; // extra clearance around the footprint (in)

// C1 usable range (in), TODO: measure on hardware
constexpr double LIDAR_R_MIN_IN = 2.0;

constexpr double LIDAR_MASK_EPSILON_RAD = 1e-12; // tolerance on bearing mask edges (rad)

// driver sweep building and sync fit
constexpr std::size_t LIDAR_MAX_SCAN_SAMPLES = 4096; // most samples kept in one sweep
constexpr std::size_t LIDAR_SYNC_FIT_WINDOW = 16; // sync times fitted over this many sweeps, ~1.6 s at 10 Hz
constexpr double LIDAR_SYNC_MAX_SLOPE_ERROR = 0.02; // fitted sample period must stay this close to us_per_sample (fraction)
constexpr double LIDAR_SYNC_RESYNC_US = 3000.0; // sync this late is a read delay once, dropped samples twice in a row (us)

// sensor 0 mount, robot frame, x sideways (+X at heading 0), y forward (+Y at heading 0), yaw CW+, TODO: measure, placeholder values
constexpr double LIDAR_0_X_IN = -4.0;
constexpr double LIDAR_0_Y_IN = 6.0;
constexpr double LIDAR_0_PSI_RAD = 0.0; // mount yaw plus the C1's 0 deg offset, check with a target on the left (should read bearing −90 deg)
constexpr double LIDAR_0_HEIGHT_IN = 1.5; // scan plane height, below the field wall top 

// sensor 1 mount, robot frame, x sideways (+X at heading 0), y forward (+Y at heading 0), yaw CW+, TODO: measure, placeholder values
constexpr double LIDAR_1_X_IN = 4.0;
constexpr double LIDAR_1_Y_IN = 6.0;
constexpr double LIDAR_1_PSI_RAD = 0.0; // mount yaw plus the C1's 0 deg offset, check with a target on the left (should read bearing −90 deg)
constexpr double LIDAR_1_HEIGHT_IN = 1.5; // scan plane height, below the field wall top

// both scans are merged and matched against one static map slice, so the mounts have to be at the same height
static_assert(LIDAR_0_HEIGHT_IN == LIDAR_1_HEIGHT_IN, "both LiDARs must be at the same height");

// odom_ekf_ pose buffer
constexpr int LIDAR_POSE_BUFFER_CAPACITY = 200; // poses kept, 1 s at 200 Hz
constexpr int64_t LIDAR_POSE_EXTRAPOLATE_US = 5000; // poseAt() returns the newest pose up to this far past it (us)
constexpr int64_t LIDAR_POSE_GAP_US = 30000; // gap between odom poses that gets logged (us)
constexpr int64_t LIDAR_POSE_GAP_LOG_US = 1000000; // at most one odom gap log per this long (us)
constexpr double LIDAR_POSE_MIN_HZ = 50.0; // odom rate below this gets logged once (Hz)

// static field map limits, StaticLayer::load rejects a file past them
constexpr double LIDAR_STATIC_MAX_COORD_IN = 10000.0; // largest |x| or |y| a map coordinate can have (in)
constexpr double LIDAR_STATIC_MAX_SAMPLES = 100000.0; // most points one wall or element can sample to
constexpr double LIDAR_STATIC_VOXEL_IN = 1.0; // static map grid cell size (in)
constexpr double LIDAR_STATIC_SPACING_IN = 0.5; // largest gap between static map samples (in)
constexpr double LIDAR_STATIC_EDGE_WARN_IN = 1.0; // load warns if the scan height is this close to its slice's edge (in), tilt may see the next slice
constexpr const char* LIDAR_STATIC_MAP_FILE = "config/field_3d_2026_2027.yaml"; // 3D static field map, loaded as the slice at the LiDAR height, relative to where the program runs
constexpr const char* LIDAR_STATIC_VENUE_FILE = ""; // venue wall offsets (config/field_overrides/<venue>.yaml), "" for none

/* - - - - - - - - - - - - - - [MOCK EKF] - - - - - - - - - - - - - - */
// stand-in EKF for LiDAR tests and the simulator (jetson-nano/src/localization/ekf/mockEkf.cpp)

constexpr double MOCK_EKF_ODOM_RATE_HZ = 100.0; // default odom_ekf_ publish rate (A2)
constexpr int64_t MOCK_EKF_HISTORY_US = 1000000; // how far back mainPoseAt() can look (us)

// fixed covariance put on every mock pose
constexpr double MOCK_EKF_POSE_SIGMA_IN = 0.5; // position std dev (in)
constexpr double MOCK_EKF_POSE_SIGMA_RAD = 0.01; // heading std dev (rad)

// deskew and scan merge
constexpr uint64_t LIDAR_SWEEP_US = 100000; // one C1 sweep at 10 Hz (us)
constexpr int LIDAR_STALE_SWEEPS = 3; // a sensor is stale after this many missed sweeps

// double voxel downsampling parameters
constexpr double LIDAR_VOXEL_IN = 2.0; // map voxel size v (in), 1.5 to 2.0, above the C1's point noise
constexpr double LIDAR_VOXEL_ALPHA = 0.5; // P_merge cell size is alpha * v, in (0, 1]
constexpr double LIDAR_VOXEL_BETA = 1.5; // P_hat cell size is beta * v, in [1, 2]

// pipeline gating and publishing
constexpr bool LIDAR_PUBLISH_ENABLED = true; // publish measurements to main_ekf_ at startup, setPublishing() changes it at runtime
constexpr double LIDAR_GATE_MAX_CORRECTION_IN = 6.0; // reject if ICP moved the guess further than this (in)
constexpr double LIDAR_GATE_MAX_CORRECTION_RAD = 0.1745; // reject if ICP turned the guess more than this (rad), about 10 deg
constexpr int LIDAR_GATE_MIN_STATIC = 30; // reject if fewer correspondences than this hit the static layer
constexpr double LIDAR_GATE_MIN_EIGEN_RATIO = 1e-6; // reject if H's smallest eigenvalue is below this fraction of its largest
constexpr double LIDAR_DEGENERATE_EIGEN_RATIO = 1e-3; // inflate the covariance along eigenvectors of H weaker than this fraction of the largest
constexpr double LIDAR_DEGENERATE_SIGMA_IN = 24.0; // std dev put on a degenerate direction (in), so main_ekf_ ignores it
constexpr double LIDAR_COV_FLOOR_XY_IN = 0.5; // smallest x and y std dev a LiDAR measurement is submitted with (in), tune with the NIS of LiDAR updates. the one LiDAR floor, FullEkf's ICP floor should be removed or kept below it
constexpr double LIDAR_COV_FLOOR_RAD = 0.01; // smallest heading std dev a LiDAR measurement is submitted with (rad), about 0.6 deg
constexpr bool LIDAR_RELOC_ENABLED = false; // re-localization from nearby seeds after repeated rejections, off until the search time (no LiDAR frames while it runs) is measured on the Nano
constexpr int LIDAR_RELOC_REJECTS = 10; // guess-off rejections before re-localization is tried, about 1 s
constexpr double LIDAR_RELOC_STEP_IN = 8.0; // seed spacing around the guess in x and y (in)
constexpr double LIDAR_RELOC_STEP_RAD = 0.26; // seed spacing around the guess in heading (rad), about 15 deg
constexpr double LIDAR_RELOC_TAU_IN = 12.0; // max correspondence distance for the wide seed alignments (in)
constexpr double LIDAR_RELOC_SIGMA_IN = 6.0; // adaptive threshold for the wide seed alignments (in), wide enough to pull in from a seed step away
constexpr double LIDAR_RELOC_MIN_SCORE = 0.8; // best refined seed's fit score must reach this to start a track
constexpr int LIDAR_RELOC_TRACK_FRAMES = 20; // frames to keep tracking from a re-localized pose before going back to main_ekf_'s guess, about 2 s
constexpr double LIDAR_WIDE_RETRY_STATIC_SHARE = 0.7; // below this share of static matches a frame is aligned again wide on the static layer, right fits went down to 0.81 in the sim, check robot logs
constexpr double LIDAR_WIDE_RETRY_MOVE_IN = 1.0; // keep the static-only fit if it ends further than this from the frame's fit (in), the local map was holding it off
constexpr double LIDAR_WIDE_RETRY_MOVE_RAD = 0.02; // same for heading (rad), about 1 deg
constexpr int LIDAR_WARMUP_FRAMES = 10; // passing frames after startup, a pose reset or a re-localization that align wide then static-only and skip the local map, about 1 s
constexpr double LIDAR_AMBIGUITY_MARGIN = 0.02; // the guessed heading's fit score must lead every other 90 deg rotation's by this
constexpr double LIDAR_AMBIGUITY_RESIDUAL_WEIGHT = 0.05; // fit score lost per inch of mean residual, breaks ties between equal inlier ratios
constexpr int LIDAR_AMBIGUITY_EVERY_FRAMES = 10; // re-check the heading this often once it passed, about 1 s at 10 Hz

/* - - - - - - - - - - - - - - [LIDAR DYNAMIC MAP] - - - - - - - - - - - - - - */
// dynamic local map (#145), voxel size is LIDAR_VOXEL_IN
constexpr std::size_t LIDAR_DYN_MAX_PER_VOXEL = 20;     // N_max, new points ignored when full
constexpr double LIDAR_DYN_STATIC_SKIP_MULT = 2.0;      // skip points within this × v of the static layer
constexpr double LIDAR_DYN_RANGE_MAX_IN = 120.0;        // r_max, prune voxels farther than this (in)
constexpr uint64_t LIDAR_DYN_TTL_US = 3000000;          // drop a voxel not re-observed for this long (us)

#endif
