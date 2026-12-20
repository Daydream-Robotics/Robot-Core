#pragma once

#include "config/constants/robotSelect.hpp"

#include <cstddef>
#include <cstdint>

// the #else of each ROBOT_15IN block holds the 24 in bot's values, not tuned yet: the 15 in bot's values unless noted, so their comments describe the 15 in bot's measurements

/* - - - - - - - - - - - - - - [LIDAR] - - - - - - - - - - - - - - */
// starting values from the LiDAR plan's parameter table; tune with the simulator and robot logs

constexpr std::size_t LIDAR_NUM_SENSORS = 2; // LidarSensor::A and LidarSensor::B

constexpr double LIDAR_TAU_0 = 6.0;       // starting ICP max match distance before any data (in)
constexpr double LIDAR_THRESHOLD_DECAY = 0.1; // weight of each new correction in the adaptive threshold, ~1/frames it remembers
constexpr double LIDAR_TAU_MIN = 3.0;     // floor on the ICP max match distance (in), the P_hat cell size beta * v
constexpr double LIDAR_TAU_MAX = 12.0;    // ceiling on the ICP max match distance (in), LIDAR_RELOC_TAU_IN; past it is re-localization's job
constexpr double LIDAR_R_MAX = 204.0;     // max range considered, ~ diagonal of a 12 ft field (in)

constexpr int LIDAR_ICP_MIN_CORRESPONDENCES = 3; // fewer matches than this and the 3×3 system isn't solved
constexpr double LIDAR_ICP_MIN_RELATIVE_PIVOT = 1e-3; // eigenvalues of the scaled H below this fraction of the largest are left out as degenerate, must match LIDAR_DEGENERATE_EIGEN_RATIO
constexpr double LIDAR_ICP_KERNEL_MIN_IN = 0.75; // floor on the Geman-McClure kernel width sigma / 3 (in), about the residual left by map and wall offsets, the C1's own range noise is ~0.05 in. 1.0 made the heading check AMBIGUOUS on ~20% of frames near the field center
constexpr double LIDAR_ICP_MAX_STEP_FRACTION = 0.5; // largest x, y move per ICP iteration, as a fraction of tau

#if defined(ROBOT_15IN)
constexpr int LIDAR_ICP_MAX_ITERS = 32; // ICP iteration cap for real-time safety
#else
constexpr int LIDAR_ICP_MAX_ITERS = 32; // ICP iteration cap for real-time safety
#endif

constexpr double LIDAR_ICP_CONVERGENCE = 1e-4; // stop when |delta| is below this (in, rad)

#if defined(ROBOT_15IN)
// robot footprint for the self-filter, from the EKF origin (in), measured approximately on the 15 in bot
constexpr double LIDAR_FOOTPRINT_FRONT_IN = 10.5;
constexpr double LIDAR_FOOTPRINT_REAR_IN = 7.5;
constexpr double LIDAR_FOOTPRINT_LEFT_IN = 6.5;
constexpr double LIDAR_FOOTPRINT_RIGHT_IN = 6.5;
constexpr double LIDAR_FOOTPRINT_MARGIN_IN = 1.0; // extra clearance around the footprint (in)

// C1 usable range (in), 2.5 drops the standoffs around each C1
constexpr double LIDAR_R_MIN_IN = 2.5;
#else
// robot footprint for the self-filter, from the EKF origin (in), the 24 in bot's drivetrain center is in the middle of its 14.5 in length and 13 in width, the front reaches 8.75 (2026-12-19), grow a side if the mask finds parts past it
constexpr double LIDAR_FOOTPRINT_FRONT_IN = 10.75; // the frame's 8.75 plus the intake, which sticks out 3-4 in: lidar_bench mask saw sensor B's returns from it out to 11.1 in (24 in bot 2026-12-19)
constexpr double LIDAR_FOOTPRINT_REAR_IN = 7.25;
constexpr double LIDAR_FOOTPRINT_LEFT_IN = 6.5;
constexpr double LIDAR_FOOTPRINT_RIGHT_IN = 6.5;
constexpr double LIDAR_FOOTPRINT_MARGIN_IN = 1.0; // extra clearance around the footprint (in)

// C1 usable range (in), 2.5 drops the standoffs around each C1
constexpr double LIDAR_R_MIN_IN = 2.5;
#endif

constexpr double LIDAR_MASK_EPSILON_RAD = 1e-12; // tolerance on bearing mask edges (rad)

#if defined(ROBOT_15IN)
// bearings each C1 sees the robot on, {start, end} in the sensor frame (deg, CW+), clockwise from start to end, may wrap across 180
constexpr double LIDAR_0_MASKS_DEG[][2] = {{-135.0, -96.0}, {-91.0, -78.0}, {173.0, -161.0}, {-6.0, 3.0}}; // sensor A, back-left C1
constexpr double LIDAR_1_MASKS_DEG[][2] = {{-122.0, -117.0}, {-107.0, -95.0}, {-89.0, -80.0}, {-70.0, -62.0}, {170.0, -166.0}}; // sensor B, front-right C1
#else
// bearings each C1 sees the robot on, {start, end} in the sensor frame (deg, CW+), clockwise from start to end, may wrap across 180
// lidar_bench mask on a 30 s self run with the mechanisms moved (24 in bot 2026-12-19): with LIDAR_FOOTPRINT_FRONT_IN 10.75 every return within 15 in
// was inside the footprint, so neither C1 needs a mask. a table can't be empty, so each holds one bearing range the robot's body already hides (no returns in 90% of sweeps)
constexpr double LIDAR_0_MASKS_DEG[][2] = {{-179.0, -176.0}}; // sensor A, back-left C1
constexpr double LIDAR_1_MASKS_DEG[][2] = {{-174.0, -173.0}}; // sensor B, front-right C1
#endif

// driver sweep building and sync fit
constexpr std::size_t LIDAR_MAX_SCAN_SAMPLES = 1024; // most samples kept in one sweep, the robot health runs needed 764
constexpr std::size_t LIDAR_SYNC_FIT_WINDOW = 16; // sync times fitted over this many sweeps, ~1.6 s at 10 Hz
constexpr double LIDAR_SYNC_MAX_SLOPE_ERROR = 0.02; // fitted sample period must stay this close to us_per_sample (fraction)
constexpr double LIDAR_SYNC_RESYNC_US = 3000.0; // resync after two early or two late observations beyond this tolerance (us)

#if defined(ROBOT_15IN)
// sensor A mount (LidarSensor::A), back-left facing backwards, robot frame, x sideways (+X at heading 0), y forward (+Y at heading 0), yaw CW+, from lidar_bench spin (15 in bot 2026-12-15)
constexpr double LIDAR_0_X_IN = -5.0;
constexpr double LIDAR_0_Y_IN = -5.16;
constexpr bool LIDAR_0_INVERTED = false; // true when mounted upside down
constexpr double LIDAR_0_PSI_RAD = -3.0874; // mount yaw plus the C1's 0 deg offset (-176.9 deg)
constexpr double LIDAR_0_HEIGHT_IN = 5.55; // scan plane height from the tile top, below the field wall top, measured 5.5 to 5.6 in on the 15 in bot

// sensor B mount (LidarSensor::B), front-right facing forwards, robot frame, x sideways (+X at heading 0), y forward (+Y at heading 0), yaw CW+, from lidar_bench spin (15 in bot 2026-12-15)
constexpr double LIDAR_1_X_IN = 5.08;
constexpr double LIDAR_1_Y_IN = 5.87;
constexpr bool LIDAR_1_INVERTED = false; // true when mounted upside down
constexpr double LIDAR_1_PSI_RAD = 0.0211; // mount yaw plus the C1's 0 deg offset (+1.2 deg)
constexpr double LIDAR_1_HEIGHT_IN = 5.55; // scan plane height from the tile top, below the field wall top, measured 5.5 to 5.6 in on the 15 in bot

// both scans are merged and matched against one static map slice, so the mounts have to be at the same height
static_assert(LIDAR_0_HEIGHT_IN == LIDAR_1_HEIGHT_IN, "both LiDARs must be at the same height");

// sensor ports and driver settings, used by main.cpp
constexpr bool LIDAR_ENABLED = true; // false runs without LiDAR localization even when the static map loads
constexpr const char* LIDAR_0_DEVICE = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_121c191d631df11196bbc6e40f0f12f8-if00-port0"; // sensor A's port, its /dev/serial/by-id/ link (follows the C1's adapter, not the hub port), "" skips sensor A
constexpr const char* LIDAR_1_DEVICE = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_9e24d300ea31f111999f8f5f30d20014-if00-port0"; // sensor B's port, its /dev/serial/by-id/ link, "" skips sensor B
constexpr const char* LIDAR_0_SERIAL = "EC95FC8DC4E09DCAB7939AF76F345071"; // sensor A's C1 serial (32 hex digits, not the USB adapter's), the driver refuses another C1, "" skips the check
constexpr const char* LIDAR_1_SERIAL = "57B2FC8DC4E09DCBB7949EF9D414547E"; // sensor B's C1 serial, "" skips the check
#else
// sensor A mount (LidarSensor::A), back-left facing backwards, robot frame, x sideways (+X at heading 0), y forward (+Y at heading 0), yaw CW+
// lidar_bench spin (24 in bot 2026-12-19): x and y the mean of 2 spins (-5.397, -5.323 rms 0.10 in and -5.479, -5.290 rms 0.13 in), psi from the 2 spins that agreed
// (-177.81 and -177.78 deg, the third -177.32 had 0.70 deg rms). a first spin with the robot 2.4 in off its tape fit 0.8 in rms and was dropped.
// a spin can't tell mount yaw from the start heading, so psi comes from lidar_bench mount at 3 taped seam crossings (-179.20, -179.18, -179.16 deg),
// 1.40 deg under the spins, and x, y are the spin's turned by those 1.40 deg (a start heading error turns the fitted mount by the same angle)
constexpr double LIDAR_0_X_IN = -5.31;
constexpr double LIDAR_0_Y_IN = -5.44;
constexpr bool LIDAR_0_INVERTED = false; // true when mounted upside down
constexpr double LIDAR_0_PSI_RAD = -3.12730; // mount yaw plus the C1's 0 deg offset, -179.18 deg
constexpr double LIDAR_0_HEIGHT_IN = 5.75; // scan plane height from the tile top, measured 5.75 in on the 24 in bot (2026-12-19). only 0.07 in under the 5.82 in slice edge where goals 1-4 end, so tilt makes them come and go. the C1s can't be lowered on this bot, the back-left one was tilted about 2.6 deg nose down and shimmed as level as it goes

// sensor B mount (LidarSensor::B), front-right facing forwards, robot frame, x sideways (+X at heading 0), y forward (+Y at heading 0), yaw CW+
// lidar_bench spin (24 in bot 2026-12-19): 0.09 in and 0.39 deg rms, standard error 0.03 in and 0.16 deg over 226 deg in 6 stops, psi matched the dropped first spin's +2.00 deg.
// another spin fit only its first stop and couldn't solve. psi from lidar_bench mount at 3 taped seam crossings (+0.70, +0.88, +0.77 deg), 1.23 deg under
// the spin, and x, y are the spin's turned by those 1.23 deg, same as sensor A
constexpr double LIDAR_1_X_IN = 5.07;
constexpr double LIDAR_1_Y_IN = 5.62;
constexpr bool LIDAR_1_INVERTED = false; // true when mounted upside down
constexpr double LIDAR_1_PSI_RAD = 0.01369; // mount yaw plus the C1's 0 deg offset, +0.78 deg
constexpr double LIDAR_1_HEIGHT_IN = 5.75; // scan plane height from the tile top, measured 5.75 in on the 24 in bot (2026-12-19), see LIDAR_0_HEIGHT_IN

// both scans are merged and matched against one static map slice, so the mounts have to be at the same height
static_assert(LIDAR_0_HEIGHT_IN == LIDAR_1_HEIGHT_IN, "both LiDARs must be at the same height");

// sensor ports and driver settings, used by main.cpp
constexpr bool LIDAR_ENABLED = true; // false runs without LiDAR localization even when the static map loads
constexpr const char* LIDAR_0_DEVICE = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_7200913cc31df111a9c9c4e40f0f12f8-if00-port0"; // sensor A's port (back-left C1 on the 24 in bot's Orin, 2026-12-19), its /dev/serial/by-id/ link (follows the C1's adapter, not the hub port), "" skips sensor A
constexpr const char* LIDAR_1_DEVICE = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_b27201079f1df1119d42c0e40f0f12f8-if00-port0"; // sensor B's port (front-right C1), its /dev/serial/by-id/ link, "" skips sensor B
constexpr const char* LIDAR_0_SERIAL = "B89AFC8DC4E09DCAB7939AF73B3B5071"; // sensor A's C1 serial (32 hex digits, not the USB adapter's), the driver refuses another C1, "" skips the check
constexpr const char* LIDAR_1_SERIAL = "B898FC8DC4E09DCAB7939AF73B395071"; // sensor B's C1 serial, "" skips the check
#endif

constexpr int LIDAR_BAUD = 460800; // C1 UART baud

#if defined(ROBOT_15IN)
constexpr uint64_t LIDAR_0_LATENCY_US = 5900; // sensor A's UART latency from the bench's latency test (us), both sensors fit together (15 in bot 2026-12-15)
constexpr uint64_t LIDAR_1_LATENCY_US = 5900; // sensor B's UART latency from the bench's latency test (us), both sensors fit together (15 in bot 2026-12-15)
#else
constexpr uint64_t LIDAR_0_LATENCY_US = 3500; // sensor A's UART latency from the bench's latency test (us), both sensors fit together on a 360 deg spin, 0.53 deg rms (24 in bot 2026-12-19)
constexpr uint64_t LIDAR_1_LATENCY_US = 3500; // sensor B's UART latency from the bench's latency test (us), both sensors fit together on a 360 deg spin, 0.53 deg rms (24 in bot 2026-12-19)
#endif

// odom_ekf_ pose buffer
constexpr int LIDAR_POSE_BUFFER_CAPACITY = 200; // poses kept, 1 s at 200 Hz
constexpr int64_t LIDAR_POSE_EXTRAPOLATE_US = 5000; // poseAt() extrapolates at constant velocity up to this far past the newest pose (us)
constexpr int64_t LIDAR_POSE_GAP_US = 30000; // gap between odom poses that gets logged, poseAt() doesn't blend across it or extrapolate from it (us)
constexpr int64_t LIDAR_POSE_GAP_LOG_US = 1000000; // at most one odom gap log per this long (us)
constexpr double LIDAR_POSE_MIN_HZ = 50.0; // odom rate below this gets logged once (Hz)

// static field map limits, StaticLayer::load rejects a file past them
constexpr double LIDAR_STATIC_MAX_COORD_IN = 10000.0; // largest |x| or |y| a map coordinate can have (in)
constexpr double LIDAR_STATIC_MAX_SAMPLES = 100000.0; // most points one wall or element can sample to
constexpr double LIDAR_STATIC_VOXEL_IN = 1.0; // static map grid cell size (in), its nearest-distance table reaches max(LIDAR_TAU_MAX, LIDAR_RELOC_TAU_IN) plus a cell
constexpr int64_t LIDAR_STATIC_MAX_GRID_CELLS = 1000000; // most cells the static map grid can have, load fails past it. the field is about 30000 at 1 in cells
constexpr double LIDAR_STATIC_SPACING_IN = 0.5; // largest gap between static map samples (in)
constexpr double LIDAR_STATIC_EDGE_WARN_IN = 1.0; // load and field_map_tool slice warn if the scan height is this close to its slice's edge (in), mount height error may see the next slice
constexpr double LIDAR_STATIC_TILT_WARN_DEG = 0.5; // load warns if a scan plane tilted this much leaves its slice within LIDAR_R_MAX (deg), TODO: measure the mount tilt
constexpr const char* LIDAR_STATIC_MAP_FILE = "config/field_3d_2026_2027.yaml"; // 3D static field map, loaded as the slice at the LiDAR height, relative to where the program runs or to the program's folder or a folder above it
constexpr const char* LIDAR_STATIC_VENUE_FILE = ""; // venue wall offsets (config/field_overrides/<venue>.yaml), "" for none

// deskew and scan merge
constexpr uint64_t LIDAR_SWEEP_US = 100000; // one C1 sweep at 10 Hz (us)
constexpr int LIDAR_STALE_SWEEPS = 3; // a sensor is stale after this many missed sweeps

// double voxel downsampling parameters
constexpr double LIDAR_VOXEL_IN = 2.0; // map voxel size v (in), 1.5 to 2.0, above the C1's point noise
constexpr double LIDAR_VOXEL_ALPHA = 0.5; // P_merge cell size is alpha * v, in (0, 1]
constexpr double LIDAR_VOXEL_BETA = 1.5; // P_hat cell size is beta * v, in [1, 2]

// pipeline gating and publishing
constexpr bool LIDAR_PUBLISH_ENABLED = true; // publish measurements to main_ekf_ at startup, setPublishing() changes it at runtime
constexpr double LIDAR_STATS_PRINT_SEC = 5.0; // prints how the registration frames ended this often (s), 0 turns it off
constexpr double LIDAR_GATE_MAX_CORRECTION_IN = 8.0; // reject if ICP moved the guess further than this (in)
constexpr double LIDAR_GATE_MAX_CORRECTION_RAD = 0.1745; // reject if ICP turned the guess more than this (rad), about 10 deg
constexpr int LIDAR_GATE_MIN_STATIC = 30; // reject if fewer correspondences than this hit the static layer
constexpr double LIDAR_GATE_MIN_INLIER_RATIO = 0.3; // reject if fewer than this share of P_hat matched a map point, TODO: tune with robot logs
constexpr double LIDAR_NOT_CONVERGED_COV_SCALE = 4.0; // covariance multiplier for an ICP result that stopped before converging, 2x the std dev
constexpr double LIDAR_THRESHOLD_WIDEN = 0.3; // per guess-off rejection, how far the adaptive threshold's average moves toward LIDAR_TAU_MAX, ~5 rejections to reach 11 in from the floor
constexpr int LIDAR_RECOVERY_FRAMES = 5; // consecutive agreeing CORRECTION_TOO_LARGE frames that start a track from their pose, about 0.5 s
constexpr double LIDAR_RECOVERY_AGREE_IN = 2.0; // a too-large frame agrees with the last one if their poses, moved by odom, are this close (in)
constexpr double LIDAR_RECOVERY_AGREE_RAD = 0.035; // same for heading (rad), about 2 deg
constexpr double LIDAR_DEGENERATE_EIGEN_RATIO = 1e-3; // inflate the covariance along eigenvectors of H weaker than this fraction of the largest
// ICP leaves out the same directions the covariance inflates
static_assert(LIDAR_ICP_MIN_RELATIVE_PIVOT == LIDAR_DEGENERATE_EIGEN_RATIO, "ICP's degenerate cutoff must match the covariance's");
constexpr double LIDAR_DEGENERATE_SIGMA_IN = 24.0; // std dev put on a degenerate direction (in), so main_ekf_ ignores it
constexpr double LIDAR_COV_FLOOR_XY_IN = 0.35; // smallest x and y std dev a LiDAR measurement is submitted with (in), tune with the NIS of LiDAR updates. the one LiDAR floor, FullEkf's ICP floor should be removed or kept below it
constexpr double LIDAR_COV_FLOOR_RAD = 0.012; // smallest heading std dev a LiDAR measurement is submitted with (rad), about 0.7 deg

#if defined(ROBOT_15IN)
constexpr bool LIDAR_RELOC_ENABLED = true; // re-localization from nearby seeds after repeated rejections, the search takes up to 224 ms on the Nano (about 2 sweeps of LIDAR_SWEEP_US with no LiDAR frames)
#else
constexpr bool LIDAR_RELOC_ENABLED = true; // re-localization from nearby seeds after repeated rejections, the search takes up to 224 ms on the 15 in bot's Nano (about 2 sweeps of LIDAR_SWEEP_US with no LiDAR frames)
#endif

constexpr int LIDAR_RELOC_REJECTS = 10; // guess-off rejections before re-localization is tried, about 1 s
constexpr double LIDAR_RELOC_STEP_IN = 11.3; // seed spacing around the guess in x and y (in)
constexpr double LIDAR_RELOC_STEP_RAD = 0.35; // seed spacing around the guess in heading (rad), about 20 deg
constexpr double LIDAR_RELOC_AMBIGUOUS_IN = 8.0; // a seed fit ending further than this from the best one that scores within LIDAR_AMBIGUITY_MARGIN of it makes the search ambiguous (in), kept apart from the seed spacing
constexpr double LIDAR_RELOC_AMBIGUOUS_RAD = 0.26; // same for heading (rad), about 15 deg
constexpr double LIDAR_RELOC_TAU_IN = 12.0; // max correspondence distance for the wide seed alignments (in)
constexpr double LIDAR_RELOC_SIGMA_IN = 6.0; // adaptive threshold for the wide seed alignments (in), the true pose is at most half a seed step (5.65 in) from the nearest seed in x and in y
constexpr double LIDAR_RELOC_MIN_SCORE = 0.8; // best refined seed's fit score must reach this to start a track
constexpr int LIDAR_RELOC_TRACK_FRAMES = 20; // frames to keep tracking from a re-localized pose before going back to main_ekf_'s guess, about 2 s
constexpr double LIDAR_WIDE_RETRY_STATIC_SHARE = 0.7; // below this share of static matches a frame is aligned again wide on the static layer, right fits went down to 0.81 in the sim, check robot logs
constexpr double LIDAR_WIDE_RETRY_MOVE_IN = 1.0; // keep the static-only fit if it ends further than this from the frame's fit (in), the local map was holding it off
constexpr double LIDAR_WIDE_RETRY_MOVE_RAD = 0.02; // same for heading (rad), about 1 deg
constexpr int LIDAR_WARMUP_FRAMES = 10; // passing frames after startup, a pose reset or a re-localization that align wide then static-only and skip the local map, about 1 s
constexpr double LIDAR_AMBIGUITY_MARGIN = 0.02; // the guessed heading's fit score must lead every other 90 deg rotation's by this
constexpr double LIDAR_AMBIGUITY_RESIDUAL_WEIGHT = 0.05; // fit score lost per inch of mean residual, breaks ties between equal inlier ratios
constexpr int LIDAR_AMBIGUITY_EVERY_FRAMES = 10; // re-check the heading this often once it passed, about 1 s at 10 Hz
constexpr int LIDAR_HEADING_WRONG_CHECKS = 3; // heading checks in a row that must find WRONG before it's latched until the next pose reset, about 0.3 s

/* - - - - - - - - - - - - - - [LIDAR DYNAMIC MAP] - - - - - - - - - - - - - - */
// dynamic local map (#145), voxel size is LIDAR_VOXEL_IN
constexpr std::size_t LIDAR_DYN_MAX_PER_VOXEL = 20; // N_max, new points ignored when full
constexpr double LIDAR_DYN_STATIC_SKIP_MULT = 2.0; // skip points within this × v of the static layer
constexpr double LIDAR_DYN_RANGE_MAX_IN = 120.0; // r_max, prune voxels farther than this (in)
constexpr uint64_t LIDAR_DYN_TTL_US = 3000000; // drop a voxel not re-observed for this long (us)
