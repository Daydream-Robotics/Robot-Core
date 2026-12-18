#pragma once

#include "config/constants/robotSelect.hpp"

#include <cstddef>
#include <cstdint>

// the #else of each ROBOT_15IN block holds the 24 in bot's values, not tuned yet: the 15 in bot's values unless noted, so their comments describe the 15 in bot's measurements

/* - - - - - - - - - - - - - - [FULL EKF] - - - - - - - - - - - - - - */
// starting guesses, tune with robot logs (jetson-nano/src/localization/ekf/fullEkf.cpp)

#if defined(ROBOT_15IN)
// extra process noise per predict, for what odometry can't see (collisions, being pushed)
constexpr double FULL_EKF_Q_EXTRA_XY_SIGMA = 0.01; // per-cycle position std dev (in)
constexpr double FULL_EKF_Q_EXTRA_THETA_SIGMA = 0.0005; // per-cycle heading std dev (rad)
#else
// extra process noise per predict, for what odometry can't see (collisions, being pushed)
constexpr double FULL_EKF_Q_EXTRA_XY_SIGMA = 0.01; // per-cycle position std dev (in)
constexpr double FULL_EKF_Q_EXTRA_THETA_SIGMA = 0.0005; // per-cycle heading std dev (rad)
#endif

// update gate on d^2 = nu^T S^-1 nu, chi-squared 3 DOF at 99%
constexpr double FULL_EKF_GATE = 11.34;

#if defined(ROBOT_15IN)
// floor on the KISS-ICP measurement covariance
constexpr double FULL_EKF_ICP_MIN_XY_SIGMA = 0.25; // position std dev (in)
constexpr double FULL_EKF_ICP_MIN_THETA_SIGMA = 0.005; // heading std dev (rad), about 0.3 deg
#else
// floor on the KISS-ICP measurement covariance
constexpr double FULL_EKF_ICP_MIN_XY_SIGMA = 0.25; // position std dev (in)
constexpr double FULL_EKF_ICP_MIN_THETA_SIGMA = 0.005; // heading std dev (rad), about 0.3 deg
#endif

// recovery: after this many consecutive gate rejections, P is raised to the recovery covariance
constexpr int FULL_EKF_RECOVERY_REJECTS = 5; // about 0.5 s of ICP
constexpr double FULL_EKF_RECOVERY_XY_SIGMA = 12.0; // recovery position std dev (in)
constexpr double FULL_EKF_RECOVERY_THETA_SIGMA = 0.26; // recovery heading std dev (rad)

// history for late measurements, about 1 s at 10 ms cycles
constexpr int FULL_EKF_HISTORY_SIZE = 100;

// most measurements waiting for a predict() that reaches their stamp, the longest waiting is dropped past this.
// normally 0 or 1 wait, this only fills if predict() stops (link down) while measurements keep arriving
constexpr int FULL_EKF_PENDING_MAX = 50; // about 5 s of ICP at 10 Hz

// start pose covariance for setPose() at a known start position
constexpr double FULL_EKF_INIT_XY_SIGMA = 1.0; // start position std dev (in)
constexpr double FULL_EKF_INIT_THETA_SIGMA = 0.035; // start heading std dev (rad), about 2 deg

/* - - - - - - - - - - - - - - [EKF LOOP] - - - - - - - - - - - - - - */
// runs both EKFs on the Nano and feeds main_ekf_ to the MPC (jetson-nano/src/localization/ekf/ekfLoop.cpp)

constexpr int EKF_SAMPLE_WAIT_MS = 20; // the EKF thread steps once per link sample, and wakes at least this often to check for stop() (ms)
constexpr std::size_t EKF_SAMPLE_QUEUE_MAX = 50; // link samples waiting for the EKF thread, the oldest is dropped past this (0.5 s at 100 Hz)
constexpr int64_t EKF_POSE_MAX_AGE_US = 30000; // normal pose age: link latency + up to one 10 ms state period since the last step (us). the MPC moves the pose forward over its age
constexpr int64_t EKF_POSE_AGE_WARN_US = 1000000; // at most one pose-age warning per this long (us)
constexpr int64_t EKF_STALE_US = 100000; // no sample, or no main_ekf_ update, for this long means unhealthy, so the MPC stops (us)
constexpr int EKF_PREDICT_ONLY_MAX_CYCLES = 10; // odom_ekf_ cycles in a row with no measurement applied before main_ekf_'s pose is unhealthy, so the MPC stops (100 ms at 100 Hz)

/* - - - - - - - - - - - - - - [EKF LOG] - - - - - - - - - - - - - - */
// Phase E logging, replay and consistency checks (jetson-nano/src/localization/ekf/log/, common-utils/ekf/ekfReplay.cpp)

constexpr const char* EKF_LOG_ROOT = "logs/ekf"; // each run gets its own folder under this, relative to the working directory
constexpr double EKF_CALIB_LEG_GAP_SEC = 0.1; // ekf_calib ends a tracking_repeat leg after the wheel is still this long (s)
constexpr double EKF_CALIB_MOTOR_SKIP_SEC = 0.1; // ekf_calib's motor_step fit leaves out this much of each leg's start, the drive's slack makes the wheels jump there (s)
constexpr double EKF_CALIB_MOTOR_FRICTION_MAX_V = 1.5; // largest friction voltage ekf_calib's motor_step fit tries (V)
constexpr double EKF_CALIB_MOTOR_DEAD_MAX_SEC = 0.16; // longest dead time ekf_calib's motor_step fit tries, in 4 ms steps (s)
constexpr double EKF_CALIB_MOTOR_GLITCH_RAD_S = 3.0; // ekf_calib's motor_step fit drops a wheel speed this far from the median of its 5 neighbours (rad/s)
constexpr double EKF_CALIB_MOTOR_MIN_LEG_SEC = 0.3; // ekf_calib's motor_step fit skips voltage legs shorter than this (s)
constexpr int EKF_CALIB_SEARCH_RUNS = 10; // ekf_calib without a folder searches this many of the newest runs for one with the routine armed
constexpr int EKF_CALIB_SLIP_RUNS = 4; // ekf_calib's slip fit without folders uses this many of the newest runs with turns at speed
constexpr double EKF_CALIB_SLIP_MIN_SPEED = 8.0; // ekf_calib's slip fit leaves out rows slower than this (in/s)
constexpr double EKF_CALIB_SLIP_MIN_TURN = 0.3; // ekf_calib's slip fit counts a row as turning if its turn rate is over this, a run needs EKF_CALIB_SLIP_MIN_ROWS of them (rad/s)
constexpr int EKF_CALIB_SLIP_MIN_ROWS = 100; // ekf_calib's slip fit skips a run with fewer turning rows at speed than this
constexpr double EKF_CALIB_SLIP_MAX_LAG_S = 0.25; // largest slide lag ekf_calib's slip fit tries, in 0.01 s steps (s)
constexpr double EKF_CALIB_SLIP_GAP_SEC = 0.1; // ekf_calib's slip fit splits main.csv at a time gap this long (s)
constexpr double EKF_CALIB_SLIP_RESET_IN = 5.0; // ekf_calib's slip fit splits main.csv at a pose jump this far (in)
constexpr int EKF_CALIB_SLIP_DERIV_HALF = 3; // ekf_calib's slip fit takes speeds from a line fit over this many rows each side
constexpr std::size_t EKF_LOG_QUEUE_MAX = 8192; // lines waiting for the writer thread, more are dropped and counted
constexpr uint64_t EKF_LOG_MAX_BYTES = 300ull * 1024 * 1024; // one run folder stops growing past this, about 25 min of enabled logging
constexpr int EKF_LOG_FLUSH_MS = 200; // writer thread flushes the files at least this often (ms)
constexpr int EKF_POSE_DOF = 3; // degrees of freedom of a pose measurement and of main_ekf_'s state (x, y, theta)
constexpr double EKF_CONSISTENCY_CONFIDENCE = 0.95; // two-sided confidence for the NIS and NEES mean bounds

/* - - - - - - - - - - - - - - [MOCK EKF] - - - - - - - - - - - - - - */
// stand-in odom_ekf_ for LiDAR tests and the simulator, with a real FullEkf as main_ekf_ (jetson-nano/src/localization/ekf/mockEkf.cpp)

constexpr double MOCK_EKF_ODOM_RATE_HZ = 100.0; // default odom_ekf_ publish rate (A2)

// fixed covariance put on every mock odom_ekf_ pose
constexpr double MOCK_EKF_POSE_SIGMA_IN = 0.5; // position std dev (in)
constexpr double MOCK_EKF_POSE_SIGMA_RAD = 0.01; // heading std dev (rad)

// floor on each step's increment std dev fed to main_ekf_, so drift-free odometry still has a valid covariance
constexpr double MOCK_EKF_STEP_SIGMA_IN = 0.001; // position (in)
constexpr double MOCK_EKF_STEP_SIGMA_RAD = 1e-5; // heading (rad)
