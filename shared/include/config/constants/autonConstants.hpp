#pragma once

#include "config/constants/robotSelect.hpp"

// the #else of each ROBOT_15IN block holds the 24 in bot's values

/* - - - - - - - - - - - - - - [PATH FOLLOWING] - - - - - - - - - - - - - - */
constexpr double PATH_SEARCH_AHEAD = 6.0; // in, how far past the last progress the closest-point search looks
#if defined(ROBOT_15IN)
constexpr double PATH_KICK_S = 0.2; // a path's robot counts as stuck once its measured pose hasn't moved PATH_KICK_MOVE_IN or turned PATH_KICK_TURN_RAD for this long (s)
constexpr double PATH_KICK_MOVE_IN = 0.15; // least move that counts as not stuck for PATH_KICK_S (in)
constexpr double PATH_KICK_TURN_RAD = 0.02; // least turn that counts as not stuck for PATH_KICK_S (rad, about 1.1 deg)
constexpr double PATH_KICK_MV = 2600.0; // a stuck tank drive's MPC command is scaled up so its larger side gets at least this, growing by PATH_SETTLE_RAMP_MV_PER_S (mV), the 15 in bot sat at -1.1 / +2.1 V in a 2.6 in hook and breaks free at 2300-2900 (2026-12-15)
constexpr double PATH_ABORT_S = 1.5; // a path stops if its progress doesn't grow by PATH_ABORT_PROGRESS_IN for this long before the end settle (s), the 15 in bot sat 8 s below breakaway voltage in a 2.6 in hook (2026-12-14)
constexpr double PATH_ABORT_PROGRESS_IN = 0.5; // least growth in progress along the path that counts as moving for PATH_ABORT_S (in)
constexpr double PATH_SEARCH_MARGIN_IN = 1.0; // the search also looks no further than the robot moved since the last step plus this (in), the 15 in bot's search jumped 11.7 in across a hook tip in 2 steps on the sharp curves path (2026-12-14)
#else
constexpr double PATH_KICK_S = 0.2; // a path's robot counts as stuck once its measured pose hasn't moved PATH_KICK_MOVE_IN or turned PATH_KICK_TURN_RAD for this long (s)
constexpr double PATH_KICK_MOVE_IN = 0.15; // least move that counts as not stuck for PATH_KICK_S (in)
constexpr double PATH_KICK_TURN_RAD = 0.02; // least turn that counts as not stuck for PATH_KICK_S (rad, about 1.1 deg)
constexpr double PATH_KICK_MV = 2600.0; // a stuck tank drive's MPC command is scaled up so its larger side gets at least this, growing by PATH_SETTLE_RAMP_MV_PER_S (mV), the 15 in bot sat at -1.1 / +2.1 V in a 2.6 in hook and breaks free at 2300-2900 (2026-12-15)
constexpr double PATH_ABORT_S = 1.5; // a path stops if its progress doesn't grow by PATH_ABORT_PROGRESS_IN for this long before the end settle (s), the 15 in bot sat 8 s below breakaway voltage in a 2.6 in hook (2026-12-14)
constexpr double PATH_ABORT_PROGRESS_IN = 0.5; // least growth in progress along the path that counts as moving for PATH_ABORT_S (in)
constexpr double PATH_SEARCH_MARGIN_IN = 1.0; // the search also looks no further than the robot moved since the last step plus this (in), the 15 in bot's search jumped 11.7 in across a hook tip in 2 steps on the sharp curves path (2026-12-14)
#endif

/* - - - - - - - - - - - - - - [AUTON] - - - - - - - - - - - - - - */
// turns in place (PathFollower::setTurn) and straights (PathFollower::setStraight) on the Nano
#if defined(ROBOT_15IN)
constexpr double AUTON_TURN_PUSH_RATE_RAD_S = 0.5; // a tank drive turn's least voltage (AUTON_TURN_PUSH_MAX_RAD) stops while the robot turns toward the target faster than this, it's for breaking away from rest (rad/s). without it the push held 1850 mV over the last 15 deg of a 90 deg turn at 1.6-2.2 rad/s against the MPC's braking, overshot 1.2-2.2 deg and rocked across the target 3 times, about 1.0 s against a 0.67 s profile (15 in bot 2026-12-21)
constexpr double AUTON_TURN_UNWIND_RAD = 0.0087; // a turn's done check and push aim this far past the target in the turning direction (rad, about 0.5 deg): once the motors let go the tires untwist and the robot eases back 0.6-0.9 deg against the turn, 180 deg turns that stopped 0.3-0.7 deg short ended 1.0-1.5 deg short. at 0.7 deg with a 0.25 deg short side the 180s ended within 0.12 deg but every turn pushed its last 0.2 s and the 90s scattered 0-0.9 deg (15 in bot 2026-12-21)
constexpr double AUTON_TURN_SHORT_TOLERANCE_RAD = 0.0087; // a turn stopped short of that aim point counts as there only within this (rad, about 0.5 deg), past it AUTON_TURN_TOLERANCE_RAD applies, so a short stop gets pushed in instead of ending inside the tolerance
constexpr double AUTON_TURN_OMEGA_MAX = 7.5; // fastest turn rate of the turn profile (rad/s)
constexpr double AUTON_TURN_ALPHA_MAX = 14.0; // turn accel and decel of the profile (rad/s^2)
constexpr double AUTON_TURN_FRICTION_V = 1.8; // friction voltage for turning in place (V), higher than MPC_MOTOR_FRICTION_V because all wheels scrub laterally. at 1.4 with AUTON_TURN_PUSH_RATE_RAD_S the MPC eased to 0.4 V for the last 3 deg of a 90 deg turn and the robot stopped 1.7-1.9 deg short until the push crept it in, 0.92 s against a 0.67 s profile, breakaway from rest is 1.86-1.98 V (15 in bot 2026-12-21)
constexpr double AUTON_TURN_TOLERANCE_RAD = 0.0175; // heading within this of the target counts as there (rad, about 1.0 deg)
constexpr double AUTON_TURN_SETTLE_RAD_S = 0.2; // turn rate under this counts as stopped (rad/s)
constexpr double AUTON_TURN_TIMEOUT_S = 1.0; // a turn ends this long after its profile does even if it isn't there (s)
constexpr double AUTON_TURN_SETTLE_HANDOVER_S = 0.25; // a tank drive turn that isn't there this long after its profile ends hands over to the path settle (s)
constexpr double AUTON_TURN_PUSH_MAX_RAD = 0.5; // a tank drive turn gets at least PATH_SETTLE_MIN_MV per side while its heading error is under this (rad, about 29 deg)
constexpr double AUTON_TURN_COAST_LEAD_S = 0.065; // that least voltage stops once the turn rate reaches the target within this (s)
constexpr double PATH_SETTLE_TOLERANCE_RAD = 0.014; // a path ends once its measured heading is within this of the end heading (rad, about 0.8 deg), until then the MPC turns in place to it
constexpr double PATH_SETTLE_FLIP_TOLERANCE_RAD = 0.0175; // if the settle's turning direction flipped once a stop within this of the end heading also ends the path (rad, about 1.0 deg), the 15 in bot rocked 1-2.4 deg each way for 1.2 s at PATH_SETTLE_TOLERANCE_RAD (2026-12-15)
constexpr double PATH_SETTLE_STALL_IN = 1.5; // the settle also starts if the robot stopped within this of the path end (in), the 15 in bot sat 0.3 s at 1 in short with too little voltage to move (2026-12-14)
constexpr double PATH_SETTLE_STALL_S = 0.3; // the robot counts as stopped for PATH_SETTLE_STALL_IN once its distance to the end hasn't dropped for this long (s), wheel speed noise kept a 0.5 rad/s check from seeing a 1.7 s stall (2026-12-14)
constexpr double PATH_SETTLE_STALL_PROGRESS_IN = 0.25; // least drop in the distance to the end that counts as still moving (in), the path samples are 0.25 in apart
constexpr double PATH_SETTLE_RATE_RAD_S = 0.1; // a path ends only once its measured turn rate is under this (rad/s)
constexpr double PATH_SETTLE_MIN_MV = 1850.0; // least voltage each tank drive side gets in the turning direction when a settle starts or flips direction (mV), the 15 in bot stalled 9 deg off at 800 and 5-8 deg off at 1500, starts turning in place at 1860-1980 and turned at 3000 (2026-12-15)
constexpr double PATH_SETTLE_RAMP_MV_PER_S = 6000.0; // how fast the settle's least voltage grows while the heading isn't there (mV/s), from PATH_SETTLE_MIN_MV it reaches 3000 after about 0.19 s and 3350 after 0.25 s
constexpr double PATH_SETTLE_LEAD_S = 0.12; // the settle stops pushing once the turn rate reaches the end heading within this (s), at 0.1 it rocked 1.5 deg each way for 0.8 s (2026-12-14), with the friction model it coasts 0.6-1.1 deg from 20 deg/s and at 0.2 stopped 1 deg short and needed a second push (2026-12-15)
constexpr double PATH_SETTLE_LEAD_SLOW_S = 0.1; // the settle's turn lead when it turns slower than PATH_SETTLE_LEAD_SLOW_RAD_S (s), the 15 in bot coasted 0.4-1.0 deg from 10-17 deg/s and stopped 1 deg short at 0.2 (2026-12-14)
constexpr double PATH_SETTLE_PULSE_RAD = 0.052; // under this heading error the settle stops its push once the turn rate passes PATH_SETTLE_PULSE_RATE_RAD_S (rad, about 3 deg), the 15 in bot's least push reached 31-42 deg/s and coasted 1.7-2.6 deg past a 1.2 deg error 6 times in 1.1 s (2026-12-15)
constexpr double PATH_SETTLE_PULSE_RATE_RAD_S = 0.15; // turn rate toward the end heading that ends a push under PATH_SETTLE_PULSE_RAD (rad/s, about 9 deg/s)
constexpr double PATH_SETTLE_PULSE_S = 0.06; // longest push under PATH_SETTLE_PULSE_RAD (s), 3 steps, the 15 in bot only started turning at the third step and pushes cut by PATH_SETTLE_PULSE_RATE_RAD_S still coasted 2.3-3 deg (2026-12-15)
constexpr double PATH_SETTLE_PULSE_WAIT_S = 0.12; // least coast after a pulse before the next push (s), about the command delay so the pulse acts first
constexpr double PATH_SETTLE_LEAD_SLOW_RAD_S = 0.15; // turn rate under this uses PATH_SETTLE_LEAD_SLOW_S (rad/s, about 9 deg/s), at 0.35 the 15 in bot broke free at 2.2-2.4 V and coasted 1-2.4 deg past the end heading (2026-12-15)
constexpr double PATH_SETTLE_TIMEOUT_S = 1.2; // a path ends this long after reaching its end even if the robot isn't on the end point and heading (s), long enough to drive the last inch, turn about 25 deg in place and settle under 1 deg
constexpr double PATH_SETTLE_ALONG_TOLERANCE_IN = 0.3; // the settle drives forward or back until the robot is within this of the end point along the end heading (in), the 15 in bot stopped 0.8-1.2 in short without it, rocked 0.6-0.9 in each way at 0.25 before the slide lead (2026-12-14) and stopped 0.1-0.4 in short at 0.5 (2026-12-15)
constexpr double PATH_SETTLE_ALONG_FORWARD_MV = 2600.0; // least voltage both tank drive sides get forward when the along push starts (mV), the 15 in bot breaks free at 2850-3200 forward (2026-12-14)
constexpr double PATH_SETTLE_ALONG_REVERSE_MV = 2000.0; // least voltage both tank drive sides get back when the along push starts (mV), the 15 in bot breaks free at 2250-2350 back (2026-12-14)
constexpr double PATH_SETTLE_ALONG_ROLL_IN_S = 4.0; // the settle starts once the robot closes on the end slower than this within PATH_SETTLE_STALL_IN, and a robot coasting in slower than this gets the least along push so it doesn't stop short (in/s), the 15 in bot slows about 70 in/s^2 at low voltage, responds about 50 ms late and stopped 1 in short 0.15-0.2 s before the stall rule fired (2026-12-14)
constexpr double PATH_SETTLE_ALONG_OVERSHOOT_IN = 0.75; // a robot stopped within this past the end point in the direction of the last along push counts as on it (in), the 15 in bot slid 0.53-0.8 in after a push (2026-12-14)
constexpr double PATH_SETTLE_ALONG_SLIDE_IN = 0.3; // the along push also stops this much early once the robot moves (in), the 15 in bot slid 0.43-0.6 in after a push stopped (2026-12-14)
constexpr double PATH_SETTLE_ALONG_STOPPED_IN_S = 1.0; // speed along the end heading under this counts as stopped on the end point (in/s)
#else
constexpr double AUTON_TURN_PUSH_RATE_RAD_S = 1e9; // a tank drive turn's least voltage (AUTON_TURN_PUSH_MAX_RAD) stops while the robot turns toward the target faster than this (rad/s), off on the 24 in bot until its turns are tested, the 15 in bot's 0.5 stopped the push overriding the MPC's braking
constexpr double AUTON_TURN_UNWIND_RAD = 0.0; // a turn's done check and push aim this far past the target in the turning direction (rad), for the tires untwisting after the motors let go, 0 on the 24 in bot until its turns are tested
constexpr double AUTON_TURN_SHORT_TOLERANCE_RAD = 0.0175; // a turn stopped short of that aim point counts as there only within this (rad), the same as AUTON_TURN_TOLERANCE_RAD keeps the 24 in bot's check symmetric
constexpr double AUTON_TURN_OMEGA_MAX = 7.5; // fastest turn rate of the turn profile (rad/s)
constexpr double AUTON_TURN_ALPHA_MAX = 21.0; // turn accel and decel of the profile (rad/s^2), up from 14 for the 30 s auton, the last run's turns sat within 1 s of the 14 profile (24 in bot 2026-12-21)
constexpr double AUTON_TURN_FRICTION_V = 1.4; // friction voltage for turning in place (V), higher than MPC_MOTOR_FRICTION_V because all wheels scrub laterally
constexpr double AUTON_TURN_TOLERANCE_RAD = 0.0175; // heading within this of the target counts as there (rad, about 1.0 deg)
constexpr double AUTON_TURN_SETTLE_RAD_S = 0.2; // turn rate under this counts as stopped (rad/s)
constexpr double AUTON_TURN_TIMEOUT_S = 1.0; // a turn ends this long after its profile does even if it isn't there (s)
constexpr double AUTON_TURN_SETTLE_HANDOVER_S = 0.25; // a tank drive turn that isn't there this long after its profile ends hands over to the path settle (s)
constexpr double AUTON_TURN_PUSH_MAX_RAD = 0.5; // a tank drive turn gets at least PATH_SETTLE_MIN_MV per side while its heading error is under this (rad, about 29 deg)
constexpr double AUTON_TURN_COAST_LEAD_S = 0.065; // that least voltage stops once the turn rate reaches the target within this (s)
constexpr double PATH_SETTLE_TOLERANCE_RAD = 0.014; // a path ends once its measured heading is within this of the end heading (rad, about 0.8 deg), until then the MPC turns in place to it
constexpr double PATH_SETTLE_FLIP_TOLERANCE_RAD = 0.0175; // if the settle's turning direction flipped once a stop within this of the end heading also ends the path (rad, about 1.0 deg), the 15 in bot rocked 1-2.4 deg each way for 1.2 s at PATH_SETTLE_TOLERANCE_RAD (2026-12-15)
constexpr double PATH_SETTLE_STALL_IN = 1.5; // the settle also starts if the robot stopped within this of the path end (in), the 15 in bot sat 0.3 s at 1 in short with too little voltage to move (2026-12-14)
constexpr double PATH_SETTLE_STALL_S = 0.3; // the robot counts as stopped for PATH_SETTLE_STALL_IN once its distance to the end hasn't dropped for this long (s), wheel speed noise kept a 0.5 rad/s check from seeing a 1.7 s stall (2026-12-14)
constexpr double PATH_SETTLE_STALL_PROGRESS_IN = 0.25; // least drop in the distance to the end that counts as still moving (in), the path samples are 0.25 in apart
constexpr double PATH_SETTLE_RATE_RAD_S = 0.1; // a path ends only once its measured turn rate is under this (rad/s)
constexpr double PATH_SETTLE_MIN_MV = 1850.0; // least voltage each tank drive side gets in the turning direction when a settle starts or flips direction (mV), the 15 in bot stalled 9 deg off at 800 and 5-8 deg off at 1500, starts turning in place at 1860-1980 and turned at 3000 (2026-12-15)
constexpr double PATH_SETTLE_RAMP_MV_PER_S = 6000.0; // how fast the settle's least voltage grows while the heading isn't there (mV/s), from PATH_SETTLE_MIN_MV it reaches 3000 after about 0.19 s and 3350 after 0.25 s
constexpr double PATH_SETTLE_LEAD_S = 0.12; // the settle stops pushing once the turn rate reaches the end heading within this (s), at 0.1 it rocked 1.5 deg each way for 0.8 s (2026-12-14), with the friction model it coasts 0.6-1.1 deg from 20 deg/s and at 0.2 stopped 1 deg short and needed a second push (2026-12-15)
constexpr double PATH_SETTLE_LEAD_SLOW_S = 0.1; // the settle's turn lead when it turns slower than PATH_SETTLE_LEAD_SLOW_RAD_S (s), the 15 in bot coasted 0.4-1.0 deg from 10-17 deg/s and stopped 1 deg short at 0.2 (2026-12-14)
constexpr double PATH_SETTLE_PULSE_RAD = 0.052; // under this heading error the settle stops its push once the turn rate passes PATH_SETTLE_PULSE_RATE_RAD_S (rad, about 3 deg), the 15 in bot's least push reached 31-42 deg/s and coasted 1.7-2.6 deg past a 1.2 deg error 6 times in 1.1 s (2026-12-15)
constexpr double PATH_SETTLE_PULSE_RATE_RAD_S = 0.15; // turn rate toward the end heading that ends a push under PATH_SETTLE_PULSE_RAD (rad/s, about 9 deg/s)
constexpr double PATH_SETTLE_PULSE_S = 0.06; // longest push under PATH_SETTLE_PULSE_RAD (s), 3 steps, the 15 in bot only started turning at the third step and pushes cut by PATH_SETTLE_PULSE_RATE_RAD_S still coasted 2.3-3 deg (2026-12-15)
constexpr double PATH_SETTLE_PULSE_WAIT_S = 0.12; // least coast after a pulse before the next push (s), about the command delay so the pulse acts first
constexpr double PATH_SETTLE_LEAD_SLOW_RAD_S = 0.15; // turn rate under this uses PATH_SETTLE_LEAD_SLOW_S (rad/s, about 9 deg/s), at 0.35 the 15 in bot broke free at 2.2-2.4 V and coasted 1-2.4 deg past the end heading (2026-12-15)
constexpr double PATH_SETTLE_TIMEOUT_S = 0.6; // 1.2 before, the 24 in bot's scores ran out the full 1.2 s on the goal without fixing the heading (2026-12-23). a path ends this long after reaching its end even if the robot isn't on the end point and heading (s), long enough to drive the last inch, turn about 25 deg in place and settle under 1 deg
constexpr double PATH_SETTLE_ALONG_TOLERANCE_IN = 0.3; // the settle drives forward or back until the robot is within this of the end point along the end heading (in), the 15 in bot stopped 0.8-1.2 in short without it, rocked 0.6-0.9 in each way at 0.25 before the slide lead (2026-12-14) and stopped 0.1-0.4 in short at 0.5 (2026-12-15)
constexpr double PATH_SETTLE_ALONG_FORWARD_MV = 2600.0; // least voltage both tank drive sides get forward when the along push starts (mV), the 15 in bot breaks free at 2850-3200 forward (2026-12-14)
constexpr double PATH_SETTLE_ALONG_REVERSE_MV = 2000.0; // least voltage both tank drive sides get back when the along push starts (mV), the 15 in bot breaks free at 2250-2350 back (2026-12-14)
constexpr double PATH_SETTLE_ALONG_ROLL_IN_S = 4.0; // the settle starts once the robot closes on the end slower than this within PATH_SETTLE_STALL_IN, and a robot coasting in slower than this gets the least along push so it doesn't stop short (in/s), the 15 in bot slows about 70 in/s^2 at low voltage, responds about 50 ms late and stopped 1 in short 0.15-0.2 s before the stall rule fired (2026-12-14)
constexpr double PATH_SETTLE_ALONG_OVERSHOOT_IN = 0.75; // a robot stopped within this past the end point in the direction of the last along push counts as on it (in), the 15 in bot slid 0.53-0.8 in after a push (2026-12-14)
constexpr double PATH_SETTLE_ALONG_SLIDE_IN = 0.3; // the along push also stops this much early once the robot moves (in), the 15 in bot slid 0.43-0.6 in after a push stopped (2026-12-14)
constexpr double PATH_SETTLE_ALONG_STOPPED_IN_S = 1.0; // speed along the end heading under this counts as stopped on the end point (in/s)
#endif
constexpr double AUTON_TURN_LOOSE_TOLERANCE_RAD = 0.0524; // a step::loose() turn ends once its profile is over within this of the target, without the push or settle (rad, about 3 deg)
constexpr double AUTON_STRAIGHT_SPACING_IN = 0.25; // sample spacing of the path a straight builds (in)
constexpr int AUTON_TRACK_WIDTH_SETTLE_MS = 250; // step::measureTrackWidth() holds still this long before and after each turn (ms)

/* - - - - - - - - - - - - - - [AUTON ROUTINE] - - - - - - - - - - - - - - */
// heights and times autonRoutine() uses, PLACEHOLDERS until tuned on the bot
#if defined(ROBOT_15IN)
constexpr double AUTON_CASCADE_FLOOR_DEG = 0.0; // cascade height with the claw at the floor (motor deg)
constexpr double AUTON_CASCADE_LOWER_GOAL_DEG = 600.0; // cascade height to drop a cup on the goal at (-47, -24) (motor deg), PLACEHOLDER
constexpr double AUTON_CASCADE_UPPER_GOAL_DEG = 600.0; // cascade height to drop a cup on the goal at (-47, 24) (motor deg), PLACEHOLDER
constexpr double AUTON_CASCADE_STACK_DEG = 150.0; // extra cascade height for each cup already on a goal (motor deg), PLACEHOLDER
constexpr double AUTON_CASCADE_SET_DOWN_DEG = 60.0; // the cascade lowers this much onto the stack before the claw lets go (motor deg), PLACEHOLDER
constexpr double AUTON_RAISE_FROM_END_IN = 8.0; // the cascade starts raising this far from the end of a drive into a goal (in)
// claw height to cascade degrees, from the 15 in bot's cascade height test (5 runs, 2026-12-26): 0/250/500/750 deg put
// the claw at 4/9.4/17.1/24.05 in on average. the first 250 deg rises less (slack), so the line is fit to 250-750 deg,
// where every score sits, and is within 0.3 in there. below 250 deg it reads low: the claw is really at 4 in at 0 deg
constexpr double AUTON_CASCADE_FLOOR_HEIGHT_IN = 2.2; // where the 250-750 deg line crosses 0 deg (in), not the real floor height (4 in)
constexpr double AUTON_CASCADE_DEG_PER_IN = 34.1; // cascade motor deg per inch the claw rises over 250-750 deg (2026-12-26)
// claw heights to score on the goal at (-24, -47), by how many pins it already has (in): the 24 in bot's pins 1 and 2 on
// its goal at (-47, -24) (AUTON_NEAR_GOAL_IN) (2026-12-26)
constexpr double AUTON_GOAL_IN[] = {11.0, 15.5};
constexpr int AUTON_CLAW_CLOSE_MS = 100; // after an open the claw intakes this long to close before the next turn, then idles in (ms), the 24 in bot's
constexpr int AUTON_CLAW_OPEN_MS = 500; // at a score the claw spins out this long to open as the cascade starts down, then closes at once as it backs off (ms), long enough to clear the dropping pin (2026-12-26)
constexpr int AUTON_CLAW_GRAB_MS = 250; // the robot waits this long with the claw pulling in after reaching a pin (ms), the 24 in bot's
constexpr int AUTON_CLAW_RELEASE_MS = 400; // the robot waits this long at a goal while the cascade drops (ms), the 24 in bot's
constexpr int AUTON_TOGGLE_SPIN_MS = 800; // the toggle spins this long at the start (ms), PLACEHOLDER
constexpr double AUTON_START_FORWARD_IN = 0.0; // the robot starts this far ahead of path 0's first point along its heading (in)
#else
constexpr double AUTON_CASCADE_FLOOR_DEG = 0.0; // cascade height with the claw at the floor (motor deg), the auton-start zero with the slack wound in
constexpr double AUTON_CASCADE_FLOOR_HEIGHT_IN = 5.0; // claw height with the cascade at AUTON_CASCADE_FLOOR_DEG (in), the string taut (24 in bot 2026-12-22)
constexpr double AUTON_CASCADE_DEG_PER_IN = 32.9; // cascade motor deg per inch the claw rises with the string taut, 164.5/493.5/822.5 deg put it at 10/20/30 in (24 in bot 2026-12-22)
// claw heights to score on, by how many pins the goal already has (in), docs/AUTON_ROUTINE_TUNING.md (24 in bot 2026-12-21)
constexpr double AUTON_NEAR_GOAL_IN[] = {11.0, 15.5, 24.0}; // the goals by the matchloader at (-47, -24) and (-24, -47), the first (pin 1) 0.5 in down from 11.5 (2026-12-23)
constexpr double AUTON_FAR_GOAL_IN[] = {15.5, 20.0, 40.0}; // the goal at (-47, 24), the first (pin 3) 0.5 in up from 15.0, the second (pin 4) 3 in down from 23.0 (2026-12-23), the third (40) is a PLACEHOLDER guess
constexpr double AUTON_CENTRE_GOAL_IN = 24.0; // the centre goal at (0, 0) with no pins on it (in), back up from 19.0, it scored low there (2026-12-23)
constexpr double AUTON_RAISE_FROM_END_IN = 8.0; // the cascade starts raising this far from the end of a drive into a goal (in), the clearance check raised it no earlier
constexpr int AUTON_CLAW_CLOSE_MS = 100; // after an open the claw intakes this long to close before the next forward move, then idles in (ms) (2026-12-22)
constexpr int AUTON_CLAW_OPEN_MS = 500; // at the preload score the claw spins out this long to open as the cascade starts down (ms), spinning out opens it, PLACEHOLDER
constexpr int AUTON_CLAW_GRAB_MS = 250; // the robot waits this long with the claw pulling in after reaching a cup (ms), PLACEHOLDER, 400 before the 30 s auton
constexpr int AUTON_CLAW_RELEASE_MS = 400; // at a goal the cascade starts down to the floor and the robot waits this long before it pulls away, the cascade keeps lowering as it goes (ms), it pulled away a bit fast with none (24 in bot 2026-12-21), 800 before, halved for the 30 s auton (2026-12-23)
constexpr int AUTON_TOGGLE_SPIN_MS = 800; // the toggle spins this long at the start (ms), PLACEHOLDER
constexpr double AUTON_START_FORWARD_IN = 1.0; // the robot starts this far ahead of path 0's first point along its heading (in), 1 in off the wall: it backs onto it with the toggle spinning first (2026-12-26)
#endif
