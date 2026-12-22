# Auton routine tuning

Measured heights and timings for the match autons. The 24 in bot's routine is the `#else` block of
`jetson-nano/src/autonomous/routine.cpp`. The constants are in `shared/include/config/constants/autonConstants.hpp`.

## Cascade calibration (24 in bot, 2026-12-21)

The cascade runs in motor degrees (green cartridge encoder), zeroed where it sits when the program starts. Start
every run with the cascade all the way down.

| | Value | Constant |
|---|---|---|
| Claw height with the cascade at 0 deg | 7 in | `AUTON_CASCADE_FLOOR_HEIGHT_IN` |
| Rise per motor degree | 600 deg raised the claw from 7 to 23 in, so 37.5 deg per inch | `AUTON_CASCADE_DEG_PER_IN` |

`clawAt(inches)` in the routine turns a claw height into cascade degrees: `(inches - 7) * 37.5`.

The 15 in bot hasn't been measured. Its cascade and claw differ, so it needs its own two numbers before these
heights can be used on it.

## Goal heights

The claw height to score on, by how many pins are already on the goal.

| Goal | 1st pin | 2nd pin | 3rd pin | Constant |
|---|---|---|---|---|
| By the matchloader: (-47, -24) and (-24, -47) | 12 in (188 deg) | 15.5 in (319 deg) | 24 in (638 deg) | `AUTON_NEAR_GOAL_IN` |
| Far left: (-47, 24) | 19 in (450 deg) | 34.5 in (1031 deg) | 40 in (1238 deg), placeholder | `AUTON_FAR_GOAL_IN` |

Run 220235 corrections: the 1st and 2nd matchloader scores were raised 2 in and 1 in, and the far left 2nd score 9 in.
The 3rd matchloader score (24 in) hasn't been checked yet: that pin was missed at pickup.

Every score uses the same wait at the goal (`AUTON_CLAW_RELEASE_MS`) while the cascade drops.

## Scoring sequence

Every pickup and score in the 24 in routine follows these rules:

1. Approach a cup or pin with the cascade all the way down and the claw intaking. A blocking cascade step before
   each pickup only waits if the cascade isn't down yet; it never lowers at the pin.
2. Moving away with it, the claw pulls in gently (`IdleIn`) and the cascade raises to the goal height, so it's up
   by the time the robot reaches the goal.
3. At the goal the claw stops and the cascade starts down to the floor (7 in), at the cartridge's top speed
   (`AUTON_CASCADE_DOWN_RPM`, 200 rpm).
4. The robot waits `AUTON_CLAW_RELEASE_MS` (800 ms) while the cascade drops, then pulls away with it still lowering.
5. Pulling away, the claw closes: it intakes for `AUTON_CLAW_CLOSE_MS` (300 ms). It stays stuck open without it.

The preload score is the exception. As the cascade starts down the claw spins out for `AUTON_CLAW_OPEN_MS`
(500 ms, placeholder), which opens it, and the robot pulls away after 0.1 s with no close. The claw intakes
on the way into the next pickup anyway.

## Timings

| | Value | Constant |
|---|---|---|
| Wait at a goal while the cascade drops | 800 ms | `AUTON_CLAW_RELEASE_MS` |
| Claw close as the robot pulls away | 300 ms | `AUTON_CLAW_CLOSE_MS` |
| Wait at a pickup with the claw intaking | 250 ms, placeholder | `AUTON_CLAW_GRAB_MS` |
