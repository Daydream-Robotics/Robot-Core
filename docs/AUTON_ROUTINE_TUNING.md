# Auton routine tuning

Measured heights and timings for the match autons. The 24 in bot's routine is the `#else` block of
`jetson-nano/src/autonomous/routine.cpp`. The constants are in `shared/include/config/constants/autonConstants.hpp`.

## Cascade calibration (24 in bot, 2026-12-22)

The cascade runs in motor degrees (green cartridge encoder). Auton zeroes it where it reads when auton starts.

The cascade's spool string has slack at the bottom, a different amount each time. Before every auton, wind the
slack in on the brain so the cascade is all the way down with the string taut. Any slack left over is lost off the
first raise. A drop in auton goes back down to the zero, so it doesn't pay out new slack.

| | Value | Constant |
|---|---|---|
| Claw height with the cascade at 0 deg, string taut | 5 in | `AUTON_CASCADE_FLOOR_HEIGHT_IN` |
| Rise per motor degree | 164.5, 493.5 and 822.5 deg put the claw at 10, 20 and 30 in, so 32.9 deg per inch | `AUTON_CASCADE_DEG_PER_IN` |

`clawAt(inches)` in the routine turns a claw height into cascade degrees: `(inches - 5) * 32.9`.

This replaces the 2026-12-21 scale (claw at 7 in at 0 deg, 37.5 deg per inch). That one was measured from a zero
with slack in the string, so part of every raise went into winding the slack up.

The auton wind-in (`AUTON_CASCADE_WIND_MV`, 2000 mV) can do the wind-in itself at auton start, but it takes 0.3 to
1.8 s, so it's off (0).

The 15 in bot hasn't been measured. Its cascade and claw differ, so it needs its own two numbers before these
heights can be used on it.

## Goal heights

The claw height to score on, by how many pins are already on the goal.

| Goal | 1st pin | 2nd pin | 3rd pin | Constant |
|---|---|---|---|---|
| By the matchloader: (-47, -24) and (-24, -47) | 11.5 in (214 deg) | 15.5 in (345 deg) | 24 in (625 deg) | `AUTON_NEAR_GOAL_IN` |
| Far left: (-47, 24) | 15.5 in (345 deg) | 34 in (954 deg) | 40 in (1152 deg), placeholder | `AUTON_FAR_GOAL_IN` |
| Centre: (0, 0) | 24 in (625 deg) | | | `AUTON_CENTRE_GOAL_IN` |

Degrees are on the current scale: `(inches - 5) * 32.9` from the taut zero.

Every score uses the same wait at the goal (`AUTON_CLAW_RELEASE_MS`) while the cascade drops.

## Scoring sequence

Every pickup and score in the 24 in routine follows these rules:

1. Approach a cup or pin with the cascade all the way down and the claw intaking. A blocking cascade step before
   each pickup only waits if the cascade isn't down yet; it never lowers at the pin.
2. Moving away with it, the claw pulls in gently (`IdleIn`) and the cascade raises to the goal height, so it's up
   by the time the robot reaches the goal.
3. At the goal the claw stops and the cascade starts down to the floor (5 in), at the cartridge's top speed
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
