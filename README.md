# JokrOverride, Robot #2: 57249C JOKR robot code (VEX V5RC 2026-27 Override)

PROS 4.2.2 · LemLib 0.5.6 · liblvgl 9.2.0

Branch `robot2`: Robot #1's LemLib code, cut down and moved onto Robot #2's hardware. Robot #1's code
is still on `main` and in git history.

## Build and upload
1. Open this folder in VS Code with the PROS extension, or use the extension's CLI from a terminal.
2. `pros make`, then `pros upload` with the brain plugged in.
3. Ports are in `include/ports.hpp`. Every other robot number is in `include/config.hpp`, except the
   chassis PID and drive curves, which are in `src/robot.cpp`. `CHECK` = a placeholder to confirm on the
   robot. `TUNE` = carried over from Robot #1, not tuned on Robot #2 yet.

## Files
```
include/ports.hpp              every port
include/config.hpp             ratios, presets, timings and gains
include/robot.hpp, src/robot.cpp   LemLib chassis, sensors, side toggle motor, lift, claw
src/subsystems/lift.cpp        the lift controller: DRIVE -> BRAKE -> APPROACH -> HOLD -> PARK moves,
                               DESCEND -> FINAL -> SEAT trips to the bottom, stall/runaway guards,
                               manual power. The only code that writes the lift motors.
src/subsystems/claw.cpp        the claw's CLAMP and ROLLER motors: HOLD (shut + pull in), RELEASE (open, roller
                               off) and EXTAKE (open, roller out), with a heat guard on the long holds
include/scoring.hpp, src/scoring.cpp   L2's GRAB and SCORE (also used by the routes)
include/auton.hpp, src/auton.cpp   the calls routes use (lift, claw, score, drive, start correction, moveB)
src/autons.cpp                 the routes, and the one SELECTED line that picks which one runs
src/screen.cpp                 brain screen
src/main.cpp                   initialize / autonomous / opcontrol and the button map
```

## Ports
| Device | Port | |
|---|---|---|
| Left drive (11 W, blue) | -2, -1 | from the 11/5 code |
| Right drive (11 W, blue) | 11, 12 | from the 11/5 code |
| IMU | 5 | from the 11/5 code |
| Vertical tracking wheel | 16 | from the 11/5 code; check its direction |
| Horizontal tracking wheel | 4 | declared by the 11/5 code, not used |
| Lift (11 W, red) | -10, 19 | signs from the 11/5 code; flip if it runs backwards or the motors fight |
| Claw clamp (5.5 W, open/close) | -7 | reversed, confirmed on the robot |
| Claw roller (5.5 W, flex wheels) | -18 | reversed, confirmed on the robot |
| Side toggle motor | 8 | 5.5 W or 11 W still to confirm |
| Back distance | 9 | confirmed by the user; `auton::moveB()` |
| Front distance | 3 | confirmed by the user; `auton::moveF()`, brain readout |
| Left distance | 13 | confirmed by the user; start correction (`auton::startPose()`) |
| Right distance | -- | none on this robot |

The brain shows a `!!` line for any clamp, roller, toggle, distance, tracker or IMU port that has nothing on it
or the wrong kind of device. Its DIST line reads `DIST  F3 <mm>  L13 <mm>  B9 <mm> mm` (front, left, back,
labelled with their ports): `far` = nothing in range, `--` = no measurement, `NC` = no sensor on that port.

## Buttons
| Button | What it does |
|---|---|
| Left stick Y / right stick X | arcade drive |
| L1 (hold) | lift up at full power (`L1_UP_POWER_PCT`, 100% = 12 V straight to the motors), easing into the top (`lift_preset::MAX`) over the last `L1_TOP_EASE_DEG`. Let go and it holds there. Does not touch the claw |
| R1 | **Hold** = lift down at a steady `R1_DOWN_SPEED_PCT` (50%), easing in near the bottom and stopping `R1_BOTTOM_STOP_DEG` above 0 without pressing; let go and it holds there. **At the bottom (`GRAB_AT_BOTTOM_DEG`) with an empty claw, a press** = switch the claw mode, closed+spinning (**READY**) <-> **OPEN** (clamp kept driving open at `OPEN_MODE_CLAMP_PCT`, 100%, roller stopped; `OPEN(hot)` when the heat guard cuts it to 20%), with no lift move. Holding R1 down to the bottom never switches it; only a fresh press does. The mode is sticky (READY at power-on), and the CLAW line shows it as `[READY]` / `[OPEN]` |
| L2 | Decided by the clamp itself. **Clamp open** (OPEN mode, or a score's open wait): **GRAB** -- clamp shuts and roller pulls in, 100% for `GRAB_FULL_MS` then `GRAB_HOLD_PCT`; the lift does not move (drive into the pin). The lift bump (`GRAB_LIFT_DEG`) is auton-only, in `grabAndLift()`. **Clamp shut or shutting** (a pin held, or READY -- which autograbs whatever it drives into): **SCORE, two taps** (READY at the bottom with nothing in it: tap 1 shows `DOWN L2=open`, tap 2 opens). Tap 1: the arm heads to 0 with the pin still held; when the pin lands on the cup (`SCORE_CONTACT_*`, or the lift jams) the lift stops there, light on the stack, still holding (CLAW line `LANDED L2=open`); with no cup it comes down to the bottom still holding (`DOWN L2=open`). Tap 2 (any time, even before it lands): the claw opens, the roller stops (`REL L2`), the arm carries on to 0, then the claw goes back to the R1 mode. **READY**: once the arm has been back at the bottom (`GRAB_AT_BOTTOM_DEG`) for `READY_SETTLE_MS` (100 ms) **and** the claw has been open `READY_OPEN_MIN_MS` (0.75 s) since it let go, it shuts the clamp (100% for `GRAB_FULL_MS`, then `READY_CLAMP_HOLD_PCT`), and `READY_ROLLER_DELAY_MS` (200 ms) later spins the roller in at `READY_ROLLER_PCT`, until the next claw command. **OPEN**: the clamp keeps driving open (`OPEN_MODE_CLAMP_PCT`), roller stopped; the next L2 is a GRAB |
| D-pad DOWN (hold) | lift down at R1's steady `R1_DOWN_SPEED_PCT` (50%), easing in and stopping `R1_BOTTOM_STOP_DEG` above 0, in every state (never switches the claw mode). Let go and it holds there |
| R2 (hold) | side toggle motor at 100%; let go and it stops |
| X (hold) | lift up, raw power (99%) |
| Y (hold) | lift down, raw power (50%) |
| B | lift to the bottom |
| A | lift tuning log on/off (one long rumble = on, two short = off); see "Tuning the lift" |

L1, R1, D-pad down, X and Y always work: they take the lift from any grab or score, and a score that is
still holding keeps the pin (CLAW line: `SCORE kept`). Moving the arm with them before it is back at the
bottom (or before the clamp starts shutting) cancels READY and leaves the claw open. B waits while a grab
or score owns the lift; L2 waits only while one is running -- never for a score's second tap -- and an L2
press while READY is being set up grabs at once. Auton `score()` lets go by itself on the landing and never
goes to READY. D-pad up/left/right are free.

## Tuning the lift
A preset move runs full power, brakes on a curve, creeps the last few degrees, then HOLDs (and later
PARKs, a frozen hold voltage). The knobs, all in `config.hpp`:
* **Bounces / overshoots on the way to a height:** lower `LIFT_DECEL_DEG_PER_S2` (it brakes earlier).
* **Bounces or buzzes while holding a height:** raise `LIFT_HOLD_KD`; if it buzzes, lower `LIFT_HOLD_D_FILTER`.
* **Stops short (undershoots):** raise `LIFT_HOLD_KP`, then `LIFT_HOLD_KI`; lower `LIFT_TOLERANCE_DEG`.
  If the log shows `out_mv` stuck at +-`LIFT_HOLD_MAX_MV` while short, raise `LIFT_HOLD_MAX_MV`.
* **Sags after it parks:** lower `LIFT_REENGAGE_DEG`.

**Tuning log.** Press **A** in driver control (one long rumble = on), or set `LIFT_TUNING_LOG = true`
for it from power-on. Open the PROS **Brain Terminal** in VS Code (PROS sidebar > V5 Brain > Brain
Terminal) or run `pros terminal`, with a USB cable to the brain or the controller. While the lift moves
to or holds a height it prints, every `LIFT_LOG_EVERY_MS` (20 ms):
`LIFT,t_ms,target,pos,vel,out_mv,phase` -- a header line, then rows like `LIFT,240,83.0,79.4,35.2,4100,BRAKE`.
Copy one move's lines and send them over. Press A again to stop it.

## Autonomous
Pick the route on the `SELECTED` line in `src/autons.cpp`: `FOUR_PIN`, `SKILLS`, `LIFT_TEST` (lift only,
safe on a stand) or `ODOM_TEST` (24 in forward and back). `autonomous()` waits for the IMU, then runs it.

FOUR_PIN and SKILLS are the 11/5 routes with the same coordinates and time limits. `drive()` goes
straight along the last heading a route asked for, `turnTo()` turns, `swing()` holds one side,
`boomerang()` curves to a pose; `async = true` lets the lift move while the robot drives. To use the
start correction, set `FOUR_PIN_START_LEFT_MM` to what DIST L reads with the robot exactly on its spot.

`auton::moveF(mm, timeoutMs)` drives straight until the front sensor (DIST F3) reads `mm`;
`auton::moveB(mm, timeoutMs)` does the same on the back sensor (DIST B9), backing up. Raw sensor
millimetres, the number on the DIST line. They hold the heading, slow down near the target, back off if
already past it, stop within `DIST_MOVE_TOLERANCE_MM`, and stop rather than drive blind if the sensor
reads nothing. Optional third argument: a speed cap (default `DIST_MOVE_MAX_SPEED`). Tuning: `DIST_MOVE_*`.

## First things to check on the robot
1. Ports on the Devices screen, then fix `include/ports.hpp`.
2. Drive direction: push the left stick forward, both sides must go forward. Push the robot forward by
   hand: POSE Y must go up (flip the tracker port sign if not).
3. Lift: always power on with the arm resting at the bottom; that position becomes 0 (no homing). Then
   check the LIFT degrees at each height you want and fix `lift_preset` in `config.hpp`. This assumes
   the lift is still geared 48:12; if not, fix `LIFT_GEAR_RATIO`.
4. Claw: L2 with an empty claw must shut the clamp and pull a pin in; L2 again at the bottom must let go
   (flip a port sign if not).
   Check the 50% hold keeps the pin without the clamp motor getting hot (CLAW shows HOLD(hot) over
   `CLAW_TEMP_LIMIT_C`), and time a full open for `CLAMP_OPEN_MS`.
5. Drive PID in `src/robot.cpp`: Robot #1's numbers on a drive with less power. Run ODOM_TEST and retune.
