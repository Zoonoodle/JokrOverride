# JokrOverride — robot2 branch

VEX V5RC 2026-27 Override competition code for team 57249C ("JOKR"), Robot #2.
PROS 4.2.2 · LemLib 0.5.6 · liblvgl 9.2.0 · C++20. The physical robot is with the user
every session, so changes get built, uploaded and tested for real. Robot #1's code is on `main`.

## Code map

| File | Owns |
|---|---|
| `include/ports.hpp` | **Every** port. `CHECK` lines are placeholders. |
| `include/config.hpp` | Every ratio, preset, timing and gain, except the chassis PID and drive curves, which are literals in `src/robot.cpp` on purpose (the driver tunes them there). |
| `include/robot.hpp`, `src/robot.cpp` | The LemLib chassis, sensors, side toggle motor and the single lift and claw. |
| `src/subsystems/lift.cpp` | The lift controller. **Only** place that writes the lift motors. |
| `src/subsystems/claw.cpp` | The claw's CLAMP and ROLLER motors (HOLD / RELEASE / EXTAKE). **Only** place that writes them. |
| `src/scoring.cpp` | L2's GRAB and SCORE, on their own task; the routes use them too. |
| `src/auton.cpp` | The calls routes use. Don't put routes here. |
| `src/autons.cpp` | The routes and the `SELECTED` line. |
| `src/screen.cpp` | Brain screen. |
| `src/main.cpp` | initialize / autonomous / opcontrol and the button map. |

## Hardware (Robot #2)
- Drive: 4 x 11 W blue, 2.75 in wheels, 450 rpm, same geometry as Robot #1.
- Odometry: one vertical tracking wheel (16) and the IMU (5).
- Lift: same mechanism as Robot #1, 2 x 11 W red motors (-10, 19), no rotation sensor: the lift reads
  its motor encoders through `LIFT_GEAR_RATIO`. No homing: `initialize()` zeroes the encoders once, with
  the arm resting at the bottom.
- Claw: two 5.5 W motors, a CLAMP that opens/closes and a ROLLER that spins the flex wheels in/out.
  Side toggle flippers: 1 motor. No intake. No pneumatics.
- Distance sensors: back 9 (`auton::moveB`), front 3 (screen and `auton::frontDistanceMm()`), left 13
  (start correction). No right sensor.

## Workflow — every change

1. **Build**: `"/Users/brennenprice/Library/Application Support/Code/User/globalStorage/sigbots.pros/install/pros-cli-macos/pros" make`
   (`pros` is not on PATH — it is the VS Code extension's copy, v3.5.6. Quote the path, it has spaces.)
2. **Fix every error and warning** before going further. A clean ARM build + link is the bar.
3. **Upload**: `"/Users/brennenprice/Library/Application Support/Code/User/globalStorage/sigbots.pros/install/pros-cli-macos/pros" upload --slot 1 --after none`
   If no brain is connected, say so once and stop — **do not retry in a loop**.
4. **Commit** only the files you touched, staged by explicit path. Never `git add -A` or `git add .`.
5. **Tell the user what to test**: the exact buttons to press, what should move, and which brain screen
   line to watch (`POSE`, `LIFT`, `CLAW`, `DIST`, `START`/`AUTON`, and `!!` warnings).

Standing permission: build, upload and commit every time without asking. Do not push.

## Robot safety rules

1. **Nothing moves at startup.** `initialize()` commands no mechanism; it only zeroes the lift encoders
   where the arm rests (the bottom). There is no homing routine.
2. **Exactly one code path owns the lift motors**: `Lift::update()`, called only by its 10 ms task.
   Never create a second `MotorGroup` or `Motor` on the lift ports. The same goes for the claw.
3. **Manual lift always wins.** X/Y feed voltage into that same loop and cancel any target or score.
   Letting go brakes and holds; it never snaps back to an old preset.
4. **Nothing blocks driver control from starting.** IMU calibration runs in a background task;
   `autonomous()` waits for it only up to `AUTON_CALIBRATE_TIMEOUT_MS`.
5. **Routes go in `src/autons.cpp`.** `autonomous()` waits for the IMU and calls `autons::run()`.
