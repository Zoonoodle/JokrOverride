#pragma once
// Every ratio, preset, timing and gain for Robot #2. Ports are in ports.hpp.
// The chassis PID and drive curves are literals in src/robot.cpp on purpose; leave them there.
// "TUNE" = a starting value carried over from Robot #1, not tuned on Robot #2 yet.

#include <cstdint>

namespace config {

// ---- Drive (same wheels and gearing as Robot #1, now 4 x 11 W motors instead of 4 x 11 W + 2 x 5.5 W)
inline constexpr float DRIVE_WHEEL_DIAMETER_IN = 2.75f;
inline constexpr float DRIVE_RPM = 450.0f;                   // 600 rpm blue through 36:48
inline constexpr float TRACK_WIDTH_IN = 11.5f;               // Robot #1's value; the 11/5 code says 10.5. MEASURE
inline constexpr float HORIZONTAL_DRIFT = 2.0f;

inline constexpr float ODOM_WHEEL_DIAMETER_IN = 2.0f;        // Robot #1's value; the 11/5 code says 1.975. MEASURE
inline constexpr float ODOM_VERTICAL_OFFSET_IN = 0.0f;       // the 11/5 code says 0.03 in right of centre

// ---- Lift (mechanically the same as Robot #1)
// Both lift motors are on the 12T axle, geared 48:12 to the arm. CHECK this is still true.
inline constexpr double LIFT_GEAR_RATIO = 48.0 / 12.0;
// Only used if ports::LIFT_ROTATION is not 0.
inline constexpr bool LIFT_ROTATION_REVERSED = false;
inline constexpr double LIFT_ROTATION_RATIO = 4.0;           // sensor degrees per arm degree
inline constexpr int LIFT_SENSOR_START_RETRY_MS = 250;

// Heights in LIFT-ARM degrees (the number on the brain screen's LIFT line), positive up, 0 where the arm
// rests at power-on. Measured on Robot #2, 11/19.
namespace lift_preset {
inline constexpr double DOWN = 0.0;
inline constexpr double PIN = 35.0;    // pin score (liftTo(1))
inline constexpr double CUP1 = 53.5;   // first pin/cup score
inline constexpr double CUP2 = 70.2;
inline constexpr double CUP3 = 83.0;
inline constexpr double CUP4 = 98.5;
inline constexpr double CUP5 = 124.0;
// The highest the arm may go: every target is clamped to it and L1 stops there. Not a scoring height.
inline constexpr double MAX = 179.5;
// The numbered presets for auton::liftTo(n) (or liftTo(auton::PIN), liftTo(auton::CUP3), ...):
// 0 = bottom, 1 = pin, 2-6 = cups 1-5.
inline constexpr int PRESET_COUNT = 7;
inline constexpr double PRESETS[PRESET_COUNT] = {DOWN, PIN, CUP1, CUP2, CUP3, CUP4, CUP5};
}  // namespace lift_preset

// A speed _PCT is % of this free speed unless the line says otherwise.
inline constexpr double LIFT_FREE_SPEED_DEG_PER_S = 150.0;
inline constexpr float LIFT_MAX_MV = 12000.0f;
inline constexpr double LIFT_UP_SPEED_PCT = 100.0;
inline constexpr double LIFT_DOWN_SPEED_PCT = 85.0;
// How hard a preset move expects to be able to brake. A move runs full power until this braking curve
// says to slow, so too high = it brakes too late and overshoots. Lower it if it overshoots on the way
// to a height; raise it if moves crawl the last few degrees. (11/20: tried 1000, reverted -- see below.)
inline constexpr double LIFT_DECEL_DEG_PER_S2 = 1800.0;

inline constexpr double LIFT_APPROACH_ZONE_DEG = 4.0;
inline constexpr double LIFT_APPROACH_DEG_PER_S = 50.0;
inline constexpr double LIFT_APPROACH_MIN_DEG_PER_S = 8.0;
inline constexpr double LIFT_APPROACH_KP_PER_S = 10.0;

inline constexpr float LIFT_VEL_KP = 18.0f;                  // TUNE
inline constexpr float LIFT_VEL_KI = 240.0f;                 // TUNE
inline constexpr float LIFT_VEL_MAX_MV = 12000.0f;
inline constexpr double LIFT_DRIVE_RESUME_DEG_PER_S = 20.0;

// HOLD: mV = KP x (error beyond the deadband) - KD x speed + the learned gravity voltage (which KI
// learns from the error). The gravity voltage is this lift's feedforward: learned per move, not guessed.
inline constexpr float LIFT_HOLD_KP = 100.0f;    // mV per deg. Raise if it SETTLES SHORT; lower if it buzzes
inline constexpr float LIFT_HOLD_KI = 200.0f;    // learns gravity. Raise if it creeps to the target too slowly
inline constexpr float LIFT_HOLD_KD = 140.0f;    // mV per deg/s. Raise if it BOUNCES at a height; lower if it buzzes
// Smoothing on the speed KD uses (0..1; 1 = none, the raw speed). Lower it if the arm buzzes while
// holding. 1.0 = exactly the old behaviour.
inline constexpr double LIFT_HOLD_D_FILTER = 1.0;
// Most the hold may push. This also caps the gravity voltage a move hands to the hold. Raise it only if
// the tuning log shows out_mv stuck at +this while the arm sits short.
inline constexpr float LIFT_HOLD_MAX_MV = 5000.0f;
// No P inside this band. Smaller = holds closer to the target, but can chase.
inline constexpr double LIFT_HOLD_DEADBAND_DEG = 2.5;
inline constexpr double LIFT_HOLD_PRECISE_DEADBAND_DEG = 0.5;

inline constexpr int LIFT_PARK_CONFIRM_MS = 100;
// A hold that never settles inside the deadband is frozen (PARK) after this anyway.
inline constexpr int LIFT_SETTLE_TIMEOUT_MS = 350;
// A parked arm that drifts this far goes back to the active hold.
inline constexpr double LIFT_REENGAGE_DEG = 8.0;
// 11/20: a tighter set (DECEL 1000, TOLERANCE 2, DEADBAND 1, HOLD_MAX 7000, SETTLE 1000, REENGAGE 3) made
// liftTo(1) fly far past 35 deg. Most likely: with the 2 deg band, an arm that stalls a few degrees short
// stays in APPROACH, whose velocity loop winds its integral up for up to LIFT_APPROACH_TIMEOUT_MS; the
// 7000 mV cap then handed that to the hold as "gravity" and it climbed. All reverted. Tune one knob at a
// time from the tuning log, not a set at once.
inline constexpr int LIFT_PARK_COOLDOWN_MS = 300;
inline constexpr int LIFT_MOVE_TIMEOUT_MS = 3000;

// Trips to the bottom: banded descent, then FINAL presses the last degrees, then SEAT holds it down.
inline constexpr double LIFT_DESCENT_TOP_PCT = 95.0;
inline constexpr double LIFT_DESCENT_MID_PCT = 95.0;
inline constexpr double LIFT_DESCENT_SLOW_PCT = 30.0;
inline constexpr double LIFT_DESCENT_SLOW_ZONE_DEG = lift_preset::DOWN + 14.0;
inline constexpr double LIFT_DESCENT_MID_FRACTION = 0.5;
inline constexpr double LIFT_DESCENT_RAMP_DEG_PER_S2 = 1200.0;
inline constexpr double LIFT_FAST_DESCENT_TOP_PCT = 95.0;
inline constexpr double LIFT_FAST_DESCENT_MID_PCT = 100.0;
inline constexpr double LIFT_FAST_DESCENT_RAMP_DEG_PER_S2 = 2000.0;

inline constexpr float LIFT_DOWN_PUSH_MV = -2400.0f;         // SEAT's hold-down push. TUNE
inline constexpr double LIFT_FINAL_START_DEG = lift_preset::DOWN + 3.0;
inline constexpr double LIFT_FINAL_DEG_PER_S = 20.0;
inline constexpr float LIFT_FINAL_MAX_MV = 3500.0f;          // magnitude, downward
inline constexpr int LIFT_FINAL_FORCE_MS = 1500;
inline constexpr double LIFT_FINAL_STEADY_DEG_PER_S = 3.0;
inline constexpr int LIFT_FINAL_STEADY_MS = 100;
inline constexpr int LIFT_FINAL_MAX_MS = 3000;
inline constexpr double LIFT_SEAT_ZERO_DEG = 1.0;
inline constexpr double LIFT_SEAT_UNSEAT_DEG = 4.0;
inline constexpr double LIFT_SEAT_TEMP_LIMIT_C = 50.0;

// A move counts as arrived (and hands over to HOLD) inside this, once slower than LIFT_STOPPED_DEG_PER_S.
// Lower = more exact, BUT an arm that stalls short then stays in APPROACH and winds up (see above).
inline constexpr double LIFT_TOLERANCE_DEG = 5.0;
inline constexpr double LIFT_PRECISE_TOLERANCE_DEG = 1.0;
inline constexpr double LIFT_BOTTOM_GOAL_DEG = lift_preset::DOWN + 5.0;
// Must stay above LIFT_APPROACH_MIN_DEG_PER_S, or arrival never latches.
inline constexpr double LIFT_STOPPED_DEG_PER_S = 15.0;
inline constexpr int LIFT_APPROACH_TIMEOUT_MS = 700;
inline constexpr double LIFT_VEL_FILTER = 0.8;

// Tuning log: true prints "LIFT,t,target,pos,vel,out,phase" every LIFT_LOG_EVERY_MS to the PROS terminal
// while the lift is moving to a target or holding one. Also toggled live with A in driver control.
// It prints from its own low-priority task, so a slow terminal can never hold up the lift's control loop.
inline constexpr bool LIFT_TUNING_LOG = false;
inline constexpr int LIFT_LOG_EVERY_MS = 20;

inline constexpr double LIFT_STALL_DEG = 0.5;
inline constexpr int LIFT_STALL_MS = 500;
inline constexpr double LIFT_FAULT_DEG = 8.0;

inline constexpr int LIFT_DEFAULT_TIMEOUT_MS = 4000;

// X / Y (hold): raw lift power (the 11/5 code: up 11880 mV, down 6000 mV).
inline constexpr double LIFT_MANUAL_UP_PCT = 99.0;           // % of LIFT_MAX_MV
inline constexpr double LIFT_MANUAL_DOWN_PCT = 50.0;

// ---- L1 / R1 (hold): the lift moves while held and holds where it is let go.
// L1: straight voltage, L1_UP_POWER_PCT of LIFT_MAX_MV (100% = 12000 mV), until L1_TOP_EASE_DEG below
// lift_preset::MAX; from there it eases into MAX on a preset move's braking curve instead of hitting it.
inline constexpr double L1_UP_POWER_PCT = 100.0;
inline constexpr double L1_TOP_EASE_DEG = 15.0;              // raise if it still hits the top hard
// R1: a steady speed, % of LIFT_FREE_SPEED_DEG_PER_S (150 deg/s); eases in and stops R1_BOTTOM_STOP_DEG
// above 0.
inline constexpr double R1_DOWN_SPEED_PCT = 50.0;            // 75 deg/s
inline constexpr double R1_BOTTOM_STOP_DEG = 1.0;

// ---- L2: an empty claw = GRAB; a holding claw = SCORE.
inline constexpr double GRAB_AT_BOTTOM_DEG = 3.0;            // "at the bottom" = at or below this
// Grab: clamp closes and the roller pulls in together, full power for GRAB_FULL_MS, then GRAB_HOLD_PCT
// for as long as the pin is held. The driver's grab never moves the lift.
inline constexpr int GRAB_FULL_MS = 400;
inline constexpr double GRAB_HOLD_PCT = 50.0;
// AUTON ONLY (auton::grabAndLift()): GRAB_LIFT_DELAY_MS after a grab at the bottom, the lift goes up to
// GRAB_LIFT_DEG.
inline constexpr int GRAB_LIFT_DELAY_MS = 500;
inline constexpr double GRAB_LIFT_DEG = 20.0;
// Score: the lift goes all the way to 0. A claw that is holding a pin KEEPS holding (clamp + roller at
// GRAB_HOLD_PCT) on the way down and lets go when the pin lands -- the lift stalls on the cup -- like
// Robot #1's pneumatic claw did. An empty claw just opens at once. L1, L2, R1 and B are ignored until the
// lift is down, or SEQUENCE_MAX_MS at most.
inline constexpr int SEQUENCE_MAX_MS = 3000;
// "Has the pin landed?" Robot #1's L2 ContactDetector and its tuned values (its L2_CONTACT_*). Every
// signal is against a baseline learned from this descent, so it works at any descent speed.
inline constexpr double SCORE_CONTACT_STALL_DEG_PER_S = 6.0;    // near-stop: fires on its own
inline constexpr double SCORE_CONTACT_LAG_DEG = 3.3;            // arm deg behind the baseline speed
inline constexpr double SCORE_CONTACT_LAG_LEAK_MS = 200.0;
inline constexpr double SCORE_CONTACT_EFFORT_MV = 2700.0;       // extra downward push over the baseline
inline constexpr double SCORE_CONTACT_SPEED_FRAC = 0.55;        // speed under this fraction of the baseline
inline constexpr double SCORE_CONTACT_FREEZE_FRAC = 0.82;       // stops the baseline learning; never fires
inline constexpr int SCORE_CONTACT_MS = 30;                     // a trigger must hold this long
inline constexpr int SCORE_CONTACT_IGNORE_MS = 80;              // nothing fires before this
// Grace for the start of the descent: no baseline until SETTLE_MS have passed AND the arm has moved
// ARM_TRAVEL_DEG. Before that, only a near-stop lasting NOSTART_MS counts (a pin already on the cup).
inline constexpr int SCORE_CONTACT_SETTLE_MS = 200;
inline constexpr double SCORE_CONTACT_ARM_TRAVEL_DEG = 5.25;
inline constexpr int SCORE_CONTACT_NOSTART_MS = 350;
inline constexpr double SCORE_CONTACT_BASELINE_TAU_MS = 200.0;
inline constexpr double SCORE_CONTACT_OUTPUT_TAU_MS = 50.0;
// Fallbacks. Watching stops above the descent's slow zone (LIFT_DESCENT_SLOW_ZONE_DEG, 14 deg), whose
// planned slowdown would look like a landing: reaching SCORE_RELEASE_FLOOR_DEG without a landing (no cup
// under it) releases there. SCORE_RELEASE_MAX_MS after the score starts it releases whatever happened.
inline constexpr double SCORE_RELEASE_FLOOR_DEG = LIFT_DESCENT_SLOW_ZONE_DEG + 2.0;  // 16 deg
inline constexpr int SCORE_RELEASE_MAX_MS = 2500;
// After a landing the lift stops pushing while the clamp opens (it runs CLAMP_OPEN_MS), then carries on
// to 0. Robot #1 waited 200 ms for its pneumatic jaws; the motor clamp is slower.
inline constexpr int SCORE_RELEASE_SETTLE_MS = 300;
// Driver L2 score only: READY. The clamp shuts once BOTH the arm has been back at the bottom
// (GRAB_AT_BOTTOM_DEG) for READY_SETTLE_MS AND the claw has been open READY_OPEN_MIN_MS since the score
// let go (full power for GRAB_FULL_MS, then READY_CLAMP_HOLD_PCT); READY_ROLLER_DELAY_MS after that the
// roller spins in at READY_ROLLER_PCT, until the next claw command. READY counts as an empty claw: the next
// L2 is a GRAB. The heat guard applies.
inline constexpr int READY_SETTLE_MS = 100;
inline constexpr int READY_OPEN_MIN_MS = 750;   // the claw stays open at least this long after a score
inline constexpr int READY_ROLLER_DELAY_MS = 200;
inline constexpr double READY_CLAMP_HOLD_PCT = 25.0;  // shut on nothing: less than a pin's GRAB_HOLD_PCT
inline constexpr double READY_ROLLER_PCT = 100.0;
inline constexpr int READY_BOTTOM_MAX_MS = 3000;      // no READY if the arm is not at the bottom by then
// Driver OPEN mode (R1 at the bottom, and after a score's second L2 in OPEN mode): the clamp keeps driving
// open at this for as long as the mode lasts, roller stopped. The heat guard drops it to CLAW_HOT_HOLD_PCT
// (CLAW line OPEN(hot)). Stalled against the open stop, so lower it if OPEN(hot) shows up in matches.
inline constexpr double OPEN_MODE_CLAMP_PCT = 100.0;
// Auton score only: the lift comes down at this fraction of the driver's score speed (0.75 = 25% slower).
// It scales the two fast descent bands; the last 14 deg, the FINAL press and SEAT are unchanged.
inline constexpr double AUTON_SCORE_LIFT_SPEED = 0.75;
// The slower descent from the top preset takes about 3.3 s to seat, so a route's score stays BUSY up to this.
inline constexpr int AUTON_SCORE_SEQUENCE_MAX_MS = 4000;

// ---- Claw: two 5.5 W motors, a CLAMP (opens/closes) and a ROLLER (flex wheels in/out)
inline constexpr int CLAW_MV = 12000;                        // "100%"
// Opening: the clamp runs open at full power for CLAMP_OPEN_MS, then stops (brake).
inline constexpr int CLAMP_OPEN_MS = 400;
// R1's extake: the roller spins out at this % until the next claw command.
inline constexpr double ROLLER_EXTAKE_PCT = 100.0;
// Heat guard for the long 50% holds: over CLAW_TEMP_LIMIT_C a motor drops to CLAW_HOT_HOLD_PCT.
inline constexpr double CLAW_TEMP_LIMIT_C = 50.0;
inline constexpr double CLAW_HOT_HOLD_PCT = 20.0;

// ---- Side toggle flippers: R2 held = this voltage, let go = off. Flip the sign if it spins the wrong way.
inline constexpr int SIDE_TOGGLE_MV = 12000;

// ---- Autonomous
inline constexpr int AUTON_LIFT_TIMEOUT_MS = 4000;
inline constexpr int AUTON_CALIBRATE_TIMEOUT_MS = 3000;

// Start correction: the LEFT distance sensor fixes placement error along the robot's right axis.
inline constexpr int START_ALIGN_MAX_MM = 2000;
inline constexpr int START_ALIGN_MIN_CONFIDENCE = 38;
inline constexpr double START_ALIGN_MAX_IN = 4.0;
inline constexpr int START_ALIGN_SAMPLE_MS = 300;
inline constexpr int START_ALIGN_HISTORY_MS = 500;
inline constexpr int START_ALIGN_HISTORY_SPREAD_MM = 40;
inline constexpr int START_ALIGN_HISTORY_STALE_MS = 2000;
inline constexpr int START_ALIGN_CONFIRM_MS = 80;
inline constexpr int START_ALIGN_CONFIRM_TOL_MM = 150;
inline constexpr int START_ALIGN_CALIBRATE_WAIT_MS = 2500;
inline constexpr int START_ALIGN_REAPPLY_WINDOW_MS = 4000;

// auton::moveF(mm, ms) / moveB(mm, ms): drive straight until the FRONT / BACK sensor reads mm (raw
// sensor millimetres). Speeds are drive units, -127..127. TUNE all of these on the robot.
inline constexpr double DIST_MOVE_KP = 0.5;              // units per mm of error (200 mm off = 100)
// KD/KP is a look-ahead time: seconds of "distance at the current closing speed" the D term cancels out
// of the P term. 0.15 s is the starting guess (KD = KP * 0.15). Sanity check at the default cap (80):
// top wheel speed ~= (80/127) * (DRIVE_RPM / 60) * (pi * DRIVE_WHEEL_DIAMETER_IN * 25.4) ~= 1035 mm/s, so
// at full speed the D term alone is worth KD * 1035 ~= 78 units -- almost the whole cap -- which starts
// cancelling the P push once KP * error drops to ~78, i.e. error ~= 155 mm. That is well before the 10 mm
// tolerance band, which is the point: brake on the way in, not right at the band's edge.
inline constexpr double DIST_MOVE_KD = 0.075;            // KP * 0.15 s look-ahead; units per mm/s of closing speed
inline constexpr int DIST_MOVE_MAX_SPEED = 80;           // the default cap; each call can pass its own
inline constexpr int DIST_MOVE_MIN_SPEED = 15;           // never slower than this outside the tolerance,
                                                          // and only while the PD output still pushes toward
                                                          // the target -- it never overrides the D brake
inline constexpr double DIST_MOVE_TOLERANCE_MM = 10.0;   // close enough: stop
inline constexpr int DIST_MOVE_SETTLE_MS = 40;           // ...and stay close, and slow, this long
inline constexpr double DIST_MOVE_SETTLE_VEL_MMPS = 30.0; // "slow": closing speed under this counts as stopped
inline constexpr double DIST_MOVE_HEADING_KP = 2.0;      // units per degree off the start heading
inline constexpr int DIST_MOVE_NO_READING_MS = 100;      // no usable reading this long: stop, give up

// Robot #1's 6-argument moveB(): a PD loop on the BACK distance sensor. Robot #1's gains. TUNE.
inline constexpr double MOVEB_KP = 0.28;
inline constexpr double MOVEB_KD = 0.68;
inline constexpr double MOVEB_TOLERANCE_MM = 5.0;
inline constexpr int MOVEB_SETTLE_MS = 55;
inline constexpr int MOVEB_DEFAULT_MIN_SPEED = 15;
inline constexpr int MOVEB_OUT_OF_RANGE_MM = 9910;
inline constexpr int MOVEB_LOOP_MS = 20;

}  // namespace config
