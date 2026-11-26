#pragma once
// auton -- the calls routes are written with. Lift, claw and score calls go through the same code the
// driver's buttons use. Drive calls are the 11/5 routes' moves, done with LemLib:
//   drive(in)            straight along the heading the route last asked for (driveProfiled / driveTo)
//   turnTo(deg)          turn to a heading (turnProfiled / turnToAngle)
//   swing(deg, dir)      one side holds, the other drives forward (dir 1) or back (dir -1) (swing)
//   boomerang(x, y, ...) curve to a point and heading (boomerang)
// Every drive call waits for the move unless async is true; an async move runs while the route goes on
// (to move the lift), and the next drive call or waitDrive() waits for it.
// Headings: 0 faces +y and clockwise is positive, the same in LemLib and the 11/5 code.

#include "config.hpp"

namespace auton {

void wait(int ms);

// ---- Lift
/** Names for liftTo()'s preset numbers: liftTo(auton::CUP3) is liftTo(4). Heights in config::lift_preset. */
enum Preset : int { BOTTOM = 0, PIN = 1, CUP1 = 2, CUP2 = 3, CUP3 = 4, CUP4 = 5, CUP5 = 6 };
static_assert(CUP5 == config::lift_preset::PRESET_COUNT - 1, "Preset names must match lift_preset::PRESETS");
/** One of the 7 numbered presets, 0 = bottom (config::lift_preset::PRESETS). Never blocks. */
void liftTo(int preset);
/** A height in arm degrees. Never blocks. */
void liftToDeg(double degrees, bool precise = false);
/** To the bottom on the fast descent. Never blocks. */
void liftDown();
/** Waits until the lift is settled, blocked or faulted; false on timeout or trouble. */
bool waitLift(int timeoutMs = config::AUTON_LIFT_TIMEOUT_MS);

// ---- Claw, side toggle, grab and score. None of these block; only score() and grabAndLift() move the lift.
// Clamp = port 7 (opens/closes), roller = port 18 (flex wheels in/out).
/** Clamp opens (full power for config::CLAMP_OPEN_MS, then off). The roller keeps doing what it was. */
void clawOpen();
/** Clamp closes (100% for config::GRAB_FULL_MS, then config::GRAB_HOLD_PCT; HOLDING). Roller not touched. */
void clawClose();
/** Roller spins out at config::ROLLER_EXTAKE_PCT (100%) until the next roller command. Clamp not touched. */
void clawExtake();
/** Roller pulls in at 100% until the next roller command. Clamp not touched. */
void clawIntake();
/** Clamp closes and roller pulls in, both 100%, until the next claw command. The claw is HOLDING. */
void grab();
/** Clamp closes and roller pulls in, both at config::GRAB_HOLD_PCT (50%). The claw is HOLDING. */
void clawHold();
/** L2's SCORE: the lift goes all the way to 0 (at config::AUTON_SCORE_LIFT_SPEED). A held pin stays held
 *  until it lands on the cup, then the claw opens and the roller stops (see scoring.hpp). Returns at
 *  once: the claw may still be holding -- waitScoreRelease() waits for it to let go, waitLift() for the
 *  lift to get down. Moving the lift yourself before it lets go makes it let go at once. */
void score();
/** Waits until the last score's claw has let go (or timeoutMs, 0 = no limit). False on timeout. */
bool waitScoreRelease(int timeoutMs = config::SCORE_RELEASE_MAX_MS + 500);
/** L2's GRAB: clamp + roller 100% for config::GRAB_FULL_MS, then config::GRAB_HOLD_PCT; the lift goes up
 *  to config::GRAB_LIFT_DEG after config::GRAB_LIFT_DELAY_MS unless the route moves the lift first. */
void grabAndLift();
void sideToggle(int mv);

// ---- Drive
void drive(double inches, int timeoutMs, bool async = false);
void turnTo(double headingDeg, int timeoutMs, bool async = false);
void swing(double headingDeg, int direction, int timeoutMs, bool async = false);
void boomerang(double x, double y, int direction, double headingDeg, double lead, int timeoutMs, bool async = false);
void waitDrive();

// ---- Start correction (left distance sensor). Sensors: left 13, front 3, back 9; no right sensor.
/** Left / front sensor readings, mm; negative = nothing usable (no object within 2 m, low confidence,
 *  or no sensor on the port). */
double leftDistanceMm();
double frontDistanceMm();
/** Average the LEFT sensor for ms; negative if nothing valid came back. BLOCKS for ms. */
double readLeftAveraged(int ms);
/** Call while disabled, so startPose() has a settled reading for free. */
void startAlignSample();
/** The settled pre-match average, mm, or negative. */
double startAlignPreview();

/** Sets the route's start pose. expectedLeftMm > 0 also fixes placement error along the robot's right
 *  axis: dx_in = (measured left mm - expectedLeftMm) / 25.4, further than expected = +x (robot's
 *  right). A correction over config::START_ALIGN_MAX_IN is ignored. Waits for IMU calibration first
 *  (it resets the pose) and re-applies once if calibration lands late. True if it corrected. */
bool startPose(double x, double y, double thetaDeg, double expectedLeftMm);
double startShiftIn();
double startLeftMm();
bool startAligned();
bool startPoseRan();

// ---- Drive by distance sensor: raw sensor millimetres, no offsets. BLOCK until done.
/**
 * Drives straight, holding the heading it starts on, until the FRONT sensor (port 3) reads targetMm:
 * forward while it reads more, backward if it is already closer than that. Speed is proportional to the
 * error (config::DIST_MOVE_KP), capped at maxSpeed (-127..127 units), never under DIST_MOVE_MIN_SPEED,
 * and it stops and brakes within config::DIST_MOVE_TOLERANCE_MM. No valid reading (nothing in range,
 * 0, or no sensor) for config::DIST_MOVE_NO_READING_MS: it stops instead of driving blind. True if it
 * got there; false on timeout or no reading. Cancels any LemLib motion first.
 *   auton::moveF(150, 1500);   // drive until the front sensor reads 150 mm, give up after 1.5 s
 */
bool moveF(double targetMm, int timeoutMs, int maxSpeed = config::DIST_MOVE_MAX_SPEED);
/** The same on the BACK sensor (port 9): backward while it reads more than targetMm, forward if less.
 *   auton::moveB(80, 1200);    // back up until the back sensor reads 80 mm */
bool moveB(double targetMm, int timeoutMs, int maxSpeed = config::DIST_MOVE_MAX_SPEED);

/**
 * Robot #1's moveB, kept as it was (the 6-argument form): a PD loop on the BACK distance sensor.
 *   distance   the target reading, in MILLIMETRES.
 *   forwards   false negates the whole output (the robot backs up), applied AFTER the PD.
 *   decreasing true when the reading gets SMALLER as the move goes on; wrong = drives the wrong way.
 *   maxSpeed   power cap, -127..127 units, not voltage.
 * With nothing in range it drives BLIND at maxSpeed until timeOutMs, so always give a tight one.
 * It writes the drive motors directly, so it cancels any LemLib motion first.
 */
void moveB(double distance, bool forwards, bool decreasing, int maxSpeed, int minSpeed, int timeOutMs);
int backDistanceMm();

}  // namespace auton
