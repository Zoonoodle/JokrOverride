#pragma once
// Grab and score: the two jobs L2 does, also used by the routes.
//   GRAB   claw HOLD at once (clamp closes, roller pulls in). The driver's L2 grab never moves the lift.
//          A route's grab(true) (auton::grabAndLift()) also bumps it: if the arm was at the bottom
//          (config::GRAB_AT_BOTTOM_DEG), config::GRAB_LIFT_DELAY_MS later the lift goes up to
//          config::GRAB_LIFT_DEG, unless another lift command came first; with the arm up it stays put.
//   SCORE  the lift heads to 0 with the pin held (at config::GRAB_HOLD_PCT).
//          DRIVER (two taps): the first L2 starts it. When the pin lands (the lift stalls on the cup:
//          Robot #1's ContactDetector, or the lift's own jam detector) the lift stops, light on the stack,
//          still holding; with no cup it comes down to the bottom, still holding. The SECOND L2 (any time)
//          RELEASEs (clamp opens, roller stops), the lift carries on to 0, then the R1 mode.
//          ROUTE (auton::score()): lets go by itself on the landing (the lift pauses
//          config::SCORE_RELEASE_SETTLE_MS and carries on), at config::SCORE_RELEASE_FLOOR_DEG, or after
//          SCORE_RELEASE_MAX_MS.
//          X/Y, L1/R1, D-pad down (or disabling) while it holds ends the score with the pin still held.
//          An empty claw just opens at once.
//   EMPTY-CLAW MODE (driver): READY (clamp shut + roller in: it autograbs what the robot drives into) or
//          OPEN (clamp kept driving open at config::OPEN_MODE_CLAMP_PCT, roller stopped). R1 pressed at the
//          bottom with an empty claw switches it; it is sticky (READY at power-on) and a driver score goes
//          back to it after letting go. L2 goes by the clamp: shut (READY) = score, open (OPEN) = grab.
//   READY  after a driver score: once the arm has been back at the bottom config::READY_SETTLE_MS AND the
//          claw has been open config::READY_OPEN_MIN_MS since the release (the timed open), it shuts the
//          clamp, and config::READY_ROLLER_DELAY_MS later spins the roller in, until the next
//          claw command. From R1 the clamp shuts at once. L1/R1/X/Y before the clamp starts, or
//          disabling, cancels it (claw left open); an L2 press grabs (clamp still open) or scores (clamp
//          already shutting) at once; an R1 switch stops it.
// They run on their own task, so nothing waits on them.

namespace scoring {

/** Starts the task that runs grabs and scores. Call once from initialize(). */
void startTask();

/** L2: GRAB if the clamp is open, SCORE if it is shut or shutting (a pin held, or READY), and during a
 *  driver score the second tap that lets go. Otherwise ignored only while a grab or score is running. */
void pressL2();
/** R1 PRESS: at the bottom (config::GRAB_AT_BOTTOM_DEG) with an empty claw and no grab or score running,
 *  switches the empty-claw mode READY <-> OPEN and applies it; true if it did (that press must not lower
 *  the lift). Otherwise false: R1 is the hold-to-lower. */
bool pressR1();
/** The driver's empty-claw mode, "READY" or "OPEN". */
const char* emptyModeName();
/** Never wait. grab(true) is auton::grabAndLift() (with the lift bump); pressL2() uses grab(false).
 *  score(true) is auton::score(): the lift comes down at config::AUTON_SCORE_LIFT_SPEED of the driver's. */
void grab(bool lift = true);
void score(bool fromRoute = false);

/** True while a grab or score still owns the lift: the grab until its lift move, the score until the
 *  lift is down, X/Y take over, or config::SEQUENCE_MAX_MS. A score from autonomous stops counting when
 *  autonomous ends, so it never holds up driver control. */
bool busy();

/** Drop a press the task has not started yet (disabled()). */
void clearRequest();

/** True from a score request until its claw lets go (or the score ends without letting go). */
bool scoreHolding();
/** The last score's claw, for the brain: "SCORE hold", "REL stall", "REL bottom", "REL time",
 *  "REL lift" (a route moved the lift), "SCORE kept" (X/Y or disable kept the pin), or "". */
const char* statusText();

}  // namespace scoring
