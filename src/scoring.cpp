#include "scoring.hpp"

#include "config.hpp"
#include "robot.hpp"
#include "subsystems/contact_detector.hpp"

#include "pros/misc.hpp"
#include "pros/rtos.hpp"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <memory>

namespace scoring {

namespace {
enum Request { NONE = 0, GRAB = 1, SCORE = 2, READY_NOW = 3 };
std::atomic<int> requested{NONE};
// The driver's empty-claw mode, switched by R1 at the bottom. Sticky; READY at power-on.
enum EmptyMode { M_READY = 0, M_OPEN = 1 };
std::atomic<int> emptyMode{M_READY};
std::atomic<std::uint32_t> modeSeq{0};  // goes up on every switch, so a READY in progress can tell
std::atomic<bool> running{false};
std::atomic<std::uint32_t> scoreStartedAt{0};  // 0 = no score waiting for the lift to get down
std::atomic<bool> scoreInAuton{false};         // that score was a route's
std::atomic<bool> nextScoreFromRoute{false};   // set by score(true), read when the score starts
std::atomic<bool> nextGrabLifts{true};         // set by grab(lift), read when the grab starts
std::atomic<bool> scoreFromRoute{false};       // the score now running came from auton::score()
// What the last score's claw did, for the brain screen and waitScoreRelease(). LANDED / DOWN / REL_L2 are
// the driver's two-tap score: landed on a stack (or down at the bottom) still holding, then let go by L2.
enum Status { S_NONE = 0, S_HOLDING, S_STALL, S_BOTTOM, S_TIMEOUT, S_LIFT, S_KEPT, S_LANDED, S_DOWN, S_REL_L2 };
std::atomic<int> status{S_NONE};
std::atomic<bool> readyWaiting{false};  // a driver score is setting up READY: L2 may interrupt it
std::atomic<bool> awaitingTap{false};   // a driver score is holding the pin: the next L2 lets go
std::atomic<bool> releaseTap{false};    // ...and that L2 came
std::unique_ptr<pros::Task> task;

/** Waits ms, false if the robot was disabled meanwhile. */
bool waitEnabled(int ms) {
    const std::uint32_t start = pros::millis();
    while (pros::millis() - start < static_cast<std::uint32_t>(ms)) {
        if (pros::competition::is_disabled()) return false;
        pros::delay(10);
    }
    return true;
}

/** Waits ms for READY; false if disabled, a new press came in (L2, or R1 switching the mode), or
 *  (liftCancels) the driver moved the lift. */
bool waitReady(int ms, bool liftCancels, std::uint32_t seq) {
    const std::uint32_t start = pros::millis();
    while (pros::millis() - start < static_cast<std::uint32_t>(ms)) {
        if (pros::competition::is_disabled() || requested.load() != NONE || modeSeq.load() != seq) return false;
        if (liftCancels && (robot::lift.isManual() || robot::lift.driverMoving())) return false;
        pros::delay(10);
    }
    return true;
}

/** READY: shut the clamp, and READY_ROLLER_DELAY_MS later spin the roller in. afterScore (a driver score
 *  that let go at releasedAt): first wait until BOTH the arm has been back at the bottom READY_SETTLE_MS
 *  AND the claw has been open READY_OPEN_MIN_MS since the release. Without it (R1 switching to READY,
 *  the arm already down) the clamp starts at once. */
void runReady(bool afterScore, std::uint32_t releasedAt = 0) {
    struct Flag {
        Flag() { readyWaiting.store(true); }
        ~Flag() { readyWaiting.store(false); }
    } flag;
    const std::uint32_t seq = modeSeq.load();
    auto stillWanted = [seq] { return modeSeq.load() == seq && emptyMode.load() == M_READY; };
    if (afterScore) {
        auto& lift = robot::lift;
        const std::uint32_t start = pros::millis();
        // The bottom, not the end of the FINAL/SEAT press. Anything else taking the lift cancels READY.
        while (lift.getPosition() > config::GRAB_AT_BOTTOM_DEG) {
            if (pros::competition::is_disabled() || requested.load() != NONE || modeSeq.load() != seq ||
                lift.isManual() || lift.driverMoving() || lift.isBlocked() || lift.isFaulted() ||
                pros::millis() - start >= static_cast<std::uint32_t>(config::READY_BOTTOM_MAX_MS)) {
                return;  // the claw stays open, roller stopped
            }
            pros::delay(10);
        }
        // READY_SETTLE_MS from here, and at least READY_OPEN_MIN_MS open since the release: whichever is later.
        int waitMs = config::READY_SETTLE_MS;
        const std::uint32_t openFor = pros::millis() - releasedAt;
        if (openFor < static_cast<std::uint32_t>(config::READY_OPEN_MIN_MS)) {
            waitMs = std::max(waitMs, config::READY_OPEN_MIN_MS - static_cast<int>(openFor));
        }
        if (!waitReady(waitMs, true, seq)) return;
    }
    if (!stillWanted()) return;
    robot::claw.readyClose();
    // Once the clamp is closing, only disabling, an L2 press or an R1 switch stops the roller starting.
    if (!waitReady(config::READY_ROLLER_DELAY_MS, false, seq) || !stillWanted()) return;
    robot::claw.readyIntake();
}

void runGrab() {
    status.store(S_NONE);
    const bool withLift = nextGrabLifts.exchange(true);
    robot::claw.hold();
    // The driver's L2 grab never moves the lift (he drives into the pin). A route's grabAndLift() bumps it,
    // and only off the floor: a grab with the arm up leaves the lift alone.
    if (!withLift || robot::lift.getPosition() > config::GRAB_AT_BOTTOM_DEG) return;
    const std::uint32_t seq = robot::lift.commandSeq();
    if (!waitEnabled(config::GRAB_LIFT_DELAY_MS)) return;
    // Only if nothing else has moved the lift since the grab started (L1/R1, X/Y or a route).
    if (robot::lift.commandSeq() == seq && !robot::lift.driverMoving()) robot::lift.setTarget(config::GRAB_LIFT_DEG);
}

subsystems::ContactDetector::Config contactConfig() {
    return subsystems::ContactDetector::Config{
        config::SCORE_CONTACT_SETTLE_MS,       config::SCORE_CONTACT_IGNORE_MS,
        config::SCORE_CONTACT_MS,              config::SCORE_CONTACT_BASELINE_TAU_MS,
        config::SCORE_CONTACT_OUTPUT_TAU_MS,   config::SCORE_CONTACT_LAG_DEG,
        config::SCORE_CONTACT_LAG_LEAK_MS,     config::SCORE_CONTACT_EFFORT_MV,
        config::SCORE_CONTACT_SPEED_FRAC,      config::SCORE_CONTACT_FREEZE_FRAC,
        config::SCORE_CONTACT_STALL_DEG_PER_S, config::SCORE_CONTACT_ARM_TRAVEL_DEG,
        config::SCORE_CONTACT_NOSTART_MS,
    };
}

/** Holds the claw while the score's descent runs, and says why it should let go. Runs on this task. */
Status watchForLanding(std::uint32_t liftSeq) {
    using subsystems::ContactDetector;
    const ContactDetector::Config cfg = contactConfig();
    ContactDetector detector;
    detector.reset();
    auto& lift = robot::lift;
    const std::uint32_t start = pros::millis();
    std::uint32_t prevT = start;
    double prevPos = lift.getPosition();
    double vel = 0.0;  // own estimate, same filter as the lift's, so nothing is read across tasks mid-write
    while (true) {
        pros::delay(10);
        // Disabled, or the driver took the lift (X/Y, L1/R1): keep the pin.
        if (pros::competition::is_disabled() || lift.isManual() || lift.driverMoving()) return S_KEPT;
        if (lift.commandSeq() != liftSeq) return S_LIFT;  // something else took the lift
        const std::uint32_t now = pros::millis();
        const double dt = std::max<std::uint32_t>(now - prevT, 1) / 1000.0;
        const double pos = lift.getPosition();
        vel += config::LIFT_VEL_FILTER * ((pos - prevPos) / dt - vel);
        prevPos = pos;
        prevT = now;
        if (lift.isBlocked() || lift.isFaulted()) return S_STALL;  // the lift's own jam detector got there first
        if (pos <= config::SCORE_RELEASE_FLOOR_DEG) return S_BOTTOM;
        if (now - start >= static_cast<std::uint32_t>(config::SCORE_RELEASE_MAX_MS)) return S_TIMEOUT;
        if (detector.step(dt, std::max(-vel, 0.0), lift.getOutputMv(), cfg) != ContactDetector::Trigger::NONE) {
            return S_STALL;
        }
    }
}

/** The driver's two-tap score: the pin stays held all the way. A landing (the lift stalls on the stack)
 *  stops the lift, light on the stack, still holding; with no cup it comes down to the bottom, still
 *  holding. The second L2 lets go, the lift carries on to 0, and then the R1 mode. */
void runDriverScore(double speed) {
    using subsystems::ContactDetector;
    const ContactDetector::Config cfg = contactConfig();
    ContactDetector detector;
    detector.reset();
    auto& lift = robot::lift;
    robot::claw.holdLight();  // hold power; the claw's heat guard still applies
    status.store(S_HOLDING);
    releaseTap.store(false);
    awaitingTap.store(true);
    struct Clear {
        ~Clear() { awaitingTap.store(false); }
    } clear;
    const std::uint32_t liftSeq = lift.commandSeq();
    std::uint32_t prevT = pros::millis();
    double prevPos = lift.getPosition();
    double vel = 0.0;  // own estimate, same filter as the lift's
    bool landed = false;
    while (!releaseTap.load()) {
        pros::delay(10);
        // Disabled, or the driver took the lift (X/Y, L1/R1, D-pad down): the score is over, pin kept.
        if (pros::competition::is_disabled() || lift.isManual() || lift.driverMoving() ||
            (!landed && lift.commandSeq() != liftSeq)) {
            status.store(S_KEPT);
            scoreStartedAt.store(0);
            return;
        }
        if (landed) continue;  // waiting for the second L2, lift stopped
        const std::uint32_t now = pros::millis();
        const double dt = std::max<std::uint32_t>(now - prevT, 1) / 1000.0;
        const double pos = lift.getPosition();
        vel += config::LIFT_VEL_FILTER * ((pos - prevPos) / dt - vel);
        prevPos = pos;
        prevT = now;
        // A landing: the detector above the slow zone (its planned slowdown would look like one), or the
        // lift's own jam detector anywhere.
        const bool contact = lift.isBlocked() || lift.isFaulted() ||
                             (pos > config::SCORE_RELEASE_FLOOR_DEG &&
                              detector.step(dt, std::max(-vel, 0.0), lift.getOutputMv(), cfg) !=
                                  ContactDetector::Trigger::NONE);
        if (contact) {
            lift.cancel();  // stop pushing: the motors brake-hold right there, on the stack
            landed = true;
            status.store(S_LANDED);
            scoreStartedAt.store(0);
        } else if (pos <= config::GRAB_AT_BOTTOM_DEG) {
            status.store(S_DOWN);  // no cup: down at the bottom (seated as usual), still holding
        }
    }
    // The second L2: let go, and carry on to 0. READY: the timed open, then the READY sequence. OPEN: the
    // clamp keeps driving open (openHold), roller stopped.
    awaitingTap.store(false);
    const bool readyMode = emptyMode.load() == M_READY;
    if (readyMode) robot::claw.release();
    else robot::claw.openHold();
    const std::uint32_t releasedAt = pros::millis();
    status.store(S_REL_L2);
    scoreStartedAt.store(releasedAt);
    lift.descendFast(speed);
    if (readyMode) runReady(true, releasedAt);
}

void runScore() {
    scoreInAuton.store(pros::competition::is_autonomous());
    const bool fromRoute = nextScoreFromRoute.exchange(false);
    scoreFromRoute.store(fromRoute);
    scoreStartedAt.store(pros::millis());
    const double speed = fromRoute ? config::AUTON_SCORE_LIFT_SPEED : 1.0;
    robot::lift.descendFast(speed);
    // The clamp open (nothing in the jaws): open now, as before. A shut clamp -- READY's included, which
    // may well have autograbbed a pin -- scores.
    if (!robot::claw.clampClosed()) {
        status.store(S_NONE);
        robot::claw.release();
        return;
    }
    if (!fromRoute) {  // the driver's L2: two taps
        runDriverScore(speed);
        return;
    }
    // A route's score: keep the pin on the way down, at hold power, and let go on the landing.
    robot::claw.holdLight();
    status.store(S_HOLDING);
    const Status why = watchForLanding(robot::lift.commandSeq());
    status.store(why);
    if (why == S_KEPT) {  // disabled, or the driver took the lift: the claw keeps the pin, the score is over
        scoreStartedAt.store(0);
        return;
    }
    if (why != S_STALL) {  // reached the floor, timed out, or the route moved the lift: just let go
        robot::claw.release();
        return;
    }
    // Landed: stop pushing on the stack while the clamp opens, then carry on to 0.
    const bool faulted = robot::lift.isFaulted();
    robot::lift.cancel();
    robot::claw.release();
    const std::uint32_t seq = robot::lift.commandSeq();
    if (!waitEnabled(config::SCORE_RELEASE_SETTLE_MS) || faulted) return;
    if (robot::lift.commandSeq() != seq || robot::lift.isManual() || robot::lift.driverMoving()) {
        return;  // someone else has the lift now
    }
    scoreStartedAt.store(pros::millis());  // the busy window starts again for the rest of the trip
    robot::lift.descendFast(speed);
}
}  // namespace

bool busy() {
    if (running.load() || requested.load() != NONE) return true;
    const std::uint32_t at = scoreStartedAt.load();
    if (at == 0) return false;
    // A route's score stops counting once autonomous is over, so driver control starts free.
    if (scoreInAuton.load() && !pros::competition::is_autonomous()) {
        scoreStartedAt.store(0);
        return false;
    }
    // A score owns the lift until it is down, something stops it, or SEQUENCE_MAX_MS (a route's slower
    // descent gets AUTON_SCORE_SEQUENCE_MAX_MS).
    const auto& lift = robot::lift;
    const int maxMs = scoreFromRoute.load() ? config::AUTON_SCORE_SEQUENCE_MAX_MS : config::SEQUENCE_MAX_MS;
    if (lift.isSeated() || lift.isBlocked() || lift.isFaulted() || lift.isManual() || lift.driverMoving() ||
        pros::millis() - at >= static_cast<std::uint32_t>(maxMs)) {
        scoreStartedAt.store(0);
        return false;
    }
    return true;
}

void clearRequest() { requested.store(NONE); }

bool scoreHolding() {
    const int s = status.load();
    return requested.load() == SCORE || (running.load() && (s == S_HOLDING || s == S_LANDED || s == S_DOWN));
}

const char* statusText() {
    switch (status.load()) {
        case S_HOLDING: return "SCORE hold";
        case S_STALL: return "REL stall";
        case S_BOTTOM: return "REL bottom";
        case S_TIMEOUT: return "REL time";
        case S_LIFT: return "REL lift";
        case S_KEPT: return "SCORE kept";
        case S_LANDED: return "LANDED L2=open";
        case S_DOWN: return "DOWN L2=open";
        case S_REL_L2: return "REL L2";
        default: return "";
    }
}

void grab(bool lift) {
    nextGrabLifts.store(lift);
    requested.store(GRAB);
}
void score(bool fromRoute) {
    nextScoreFromRoute.store(fromRoute);
    requested.store(SCORE);
}

void pressL2() {
    // The second tap of a driver score: let go (whatever the busy gate says).
    if (awaitingTap.load()) {
        releaseTap.store(true);
        return;
    }
    // Only a grab or score still running blocks it -- not the lift finishing its trip down, and not a
    // READY being set up (after a score, or by R1): the press cancels that and grabs.
    const int pending = requested.load();
    if (pending != NONE && pending != READY_NOW) return;
    if (running.load() && !readyWaiting.load()) return;
    // By the clamp itself: shut or shutting (HOLD, GRAB, READY -- which autograbs a pin the robot drives
    // into) = score; open (OPEN mode, a score's open wait) = grab.
    if (robot::claw.clampClosed()) score();
    else grab(false);  // the driver's grab never moves the lift
}

bool pressR1() {
    // Only at the bottom, with nothing in the jaws and no grab or score part-way through.
    if (robot::lift.getPosition() > config::GRAB_AT_BOTTOM_DEG || robot::claw.holding()) return false;
    const int pending = requested.load();
    if (pending == GRAB || pending == SCORE) return false;
    if (running.load() && !readyWaiting.load()) return false;
    const int next = emptyMode.load() == M_READY ? M_OPEN : M_READY;
    emptyMode.store(next);
    modeSeq.fetch_add(1);  // stops a READY that is part-way through
    if (next == M_OPEN) {
        if (pending == READY_NOW) requested.store(NONE);
        robot::claw.openHold();  // clamp keeps driving open (OPEN_MODE_CLAMP_PCT), roller stops
    } else {
        robot::claw.readyClose();     // the open drive stops now: the clamp starts shutting
        requested.store(READY_NOW);   // ...and the roller READY_ROLLER_DELAY_MS later (on this task)
    }
    return true;
}

const char* emptyModeName() { return emptyMode.load() == M_READY ? "READY" : "OPEN"; }

void startTask() {
    if (task) return;
    task = std::make_unique<pros::Task>(
        [] {
            while (true) {
                if (requested.load() != NONE) {
                    running.store(true);
                    const int r = requested.exchange(NONE);
                    if (r != NONE && !pros::competition::is_disabled()) {
                        if (r == GRAB) runGrab();
                        else if (r == SCORE) runScore();
                        else if (r == READY_NOW) runReady(false);
                    }
                    running.store(false);
                }
                pros::delay(10);
            }
        },
        TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "Grab/score");
}

}  // namespace scoring
