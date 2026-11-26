#include "auton.hpp"

#include "config.hpp"
#include "robot.hpp"
#include "scoring.hpp"
#include "screen.hpp"

#include "pros/error.h"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>

namespace auton {

namespace preset = config::lift_preset;

namespace {
// The heading the route last asked for. drive() goes straight along it, like the 11/5 code's moves.
double commandedHeading = 0.0;
}  // namespace

void wait(int ms) {
    if (ms > 0) pros::delay(static_cast<std::uint32_t>(ms));
}

// ---------------------------------------------------------------------------------------------- lift

void liftTo(int index) {
    const int i = std::clamp(index, 0, preset::PRESET_COUNT - 1);
    robot::lift.setTarget(preset::PRESETS[i]);
}

void liftToDeg(double degrees, bool precise) { robot::lift.setTarget(degrees, precise); }

void liftDown() { robot::lift.descendFast(); }

bool waitLift(int timeoutMs) {
    const std::uint32_t start = pros::millis();
    while (!robot::lift.isSettled()) {
        if (robot::lift.isBlocked() || robot::lift.isFaulted()) return false;
        if (timeoutMs > 0 && pros::millis() - start >= static_cast<std::uint32_t>(timeoutMs)) return false;
        pros::delay(10);
    }
    return true;
}

// ------------------------------------------------------------------------------ claw, toggle, score

void clawOpen() { robot::claw.clampOpen(); }
void clawClose() { robot::claw.clampClose(); }
void clawExtake() { robot::claw.rollerOut(); }
void clawIntake() { robot::claw.rollerIn(); }
void grab() { robot::claw.grabFull(); }
void clawHold() { robot::claw.holdLight(); }
void score() { scoring::score(true); }
bool waitScoreRelease(int timeoutMs) {
    const std::uint32_t start = pros::millis();
    while (scoring::scoreHolding()) {
        if (timeoutMs > 0 && pros::millis() - start >= static_cast<std::uint32_t>(timeoutMs)) return false;
        pros::delay(10);
    }
    return true;
}
void grabAndLift() { scoring::grab(); }
void sideToggle(int mv) { robot::sideToggle.move_voltage(mv); }

// ------------------------------------------------------------------------------------------- drive

void drive(double inches, int timeoutMs, bool async) {
    // Wait for a running move first: the target is worked out from where the robot ends up.
    robot::chassis.waitUntilDone();
    const lemlib::Pose pose = robot::chassis.getPose();
    const double rad = commandedHeading * M_PI / 180.0;
    const float x = static_cast<float>(pose.x + inches * std::sin(rad));
    const float y = static_cast<float>(pose.y + inches * std::cos(rad));
    robot::chassis.moveToPoint(x, y, timeoutMs, {.forwards = inches >= 0.0}, true);
    if (!async) robot::chassis.waitUntilDone();
}

void turnTo(double headingDeg, int timeoutMs, bool async) {
    robot::chassis.turnToHeading(static_cast<float>(headingDeg), timeoutMs, {}, true);
    commandedHeading = headingDeg;
    if (!async) robot::chassis.waitUntilDone();
}

void swing(double headingDeg, int direction, int timeoutMs, bool async) {
    // Same choice as the 11/5 code: turn the short way, holding the side that makes the free side
    // drive forward (direction 1) or backward (direction -1).
    robot::chassis.waitUntilDone();
    const double diff = std::remainder(headingDeg - robot::chassis.getPose().theta, 360.0);
    const bool counterclockwise = diff < 0.0;
    const bool forward = direction >= 0;
    const lemlib::DriveSide locked =
        (forward == counterclockwise) ? lemlib::DriveSide::LEFT : lemlib::DriveSide::RIGHT;
    robot::chassis.swingToHeading(static_cast<float>(headingDeg), locked, timeoutMs,
                                  {.direction = counterclockwise ? lemlib::AngularDirection::CCW_COUNTERCLOCKWISE
                                                                 : lemlib::AngularDirection::CW_CLOCKWISE},
                                  true);
    commandedHeading = headingDeg;
    if (!async) robot::chassis.waitUntilDone();
}

void boomerang(double x, double y, int direction, double headingDeg, double lead, int timeoutMs, bool async) {
    robot::chassis.moveToPose(static_cast<float>(x), static_cast<float>(y), static_cast<float>(headingDeg), timeoutMs,
                              {.forwards = direction >= 0, .lead = static_cast<float>(lead)}, true);
    commandedHeading = headingDeg;
    if (!async) robot::chassis.waitUntilDone();
}

void waitDrive() { robot::chassis.waitUntilDone(); }

// --------------------------------------------------------------------------------- start correction

namespace {

/** One validated reading, mm, or -1. */
double validMm(pros::Distance& sensor) {
    const std::int32_t mm = sensor.get();
    if (mm <= 0 || mm > config::START_ALIGN_MAX_MM) return -1.0;
    if (sensor.get_confidence() < config::START_ALIGN_MIN_CONFIDENCE) return -1.0;
    return static_cast<double>(mm);
}

constexpr int kHistorySize = 64;
struct Sample {
    std::uint32_t ms;
    double mm;
};
Sample history[kHistorySize];
int historyCount = 0;
int historyNext = 0;
pros::Mutex historyGate;

std::atomic<bool> poseRan{false};
std::atomic<bool> poseAligned{false};
std::atomic<int> poseShiftThou{0};  // thousandths of an inch
std::atomic<int> poseLeftMm{-1};

/** Settled average of the history, or -1: enough recent, tightly grouped samples to trust. */
double historyAverage() {
    std::lock_guard<pros::Mutex> guard(historyGate);
    if (historyCount < 5) return -1.0;
    const std::uint32_t now = pros::millis();
    double sum = 0.0, lo = 1e9, hi = -1e9;
    int n = 0;
    for (int i = 0; i < historyCount; ++i) {
        const Sample& s = history[i];
        if (now - s.ms > static_cast<std::uint32_t>(config::START_ALIGN_HISTORY_MS)) continue;
        sum += s.mm;
        lo = std::min(lo, s.mm);
        hi = std::max(hi, s.mm);
        ++n;
    }
    if (n < 5 || hi - lo > config::START_ALIGN_HISTORY_SPREAD_MM) return -1.0;
    return sum / n;
}

}  // namespace

double leftDistanceMm() { return validMm(robot::leftDistance); }
double frontDistanceMm() { return validMm(robot::frontDistance); }

double readLeftAveraged(int ms) {
    const std::uint32_t start = pros::millis();
    double sum = 0.0;
    int n = 0;
    do {
        const double mm = validMm(robot::leftDistance);
        if (mm > 0.0) {
            sum += mm;
            ++n;
        }
        pros::delay(10);
    } while (ms > 0 && pros::millis() - start < static_cast<std::uint32_t>(ms));
    return n > 0 ? sum / n : -1.0;
}

void startAlignSample() {
    const double mm = validMm(robot::leftDistance);
    if (mm <= 0.0) return;
    std::lock_guard<pros::Mutex> guard(historyGate);
    history[historyNext] = Sample{pros::millis(), mm};
    historyNext = (historyNext + 1) % kHistorySize;
    if (historyCount < kHistorySize) ++historyCount;
}

double startAlignPreview() {
    {
        std::lock_guard<pros::Mutex> guard(historyGate);
        if (historyCount == 0) return -1.0;
        const int last = (historyNext + kHistorySize - 1) % kHistorySize;
        if (pros::millis() - history[last].ms > static_cast<std::uint32_t>(config::START_ALIGN_HISTORY_STALE_MS)) {
            return -1.0;
        }
    }
    return historyAverage();
}

double startShiftIn() { return poseShiftThou.load() / 1000.0; }
double startLeftMm() { return poseLeftMm.load(); }
bool startAligned() { return poseAligned.load(); }
bool startPoseRan() { return poseRan.load(); }

bool startPose(double x, double y, double thetaDeg, double expectedLeftMm) {
    // chassis.calibrate() RESETS the pose, so the correction must come after it.
    const std::uint32_t waitStart = pros::millis();
    while (!screen::calibrated &&
           pros::millis() - waitStart < static_cast<std::uint32_t>(config::START_ALIGN_CALIBRATE_WAIT_MS)) {
        pros::delay(10);
    }
    const bool calibratedInTime = screen::calibrated;

    double measured = -1.0;
    if (expectedLeftMm > 0.0) {
        const double preview = startAlignPreview();
        const double confirm =
            readLeftAveraged(preview > 0.0 ? config::START_ALIGN_CONFIRM_MS : config::START_ALIGN_SAMPLE_MS);
        if (preview > 0.0 && confirm > 0.0) {
            measured = std::fabs(preview - confirm) <= config::START_ALIGN_CONFIRM_TOL_MM ? preview : confirm;
        } else if (confirm > 0.0) {
            measured = confirm;
        } else if (preview > 0.0) {
            measured = preview;
        }
    }

    // Further than expected = +x (robot's right), closer = -x; over START_ALIGN_MAX_IN is dropped.
    double dxIn = 0.0;
    bool applied = false;
    if (measured > 0.0 && expectedLeftMm > 0.0) {
        const double candidate = (measured - expectedLeftMm) / 25.4;
        if (std::fabs(candidate) <= config::START_ALIGN_MAX_IN) {
            dxIn = candidate;
            applied = true;
        }
    }

    // dx goes along the robot's right axis (cos theta, -sin theta).
    const double rad = thetaDeg * M_PI / 180.0;
    const double px = x + dxIn * std::cos(rad);
    const double py = y - dxIn * std::sin(rad);
    robot::chassis.setPose(static_cast<float>(px), static_cast<float>(py), static_cast<float>(thetaDeg));
    commandedHeading = thetaDeg;

    poseRan.store(true);
    poseAligned.store(applied);
    poseShiftThou.store(static_cast<int>(dxIn * 1000.0));
    poseLeftMm.store(measured > 0.0 ? static_cast<int>(measured) : -1);

    // A late calibration will reset the pose; re-apply it once from a short-lived task.
    if (!calibratedInTime) {
        static std::unique_ptr<pros::Task> reapply;
        reapply = std::make_unique<pros::Task>(
            [px, py, thetaDeg] {
                const std::uint32_t start = pros::millis();
                while (!screen::calibrated &&
                       pros::millis() - start < static_cast<std::uint32_t>(config::START_ALIGN_REAPPLY_WINDOW_MS)) {
                    pros::delay(10);
                }
                if (screen::calibrated) {
                    pros::delay(20);
                    robot::chassis.setPose(static_cast<float>(px), static_cast<float>(py), static_cast<float>(thetaDeg));
                }
            },
            TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "start-pose-reapply");
    }
    return applied;
}

// ------------------------------------------------------------------------------------------- moveB

void moveB(double distance, bool forwards, bool decreasing, int maxSpeed, int minSpeed, int timeOutMs) {
    // Writes the drive motors directly, so nothing else may own the drive.
    robot::chassis.cancelAllMotions();
    while (robot::chassis.isInMotion()) pros::delay(10);

    double prevError = 0;
    double error = 0;
    const std::uint32_t startTime = pros::millis();
    std::uint32_t settleStartTime = 0;
    bool isSettled = false;
    const char* outcome = "TIMED OUT";
    double lastSeen = -1.0;  // mm; -1 if it never got a valid reading
    while (true) {
        if (pros::millis() - startTime > static_cast<std::uint32_t>(timeOutMs)) break;
        const std::int32_t currentDistance = robot::backDistance.get();
        if (currentDistance == PROS_ERR) {
            outcome = "SENSOR ERR";
            break;
        }
        lastSeen = static_cast<double>(currentDistance);
        if (currentDistance >= config::MOVEB_OUT_OF_RANGE_MM) {
            // Nothing in range: drive BLIND at maxSpeed until timeOutMs ends the move.
            const int approachPower = forwards ? maxSpeed : -maxSpeed;
            robot::leftDrive.move(approachPower);
            robot::rightDrive.move(approachPower);
            prevError = 0;
            pros::delay(config::MOVEB_LOOP_MS);
            continue;
        }
        error = decreasing ? currentDistance - distance : distance - currentDistance;
        if (std::fabs(error) <= config::MOVEB_TOLERANCE_MM) {
            if (!isSettled) {
                settleStartTime = pros::millis();
                isSettled = true;
            } else if (pros::millis() - settleStartTime >= static_cast<std::uint32_t>(config::MOVEB_SETTLE_MS)) {
                outcome = "SETTLED";
                break;
            }
        } else {
            isSettled = false;
        }
        const double derivative = error - prevError;
        double motorPower = config::MOVEB_KP * error + config::MOVEB_KD * derivative;
        motorPower = std::clamp(motorPower, -static_cast<double>(maxSpeed), static_cast<double>(maxSpeed));
        const int effectiveMinSpeed = minSpeed > 0 ? minSpeed : config::MOVEB_DEFAULT_MIN_SPEED;
        if (std::fabs(motorPower) > 0 && std::fabs(motorPower) < effectiveMinSpeed) {
            motorPower = motorPower > 0 ? effectiveMinSpeed : -effectiveMinSpeed;
        }
        const int finalMotorPower = static_cast<int>(forwards ? motorPower : -motorPower);
        robot::leftDrive.move(finalMotorPower);
        robot::rightDrive.move(finalMotorPower);
        prevError = error;
        pros::delay(config::MOVEB_LOOP_MS);
    }
    robot::leftDrive.move(0);
    robot::rightDrive.move(0);

    // Signed: negative = stopped SHORT, positive = went PAST.
    const double finalError = lastSeen < 0.0 ? 0.0 : (decreasing ? lastSeen - distance : distance - lastSeen);
    const std::uint32_t took = pros::millis() - startTime;
    std::printf("moveB: target %.0f mm, got %.0f mm, error %+.0f mm, %lu ms, %s\n", distance, lastSeen, finalError,
                static_cast<unsigned long>(took), outcome);
    pros::screen::print(pros::E_TEXT_MEDIUM, 9, "MOVEB tgt %.0f got %.0f err %+.0fmm %lums %s   ", distance, lastSeen,
                        finalError, static_cast<unsigned long>(took), outcome);
}

int backDistanceMm() { return robot::backDistance.get(); }

// -------------------------------------------------------------------------------- moveF / moveB(mm)

namespace {

/** A usable raw reading, mm, or -1: PROS_ERR (no sensor), 0 (no measurement) or nothing in range. */
double usableMm(pros::Distance& sensor) {
    const std::int32_t mm = sensor.get();
    if (mm == PROS_ERR || mm <= 0 || mm >= config::MOVEB_OUT_OF_RANGE_MM) return -1.0;
    return static_cast<double>(mm);
}

void driveArcade(double forward, double turn) {
    robot::leftDrive.move(static_cast<int>(std::clamp(forward + turn, -127.0, 127.0)));
    robot::rightDrive.move(static_cast<int>(std::clamp(forward - turn, -127.0, 127.0)));
}

// Average drive wheel speed right now, mm/s, + = robot moving in its own forward direction. The sensor
// only refreshes every ~33 ms (too slow and steppy for a clean derivative), so this comes from the drive
// motors' own encoders instead. get_actual_velocity() reports each motor's RPM on the blue cartridge's
// native 0-600 scale; DRIVE_RPM is the wheel's RPM at that same native 600 (600 rpm blue through the
// drive's external gearing), so DRIVE_RPM / 600 converts motor RPM to wheel RPM.
double chassisForwardMmPerS() {
    const double leftRpm = robot::leftDrive.get_actual_velocity();
    const double rightRpm = robot::rightDrive.get_actual_velocity();
    if (leftRpm == PROS_ERR_F || rightRpm == PROS_ERR_F) return 0.0;
    const double wheelRpm = ((leftRpm + rightRpm) / 2.0) * (config::DRIVE_RPM / 600.0);
    constexpr double wheelCircumferenceMm = M_PI * config::DRIVE_WHEEL_DIAMETER_IN * 25.4;
    return wheelRpm / 60.0 * wheelCircumferenceMm;
}

/** facing = +1 for a sensor on the front (driving forward makes it read less), -1 for one on the back. */
bool driveToReading(pros::Distance& sensor, int facing, double targetMm, int timeoutMs, int maxSpeed,
                    const char* name) {
    // Writes the drive motors directly, so nothing else may own the drive.
    robot::chassis.cancelAllMotions();
    while (robot::chassis.isInMotion()) pros::delay(10);

    const double heading = robot::chassis.getPose().theta;  // hold the heading it starts on
    const double cap = std::clamp(static_cast<double>(std::abs(maxSpeed)), 0.0, 127.0);
    const std::uint32_t start = pros::millis();
    std::uint32_t lastValid = start;
    std::uint32_t inTolSince = 0;
    double lastMm = -1.0;
    double worstOvershootMm = 0.0;  // how far past the target, on the far side of where it started
    int startSign = 0;              // sign of error on the first good reading
    const char* outcome = "TIMED OUT";
    bool reached = false;
    while (pros::millis() - start < static_cast<std::uint32_t>(timeoutMs)) {
        const std::uint32_t now = pros::millis();
        const double mm = usableMm(sensor);
        if (mm < 0.0) {
            driveArcade(0.0, 0.0);  // never drive blind
            if (now - lastValid >= static_cast<std::uint32_t>(config::DIST_MOVE_NO_READING_MS)) {
                outcome = "NO READING";
                break;
            }
            pros::delay(config::MOVEB_LOOP_MS);
            continue;
        }
        lastValid = now;
        lastMm = mm;
        const double error = mm - targetMm;  // + = still further away than the target
        if (startSign == 0) startSign = (error > 0.0) ? 1 : -1;
        if (startSign > 0 ? error < 0.0 : error > 0.0) {
            worstOvershootMm = std::max(worstOvershootMm, std::fabs(error));
        }

        // Closing speed toward the target: + while still approaching, - once past it (or pulling away).
        const double approachMmPerS = facing * chassisForwardMmPerS();

        const bool inPosition = std::fabs(error) <= config::DIST_MOVE_TOLERANCE_MM;
        const bool slowEnough = std::fabs(approachMmPerS) <= config::DIST_MOVE_SETTLE_VEL_MMPS;
        if (inPosition && slowEnough) {
            if (inTolSince == 0) inTolSince = now;
            if (now - inTolSince >= static_cast<std::uint32_t>(config::DIST_MOVE_SETTLE_MS)) {
                outcome = "REACHED";
                reached = true;
                break;
            }
        } else {
            inTolSince = 0;
        }
        if (inPosition) {
            // Hold here actively -- move(0) would just coast, and coasting is how this used to drift
            // past the band after already being declared REACHED.
            robot::leftDrive.move_velocity(0);
            robot::rightDrive.move_velocity(0);
            pros::delay(config::MOVEB_LOOP_MS);
            continue;
        }

        // PD on the error. The D term brakes against closing speed, and once it's coming in fast enough
        // it can flip the output past zero to actively push back the other way, clamped to the cap same
        // as the forward push. The min-speed floor only ever raises a push that is still headed toward
        // the target -- it must never override the D term's brake.
        double output = config::DIST_MOVE_KP * error - config::DIST_MOVE_KD * approachMmPerS;
        const bool pushingToward = (output > 0.0) == (error > 0.0);
        if (pushingToward && std::fabs(output) < config::DIST_MOVE_MIN_SPEED) {
            output = (error > 0.0) ? static_cast<double>(config::DIST_MOVE_MIN_SPEED)
                                    : -static_cast<double>(config::DIST_MOVE_MIN_SPEED);
        }
        output = std::clamp(output, -cap, cap);
        // Front sensor: driving forward closes the front gap. Back sensor: driving backward closes it.
        const double forward = output * facing;
        const double turn = config::DIST_MOVE_HEADING_KP * (heading - robot::chassis.getPose().theta);
        driveArcade(forward, turn);
        pros::delay(config::MOVEB_LOOP_MS);
    }
    // Stop and hold still.
    robot::leftDrive.move_velocity(0);
    robot::rightDrive.move_velocity(0);

    const std::uint32_t took = pros::millis() - start;
    std::printf("%s: target %.0f mm, got %.0f mm, overshoot %.0f mm, %lu ms, %s\n", name, targetMm, lastMm,
                worstOvershootMm, static_cast<unsigned long>(took), outcome);
    pros::screen::print(pros::E_TEXT_MEDIUM, 9, "%s tgt %.0f got %.0f ovr %.0f %lums %s   ", name, targetMm, lastMm,
                        worstOvershootMm, static_cast<unsigned long>(took), outcome);
    return reached;
}

}  // namespace

bool moveF(double targetMm, int timeoutMs, int maxSpeed) {
    return driveToReading(robot::frontDistance, 1, targetMm, timeoutMs, maxSpeed, "MOVEF");
}

bool moveB(double targetMm, int timeoutMs, int maxSpeed) {
    return driveToReading(robot::backDistance, -1, targetMm, timeoutMs, maxSpeed, "MOVEB");
}

}  // namespace auton
