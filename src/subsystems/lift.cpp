#include "subsystems/lift.hpp"

#include "config.hpp"
#include "ports.hpp"
#include "pros/error.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace subsystems {

namespace preset = config::lift_preset;

Lift::Gains& Lift::gains() {
    // Function-local static: no static-init-order question with config's constants.
    static Gains g{config::LIFT_HOLD_KP, config::LIFT_HOLD_KI, config::LIFT_HOLD_KD,
                   config::LIFT_VEL_KP, config::LIFT_VEL_KI};
    return g;
}

Lift::Lift() : motors_(ports::LIFT, pros::v5::MotorGears::red) {
    motors_.set_encoder_units_all(pros::v5::MotorEncoderUnits::degrees);
    // brake() everywhere in this file means the firmware's own position HOLD, never coast.
    motors_.set_brake_mode_all(pros::v5::MotorBrake::hold);
    if (ports::LIFT_ROTATION != 0) {
        rotation_ = std::make_unique<pros::Rotation>(ports::LIFT_ROTATION);
        rotation_->set_reversed(config::LIFT_ROTATION_REVERSED);
    }
}

void Lift::initState() {
    sensorBad_ = false;
    lastGoodPosition_ = 0.0;
    if (rotation_) {
        // Bounded retry: a sensor still waking up answers PROS_ERR for a few ms.
        const std::uint32_t deadline = pros::millis() + config::LIFT_SENSOR_START_RETRY_MS;
        std::int32_t raw = rotation_->get_position();
        while (raw == PROS_ERR && pros::millis() < deadline) {
            pros::delay(5);
            raw = rotation_->get_position();
        }
        if (raw == PROS_ERR) sensorBad_ = true;
        else lastGoodPosition_ = raw / 100.0 / config::LIFT_ROTATION_RATIO;
    }
    active_ = false;
    goal_ = 0.0;
    precise_ = descent_ = descentFast_ = fastRequest_ = false;
    phase_ = Phase::HOLD;
    holdGoal_ = 0.0;
    velI_ = 0.0;
    gravityMv_ = 0.0;
    seatHot_ = false;
    finalSteadySince_ = 0;
    parkMv_ = 0.0;
    parkTimeout_ = false;
    holdSettleSince_ = 0;
    faulted_ = false;
    blocked_ = false;
    stallStart_ = 0;
    havePrevPosition_ = false;
    velocity_ = 0.0;
}

double Lift::getMotorPosition() const {
    // Motor degrees / LIFT_GEAR_RATIO, measured from where zero() was called (the arm at the bottom).
    const double motorDeg = motors_.get_position();
    if (!std::isfinite(motorDeg)) {
        sensorBad_ = true;
        return lastGoodPosition_;
    }
    lastGoodPosition_ = motorDeg / config::LIFT_GEAR_RATIO;
    return lastGoodPosition_;
}

double Lift::getSensorPosition() const {
    const std::int32_t raw = rotation_->get_position();
    // PROS_ERR is INT32_MAX: dividing it through would report millions of arm degrees.
    if (raw == PROS_ERR) {
        sensorBad_ = true;
        return lastGoodPosition_;
    }
    lastGoodPosition_ = raw / 100.0 / config::LIFT_ROTATION_RATIO;
    return lastGoodPosition_;
}

double Lift::getPosition() const { return rotation_ ? getSensorPosition() : getMotorPosition(); }

double Lift::getTemperature() const {
    double hottest = 0.0;
    for (double t : motors_.get_temperature_all()) hottest = std::max(hottest, t);
    return hottest;
}

void Lift::zero() {
    // The arm rests on its bottom stop at power-on, so that position IS 0. Done once, from initialize().
    if (rotation_) rotation_->set_position(0);
    else motors_.tare_position_all();
    lastGoodPosition_ = 0.0;
    havePrevPosition_ = false;  // the position just jumped to 0 by decree; not a velocity
}

void Lift::setTarget(double degrees, bool precise) {
    commandSeq_.fetch_add(1);
    const bool fromFast = fastRequest_;  // one-shot, consumed either way
    fastRequest_ = false;
    const double fastScale = fromFast ? fastScale_ : 1.0;
    fastScale_ = 1.0;
    const double clamped = std::clamp(degrees, preset::DOWN, preset::MAX);

    heldDir_ = 0;  // a command ends an L1/R1 move (it starts again next tick if still held)
    moveStart_ = pros::millis();
    parkTimeout_ = false;
    if (active_ && clamped == goal_ && precise == precise_ && !faulted_ && !blocked_) return;

    const double position = getPosition();
    const bool flying = active_ && !descent_ && !faulted_ && !blocked_ &&
                        (phase_ == Phase::DRIVE || phase_ == Phase::BRAKE || phase_ == Phase::APPROACH);
    const bool newIsDescent = !precise && clamped <= config::LIFT_BOTTOM_GOAL_DEG;
    if (flying && precise == precise_ && !newIsDescent) {
        goal_ = clamped;  // retarget mid-move without restarting it
        minDist_ = std::fabs(goal_ - position);
        return;
    }

    active_ = true;
    descentFast_ = fromFast;
    faulted_ = false;
    blocked_ = false;
    goal_ = clamped;
    precise_ = precise;
    descent_ = !precise_ && goal_ <= config::LIFT_BOTTOM_GOAL_DEG;
    const std::uint32_t now = pros::millis();
    if (descent_) {
        enterDescend(now, position,
                     descentFast_ ? config::LIFT_FAST_DESCENT_TOP_PCT * fastScale : config::LIFT_DESCENT_TOP_PCT,
                     descentFast_ ? config::LIFT_FAST_DESCENT_MID_PCT * fastScale : config::LIFT_DESCENT_MID_PCT);
        return;
    }
    if (std::fabs(goal_ - position) <= arrivalTolerance()) enterHold(now, goal_);
    else enterDrive(now, position);
}

void Lift::moveTo(double degrees, int timeoutMs, bool waitUntilSettled) {
    setTarget(degrees);
    if (!waitUntilSettled) return;
    const std::uint32_t start = pros::millis();
    while (!isSettled() && !isBlocked() && !isFaulted()) {
        if (timeoutMs > 0 && pros::millis() - start >= static_cast<std::uint32_t>(timeoutMs)) break;
        pros::delay(10);
    }
}

void Lift::descendFast(double speedScale) {
    fastRequest_ = true;
    fastScale_ = std::clamp(speedScale, 0.1, 1.0);  // never 0: a zero-speed descent would never arrive
    setTarget(preset::DOWN);
}

void Lift::moveHeld(int direction) { heldRequest_.store(direction > 0 ? 1 : (direction < 0 ? -1 : 0)); }

void Lift::cancel() {
    commandSeq_.fetch_add(1);
    heldDir_ = 0;
    fastRequest_ = false;
    active_ = false;
    blocked_ = false;
    stallStart_ = 0;
    velI_ = 0.0;
    phase_ = Phase::HOLD;
}

const char* Lift::phaseName() const {
    if (!active_) return "";
    switch (phase_) {
        case Phase::DRIVE: return "DRIVE";
        case Phase::BRAKE: return "BRAKE";
        case Phase::APPROACH: return "APPROACH";
        case Phase::HOLD: return "HOLD";
        case Phase::PARK: return parkTimeout_ ? "PARK(t/o)" : "PARK";
        case Phase::DESCEND: return descentFast_ ? "DESC FAST" : "DESCEND";
        case Phase::FINAL: return "FINAL";
        case Phase::SEAT: return seatHot_ ? "SEAT(hot)" : (seatShort_ ? "SEAT(short)" : "SEAT");
    }
    return "";
}

void Lift::driverPower(double input) { manualPower_ = std::clamp(input, -1.0, 1.0); }

bool Lift::isManual() const { return std::fabs(manualPower_) > 0.02; }

double Lift::arrivalTolerance() const {
    return precise_ ? config::LIFT_PRECISE_TOLERANCE_DEG : config::LIFT_TOLERANCE_DEG;
}

double Lift::holdDeadband() const {
    return precise_ ? config::LIFT_HOLD_PRECISE_DEADBAND_DEG : config::LIFT_HOLD_DEADBAND_DEG;
}

double Lift::speedProfile(double dist, double dir) const {
    // Unsigned deg/s, smallest wins: the cruise cap, the braking curve sqrt(2 a d), and the final
    // taper, whose FLOOR is deliberate -- kP * dist alone decays and the last degrees dominate.
    const double cap = config::LIFT_FREE_SPEED_DEG_PER_S *
                       (dir >= 0.0 ? config::LIFT_UP_SPEED_PCT : config::LIFT_DOWN_SPEED_PCT) / 100.0;
    const double curve =
        std::sqrt(2.0 * config::LIFT_DECEL_DEG_PER_S2 * std::max(dist - config::LIFT_APPROACH_ZONE_DEG, 0.0));
    const double close = std::clamp(config::LIFT_APPROACH_KP_PER_S * dist, config::LIFT_APPROACH_MIN_DEG_PER_S,
                                    std::max(config::LIFT_APPROACH_DEG_PER_S, config::LIFT_APPROACH_MIN_DEG_PER_S));
    return std::min(cap, std::max(curve, close));
}

double Lift::descentSpeed(double position) const {
    double pct;
    if (position <= config::LIFT_DESCENT_SLOW_ZONE_DEG) pct = config::LIFT_DESCENT_SLOW_PCT;
    else if (position <= descentMidDeg_) pct = descentMidPct_;
    else pct = descentTopPct_;
    return config::LIFT_FREE_SPEED_DEG_PER_S * pct / 100.0;
}

void Lift::enterDrive(std::uint32_t now, double position) {
    phase_ = Phase::DRIVE;
    phaseStart_ = now;
    minDist_ = std::fabs(goal_ - position);
    stallStart_ = 0;
    velI_ = 0.0;
}

void Lift::enterBrake(std::uint32_t now) {
    phase_ = Phase::BRAKE;
    phaseStart_ = now;
    stallStart_ = 0;
    // Seed the integral with this arm's steady-state voltage: learned gravity plus back-EMF.
    const double kv = config::LIFT_MAX_MV / config::LIFT_FREE_SPEED_DEG_PER_S;  // mV per deg/s
    velI_ = std::clamp(gravityMv_ + kv * velocity_, -static_cast<double>(config::LIFT_VEL_MAX_MV),
                       static_cast<double>(config::LIFT_VEL_MAX_MV));
}

void Lift::enterHold(std::uint32_t now, double holdAt) {
    phase_ = Phase::HOLD;
    phaseStart_ = now;
    stallStart_ = 0;
    holdSettleSince_ = 0;
    parkTimeout_ = false;
    holdGoal_ = holdAt;
    // Hand the velocity loop's integral to the hold as this arm's gravity voltage, back-EMF taken
    // out. ONLY if the loop ran: straight out of DRIVE velI_ is 0 and PARK would freeze that.
    if (velI_ != 0.0) {
        const double kv = config::LIFT_MAX_MV / config::LIFT_FREE_SPEED_DEG_PER_S;  // mV per deg/s
        gravityMv_ = std::clamp(velI_ - kv * velocity_, -static_cast<double>(config::LIFT_HOLD_MAX_MV),
                                static_cast<double>(config::LIFT_HOLD_MAX_MV));
    }
    velI_ = 0.0;
}

void Lift::enterDescend(std::uint32_t now, double position, double topPct, double midPct) {
    phase_ = Phase::DESCEND;
    phaseStart_ = now;
    descentTopPct_ = topPct;
    descentMidPct_ = midPct;
    descentStart_ = position;
    descentMidDeg_ = config::LIFT_DESCENT_SLOW_ZONE_DEG +
                     config::LIFT_DESCENT_MID_FRACTION * std::max(position - config::LIFT_DESCENT_SLOW_ZONE_DEG, 0.0);
    descentRef_ = std::max(-velocity_, 0.0);
    stallStart_ = 0;
    velI_ = gravityMv_;
    seatHot_ = false;
    seatTempTick_ = 0;
}

void Lift::enterFinal(std::uint32_t now) {
    phase_ = Phase::FINAL;
    finalSteadySince_ = 0;
    phaseStart_ = now;
    stallStart_ = 0;
    descentRef_ = std::max(-velocity_, 0.0);
    velI_ = std::clamp(gravityMv_, -static_cast<double>(config::LIFT_FINAL_MAX_MV),
                       static_cast<double>(config::LIFT_FINAL_MAX_MV));
}

void Lift::enterSeat(std::uint32_t now, bool shortSeat) {
    phase_ = Phase::SEAT;
    phaseStart_ = now;
    stallStart_ = 0;
    descentRef_ = 0.0;
    velI_ = 0.0;
    gravityMv_ = 0.0;
    seatTempTick_ = 0;
    seatShort_ = shortSeat;
}

void Lift::enterPark(std::uint32_t now, double parkAt, bool timedOut) {
    phase_ = Phase::PARK;
    phaseStart_ = now;
    stallStart_ = 0;
    parkGoal_ = parkAt;
    holdGoal_ = parkAt;
    parkTimeout_ = timedOut;
    // Freeze the hold's last OUTPUT, not its integral, which can be stale and lets the arm sag.
    parkMv_ = std::clamp(lastOutput_, -static_cast<double>(config::LIFT_HOLD_MAX_MV),
                         static_cast<double>(config::LIFT_HOLD_MAX_MV));
    velI_ = 0.0;
    holdSettleSince_ = 0;
}

bool Lift::updatePark(std::uint32_t now, double position) {
    // Only a real drift, and not before LIFT_PARK_COOLDOWN_MS, so PARK and HOLD cannot ping-pong.
    if (std::fabs(position - parkGoal_) > config::LIFT_REENGAGE_DEG &&
        now - phaseStart_ >= static_cast<std::uint32_t>(config::LIFT_PARK_COOLDOWN_MS)) {
        enterHold(now, parkGoal_);
        return false;
    }
    motors_.move_voltage(static_cast<int>(parkMv_));
    lastOutput_ = parkMv_;
    return true;
}

bool Lift::stalled(std::uint32_t now, double position) {
    if (stallStart_ == 0 || std::fabs(position - stallStartPos_) >= config::LIFT_STALL_DEG) {
        stallStart_ = now;
        stallStartPos_ = position;
        return false;
    }
    return now - stallStart_ >= static_cast<std::uint32_t>(config::LIFT_STALL_MS);
}

double Lift::runVelocityLoop(double vRef, double dt, double upMaxMv, double downMaxMv) {
    const double err = vRef - velocity_;
    double out = gains().velKp * err + velI_;
    if (out > upMaxMv) out = upMaxMv;
    else if (out < -downMaxMv) out = -downMaxMv;
    else velI_ = std::clamp(velI_ + gains().velKi * err * dt, -downMaxMv, upMaxMv);  // unsaturated only
    motors_.move_voltage(static_cast<int>(out));
    lastOutput_ = out;
    return out;
}

void Lift::runHold(std::uint32_t now, double dt, double position) {
    const double band = holdDeadband();
    const double err = holdGoal_ - position;
    const bool inBand = std::fabs(err) <= band;
    double p = 0.0;
    if (err > band) p = gains().holdKp * (err - band);
    else if (err < -band) p = gains().holdKp * (err + band);
    // KD on the smoothed speed: on the raw one it turned encoder noise into jitter (bounce).
    double out = p - gains().holdKd * holdVelocity_ + gravityMv_;
    const double sat = config::LIFT_HOLD_MAX_MV;
    if (out > sat) out = sat;
    else if (out < -sat) out = -sat;
    // Learn gravity inside the band too, or a move that arrives inside it teaches PARK nothing.
    else gravityMv_ = std::clamp(gravityMv_ + gains().holdKi * err * dt, -sat, sat);
    motors_.move_voltage(static_cast<int>(out));
    lastOutput_ = out;

    if (inBand && std::fabs(velocity_) <= config::LIFT_STOPPED_DEG_PER_S) {
        if (holdSettleSince_ == 0) holdSettleSince_ = now;
    } else {
        holdSettleSince_ = 0;
    }
    const bool confirmed = holdSettleSince_ != 0 &&
                           now - holdSettleSince_ >= static_cast<std::uint32_t>(config::LIFT_PARK_CONFIRM_MS);
    const bool heldLongEnough = now - phaseStart_ >= static_cast<std::uint32_t>(config::LIFT_SETTLE_TIMEOUT_MS);
    if (confirmed || heldLongEnough) enterPark(now, holdGoal_, false);
}

void Lift::updateDescent(std::uint32_t now, double dt, double position) {
    // Phase transitions first, so the output below always matches the phase.
    if (phase_ == Phase::SEAT && position > config::LIFT_FINAL_START_DEG + config::LIFT_SEAT_UNSEAT_DEG) {
        enterDescend(now, position, descentTopPct_, descentMidPct_);
    }
    if ((phase_ == Phase::DESCEND || phase_ == Phase::FINAL) && position > descentStart_ + config::LIFT_FAULT_DEG) {
        // Commanded down but climbing: a reversed motor or sensor.
        faulted_ = true;
        motors_.brake();
        lastOutput_ = 0.0;
        return;
    }
    if (phase_ == Phase::DESCEND) {
        if (position <= config::LIFT_FINAL_START_DEG) {
            enterFinal(now);
        } else if (stalled(now, position)) {
            blocked_ = true;
            enterHold(now, position);  // hold where it stopped, never push into the jam
        }
    } else if (phase_ == Phase::FINAL) {
        // LIFT_FINAL_FORCE_MS is a MINIMUM: it cannot seat before that however settled it looks.
        // LIFT_FINAL_MAX_MS is the backstop, shown as SEAT(short).
        const bool forcedLongEnough = now - phaseStart_ >= static_cast<std::uint32_t>(config::LIFT_FINAL_FORCE_MS);
        const bool atZero = std::fabs(position - preset::DOWN) <= config::LIFT_SEAT_ZERO_DEG;
        if (atZero && std::fabs(velocity_) <= config::LIFT_FINAL_STEADY_DEG_PER_S) {
            if (finalSteadySince_ == 0) finalSteadySince_ = now;
        } else {
            finalSteadySince_ = 0;
        }
        const bool steadyAtZero =
            finalSteadySince_ != 0 && now - finalSteadySince_ >= static_cast<std::uint32_t>(config::LIFT_FINAL_STEADY_MS);
        const bool capped = now - phaseStart_ >= static_cast<std::uint32_t>(config::LIFT_FINAL_MAX_MS);
        if (capped || (forcedLongEnough && steadyAtZero)) enterSeat(now, !atZero);
    }

    if (phase_ == Phase::SEAT) {
        // Constant downward pressure, not a position hold; only temperature can stop it.
        if (++seatTempTick_ >= 50) {
            seatTempTick_ = 0;
            seatHot_ = getTemperature() >= config::LIFT_SEAT_TEMP_LIMIT_C;
        }
        if (seatHot_) {
            motors_.brake();
            lastOutput_ = 0.0;
        } else {
            motors_.move_voltage(static_cast<int>(config::LIFT_DOWN_PUSH_MV));
            lastOutput_ = config::LIFT_DOWN_PUSH_MV;
        }
        return;
    }
    if (phase_ == Phase::HOLD) {  // the descent was BLOCKED above
        runHold(now, dt, position);
        return;
    }
    if (phase_ == Phase::PARK) {
        if (updatePark(now, position)) return;
        runHold(now, dt, position);
        return;
    }
    if (phase_ == Phase::FINAL) {
        const double maxStep = config::LIFT_DESCENT_RAMP_DEG_PER_S2 * dt;
        descentRef_ += std::clamp(config::LIFT_FINAL_DEG_PER_S - descentRef_, -maxStep, maxStep);
        runVelocityLoop(-descentRef_, dt, config::LIFT_VEL_MAX_MV, config::LIFT_FINAL_MAX_MV);
        return;
    }
    const double want = descentSpeed(position);
    const double maxStep =
        (descentFast_ ? config::LIFT_FAST_DESCENT_RAMP_DEG_PER_S2 : config::LIFT_DESCENT_RAMP_DEG_PER_S2) * dt;
    descentRef_ += std::clamp(want - descentRef_, -maxStep, maxStep);
    runVelocityLoop(-descentRef_, dt, config::LIFT_VEL_MAX_MV, config::LIFT_VEL_MAX_MV);
}

void Lift::update() {
    const std::uint32_t now = pros::millis();
    double dt = lastUpdate_ == 0 ? 0.01 : (now - lastUpdate_) / 1000.0;
    if (dt < 0.001) dt = 0.001;
    lastUpdate_ = now;
    const double position = getPosition();

    // A stale position must not drive a loop, so a dead sensor becomes the lift's ordinary FAULT.
    if (sensorBad_) {
        if (active_) cancel();
        faulted_ = true;
        motors_.brake();
        lastOutput_ = 0.0;
        return;
    }

    if (!havePrevPosition_) {
        prevPosition_ = position;
        havePrevPosition_ = true;
    }
    velocity_ += config::LIFT_VEL_FILTER * ((position - prevPosition_) / dt - velocity_);
    holdVelocity_ += config::LIFT_HOLD_D_FILTER * (velocity_ - holdVelocity_);
    prevPosition_ = position;

    // Manual preempts all: it cancels the target, and releasing it resumes nothing.
    if (isManual()) {
        if (!wasManual_) commandSeq_.fetch_add(1);
        if (active_) cancel();
        heldDir_ = 0;
        wasManual_ = true;
        const double mv = manualPower_ * config::LIFT_MAX_MV;
        motors_.move_voltage(static_cast<int>(mv));
        lastOutput_ = mv;
        return;
    }
    if (wasManual_) {
        wasManual_ = false;
        faulted_ = false;
    }

    // L1 / R1: a steady move on the velocity loop, which learns the arm's weight as it goes. It takes
    // over from any target (a grab's bump, a score's descent); letting go holds right there.
    const int want = heldRequest_.load();
    const int moving = heldDir_.load();
    if (want != 0 && want != moving) {  // starting, or switching direction
        commandSeq_.fetch_add(1);
        heldDir_ = want;
        active_ = true;
        descent_ = false;
        precise_ = false;
        faulted_ = false;
        blocked_ = false;
        phase_ = Phase::BRAKE;
        phaseStart_ = now;
        stallStart_ = 0;
        l1FullPower_ = false;
        const double kv = config::LIFT_MAX_MV / config::LIFT_FREE_SPEED_DEG_PER_S;  // mV per deg/s
        velI_ = std::clamp(gravityMv_ + kv * velocity_, -static_cast<double>(config::LIFT_VEL_MAX_MV),
                           static_cast<double>(config::LIFT_VEL_MAX_MV));
    } else if (want == 0 && moving != 0) {
        heldDir_ = 0;  // let go: hold right here
        goal_ = position;
        enterHold(now, position);
    }
    if (heldDir_.load() != 0) {
        const bool up = heldDir_.load() > 0;
        const bool atEnd = up ? position >= preset::MAX : position <= preset::DOWN + config::R1_BOTTOM_STOP_DEG;
        if (!atEnd && !blocked_) {
            goal_ = position;
            if (stalled(now, position)) {
                blocked_ = true;  // jammed: stop pushing until L1 / R1 is let go
                enterHold(now, position);
            } else if (up && preset::MAX - position > config::L1_TOP_EASE_DEG) {
                // L1: straight voltage, not a speed target the loop might hold below full power.
                const double mv = config::LIFT_MAX_MV * config::L1_UP_POWER_PCT / 100.0;
                motors_.move_voltage(static_cast<int>(mv));
                lastOutput_ = mv;
                velI_ = mv;  // as a velocity loop pinned at this voltage: the release hold reads gravity from it
                l1FullPower_ = true;
                return;
            } else {
                const double kv = config::LIFT_MAX_MV / config::LIFT_FREE_SPEED_DEG_PER_S;  // mV per deg/s
                if (up && l1FullPower_) {
                    // The last L1_TOP_EASE_DEG: hand over to the velocity loop the way a preset move's
                    // brake does, and ease into MAX on its braking curve instead of hitting it.
                    l1FullPower_ = false;
                    velI_ = std::clamp(gravityMv_ + kv * velocity_, -static_cast<double>(config::LIFT_VEL_MAX_MV),
                                       static_cast<double>(config::LIFT_VEL_MAX_MV));
                }
                // R1 (and L1's last degrees) ease in over the last degrees on the same braking curve as a
                // preset move, so the arm reaches the end gently; R1 stops short of pressing on the bottom.
                const double vRef =
                    up ? speedProfile(preset::MAX - position, 1.0)
                       : -std::min(config::LIFT_FREE_SPEED_DEG_PER_S * config::R1_DOWN_SPEED_PCT / 100.0,
                                   speedProfile(position - preset::DOWN, -1.0));
                runVelocityLoop(vRef, dt, config::LIFT_VEL_MAX_MV, config::LIFT_VEL_MAX_MV);
                return;
            }
        }
        if (atEnd && phase_ != Phase::HOLD && phase_ != Phase::PARK) {
            const double at = up ? preset::MAX : position;
            goal_ = at;
            enterHold(now, at);
        }
        if (phase_ == Phase::PARK && updatePark(now, position)) return;
        runHold(now, dt, position);
        return;
    }

    if (!active_ || faulted_) {
        // No target, or a fault: the firmware's own position hold, so an arm that is up cannot fall.
        motors_.brake();
        lastOutput_ = 0.0;
        return;
    }

    if (descent_) {
        updateDescent(now, dt, position);
        return;
    }

    const double gap = goal_ - position;
    const double dist = std::fabs(gap);
    const double dir = gap >= 0.0 ? 1.0 : -1.0;
    const double vMag = speedProfile(dist, dir);
    const double vRef = dir * vMag;

    if (phase_ == Phase::PARK && updatePark(now, position)) return;

    if (phase_ != Phase::HOLD) {
        if (now - moveStart_ >= static_cast<std::uint32_t>(config::LIFT_MOVE_TIMEOUT_MS)) {
            enterHold(now, position);
            enterPark(now, position, true);
            motors_.move_voltage(static_cast<int>(parkMv_));
            lastOutput_ = parkMv_;
            return;
        }

        // Arrival LATCHES into HOLD: the only one-way door in a move.
        const bool arrived = dist <= arrivalTolerance() && std::fabs(velocity_) <= config::LIFT_STOPPED_DEG_PER_S;
        const bool timedOut = phase_ == Phase::APPROACH &&
                              now - phaseStart_ >= static_cast<std::uint32_t>(config::LIFT_APPROACH_TIMEOUT_MS);
        if (arrived || timedOut) {
            enterHold(now, goal_);
        } else {
            // Runaway guard: a gap that GROWS by LIFT_FAULT_DEG means a reversed sensor or motor.
            minDist_ = std::min(minDist_, dist);
            if (dist - minDist_ > config::LIFT_FAULT_DEG) {
                faulted_ = true;
                motors_.brake();
                lastOutput_ = 0.0;
                return;
            }

            // Re-chosen every tick from (distance, speed); the previous phase only adds hysteresis.
            const Phase was = phase_;
            const double vAlong = velocity_ * dir;  // + = already heading toward the goal
            const bool reversing = vAlong < -config::LIFT_DRIVE_RESUME_DEG_PER_S;
            if (dist <= config::LIFT_APPROACH_ZONE_DEG || reversing) {
                phase_ = dist <= config::LIFT_APPROACH_ZONE_DEG ? Phase::APPROACH : Phase::BRAKE;
            } else if (was == Phase::DRIVE) {
                phase_ = vAlong >= vMag ? Phase::BRAKE : Phase::DRIVE;
            } else {
                phase_ = vAlong < vMag - config::LIFT_DRIVE_RESUME_DEG_PER_S ? Phase::DRIVE : Phase::BRAKE;
            }
            if (phase_ != was) {
                phaseStart_ = now;
                stallStart_ = 0;
                // DRIVE -> BRAKE is the one handover that needs the velocity loop primed.
                if (phase_ == Phase::BRAKE && was == Phase::DRIVE) enterBrake(now);
            }

            // Only ticks that really want motion count: below 5 deg/s, slow progress is the plan.
            const bool watchStall = phase_ == Phase::DRIVE || vMag >= 5.0;
            if (!watchStall) {
                stallStart_ = 0;
            } else if (stalled(now, position)) {
                blocked_ = true;
                enterHold(now, position);
            }

            if (phase_ == Phase::DRIVE && !blocked_) {
                const double mv = dir * config::LIFT_MAX_MV;
                motors_.move_voltage(static_cast<int>(mv));
                lastOutput_ = mv;
                return;
            }
            if (!blocked_) {
                runVelocityLoop(vRef, dt, config::LIFT_VEL_MAX_MV, config::LIFT_VEL_MAX_MV);
                return;
            }
        }
    }

    runHold(now, dt, position);
}

void Lift::snapshotForLog(std::uint32_t now, double position) {
    if (!tuningLog_.load()) return;
    // A move or hold in progress, and the first half second after it parks (to see it settle).
    const bool show = active_ && !faulted_ && phase_ != Phase::SEAT &&
                      (phase_ != Phase::PARK || now - phaseStart_ < 500);
    logTarget_.store(static_cast<float>(goal_));
    logPos_.store(static_cast<float>(position));
    logVel_.store(static_cast<float>(velocity_));
    logOut_.store(static_cast<float>(lastOutput_));
    logNow_.store(now);
    logPhase_.store(show ? static_cast<int>(phase_) : -1);
}

void Lift::printLog() {
    static constexpr const char* kPhase[] = {"DRIVE", "BRAKE", "APPROACH", "HOLD", "PARK", "DESCEND", "FINAL", "SEAT"};
    std::uint32_t lastPrint = 0;
    std::uint32_t start = 0;  // t counts from the start of each logged stretch
    while (true) {
        pros::delay(config::LIFT_LOG_EVERY_MS);
        const int phase = logPhase_.load();
        if (!tuningLog_.load() || phase < 0 || phase > 7) continue;
        const std::uint32_t now = logNow_.load();
        if (lastPrint == 0 || now - lastPrint > 200) {  // a new stretch: header, and t starts again at 0
            start = now;
            std::printf("LIFT,t_ms,target,pos,vel,out_mv,phase\n");
        }
        lastPrint = now;
        std::printf("LIFT,%lu,%.1f,%.1f,%.1f,%.0f,%s\n", static_cast<unsigned long>(now - start),
                    static_cast<double>(logTarget_.load()), static_cast<double>(logPos_.load()),
                    static_cast<double>(logVel_.load()), static_cast<double>(logOut_.load()), kPhase[phase]);
    }
}

void Lift::startTask() {
    if (task_) return;
    task_ = std::make_unique<pros::Task>([this] {
        while (true) {
            update();
            snapshotForLog(pros::millis(), lastGoodPosition_);  // copies only; printing is the log task's
            pros::delay(10);
        }
    });
    // Low priority: if the terminal is slow, only the log waits.
    logTask_ = std::make_unique<pros::Task>([this] { printLog(); }, TASK_PRIORITY_MIN + 1,
                                            TASK_STACK_DEPTH_DEFAULT, "Lift log");
}

}  // namespace subsystems
