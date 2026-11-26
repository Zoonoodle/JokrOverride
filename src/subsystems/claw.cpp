#include "subsystems/claw.hpp"

#include "config.hpp"
#include "ports.hpp"

#include <algorithm>
#include <cmath>

namespace subsystems {

// 5.5 W motors run a fixed 200 rpm output, so green is the matching gearset. PROS 4.2.2 drives them with
// the same -12000..12000 mV as an 11 W motor; the motor limits its own power.
Claw::Claw()
    : clamp_(ports::CLAW_CLAMP, pros::v5::MotorGears::green),
      roller_(ports::CLAW_ROLLER, pros::v5::MotorGears::green) {
    clamp_.set_brake_mode(pros::v5::MotorBrake::brake);
    roller_.set_brake_mode(pros::v5::MotorBrake::brake);
}

void Claw::set(Clamp clamp, Roller roller) {
    const std::uint32_t now = pros::millis();
    clampStart_.store(now);
    rollerStart_.store(now);
    cmd_.store(static_cast<int>(clamp) | (static_cast<int>(roller) << 8));
}

void Claw::setClamp(Clamp clamp) {
    clampStart_.store(pros::millis());
    int cmd = cmd_.load();
    while (!cmd_.compare_exchange_weak(cmd, (cmd & ~0xFF) | static_cast<int>(clamp))) {}
}

void Claw::setRoller(Roller roller) {
    rollerStart_.store(pros::millis());
    int cmd = cmd_.load();
    while (!cmd_.compare_exchange_weak(cmd, (cmd & 0xFF) | (static_cast<int>(roller) << 8))) {}
}

void Claw::hold() { set(Clamp::SHUT_STEP, Roller::IN_STEP); }
void Claw::release() { set(Clamp::OPEN, Roller::OFF); }
void Claw::extake() { set(Clamp::OPEN, Roller::OUT); }
void Claw::stop() { set(Clamp::OFF, Roller::OFF); }

void Claw::grabFull() { set(Clamp::SHUT_FULL, Roller::IN_FULL); }
void Claw::holdLight() { set(Clamp::SHUT_LIGHT, Roller::IN_LIGHT); }
void Claw::clampOpen() { setClamp(Clamp::OPEN); }
void Claw::clampClose() { setClamp(Clamp::SHUT_STEP); }  // the driver HOLD's clamp profile
void Claw::rollerIn() { setRoller(Roller::IN_FULL); }
void Claw::rollerOut() { setRoller(Roller::OUT); }
void Claw::readyClose() { setClamp(Clamp::SHUT_READY); }
void Claw::readyIntake() { setRoller(Roller::IN_READY); }
void Claw::openHold() { set(Clamp::OPEN_HOLD, Roller::OFF); }

bool Claw::holding() const {
    const Clamp clamp = clampOf(cmd_.load());
    return clamp == Clamp::SHUT_STEP || clamp == Clamp::SHUT_FULL || clamp == Clamp::SHUT_LIGHT;
}

bool Claw::clampClosed() const {
    const Clamp clamp = clampOf(cmd_.load());
    return clamp == Clamp::SHUT_STEP || clamp == Clamp::SHUT_FULL || clamp == Clamp::SHUT_LIGHT ||
           clamp == Clamp::SHUT_READY;
}

const char* Claw::modeName() const {
    const int cmd = cmd_.load();
    const Clamp clamp = clampOf(cmd);
    const Roller roller = rollerOf(cmd);
    if (clamp == Clamp::SHUT_STEP && roller == Roller::IN_STEP) return isHot() ? "HOLD(hot)" : "HOLD";
    if (clamp == Clamp::SHUT_LIGHT && roller == Roller::IN_LIGHT) return isHot() ? "HOLD(hot)" : "HOLD";
    if (clamp == Clamp::SHUT_FULL && roller == Roller::IN_FULL) return isHot() ? "GRAB(hot)" : "GRAB";
    if (clamp == Clamp::SHUT_READY) return isHot() ? "READY(hot)" : "READY";
    if (clamp == Clamp::OPEN_HOLD) return clampHot_.load() ? "OPEN(hot)" : "OPEN";
    // Otherwise: what the clamp is doing, then the roller. The driver's EMPTY, OPEN and EXTAKE are in here.
    static constexpr const char* kNames[3][3] = {
        // roller: off   in          out
        {"EMPTY", "IN", "OUT"},           // clamp off
        {"OPEN", "OPEN+IN", "EXTAKE"},    // clamp opening or open
        {"SHUT", "SHUT+IN", "SHUT+OUT"},  // clamp closing
    };
    const int c = clamp == Clamp::OFF ? 0 : clamp == Clamp::OPEN ? 1 : 2;
    const int r = roller == Roller::OFF ? 0 : roller == Roller::OUT ? 2 : 1;
    return kNames[c][r];
}

double Claw::rollerPowerW() const { return std::fabs(roller_.get_power()); }

namespace {
int pctToMv(double pct) { return static_cast<int>(config::CLAW_MV * pct / 100.0); }

void drive(pros::Motor& motor, int mv) {
    if (mv == 0) {
        motor.move_voltage(0);
        motor.brake();
    } else {
        motor.move_voltage(mv);
    }
}

enum class Power { STEP, FULL, LIGHT, READY_CLAMP, READY_ROLLER };

/** mV for a closing clamp or a pulling-in roller, t ms after its command. A hot motor drops to
 *  CLAW_HOT_HOLD_PCT, except in the first GRAB_FULL_MS of a STEP, FULL or READY command. */
int squeezeMv(Power power, std::uint32_t t, bool hot) {
    const bool start = t < static_cast<std::uint32_t>(config::GRAB_FULL_MS);
    switch (power) {
        case Power::STEP:
            if (start) return config::CLAW_MV;
            return pctToMv(hot ? config::CLAW_HOT_HOLD_PCT : config::GRAB_HOLD_PCT);
        case Power::FULL:
            if (start || !hot) return config::CLAW_MV;
            return pctToMv(config::CLAW_HOT_HOLD_PCT);
        case Power::LIGHT:
            return pctToMv(hot ? config::CLAW_HOT_HOLD_PCT : config::GRAB_HOLD_PCT);
        case Power::READY_CLAMP:
            if (start) return config::CLAW_MV;
            return pctToMv(hot ? config::CLAW_HOT_HOLD_PCT : config::READY_CLAMP_HOLD_PCT);
        case Power::READY_ROLLER:
            return pctToMv(hot && !start ? std::min(config::CLAW_HOT_HOLD_PCT, config::READY_ROLLER_PCT)
                                         : config::READY_ROLLER_PCT);
    }
    return 0;
}
}  // namespace

void Claw::startTask() {
    if (task_) return;
    task_ = std::make_unique<pros::Task>(
        [this] {
            int tempTick = 0;
            while (true) {
                if (++tempTick >= 50) {  // every 0.5 s
                    tempTick = 0;
                    clampHot_.store(clamp_.get_temperature() >= config::CLAW_TEMP_LIMIT_C);
                    rollerHot_.store(roller_.get_temperature() >= config::CLAW_TEMP_LIMIT_C);
                }
                const std::uint32_t now = pros::millis();
                const std::uint32_t tClamp = now - clampStart_.load();
                const std::uint32_t tRoller = now - rollerStart_.load();
                const int cmd = cmd_.load();
                const bool clampHot = clampHot_.load();
                const bool rollerHot = rollerHot_.load();
                int clampMv = 0;
                switch (clampOf(cmd)) {
                    case Clamp::OFF: clampMv = 0; break;
                    case Clamp::OPEN:
                        clampMv = tClamp < static_cast<std::uint32_t>(config::CLAMP_OPEN_MS) ? -config::CLAW_MV : 0;
                        break;
                    case Clamp::SHUT_STEP: clampMv = squeezeMv(Power::STEP, tClamp, clampHot); break;
                    case Clamp::SHUT_FULL: clampMv = squeezeMv(Power::FULL, tClamp, clampHot); break;
                    case Clamp::SHUT_LIGHT: clampMv = squeezeMv(Power::LIGHT, tClamp, clampHot); break;
                    case Clamp::SHUT_READY: clampMv = squeezeMv(Power::READY_CLAMP, tClamp, clampHot); break;
                    case Clamp::OPEN_HOLD:  // driver OPEN mode: keep driving open; the heat guard drops it
                        clampMv = -pctToMv(clampHot ? config::CLAW_HOT_HOLD_PCT : config::OPEN_MODE_CLAMP_PCT);
                        break;
                }
                int rollerMv = 0;
                switch (rollerOf(cmd)) {
                    case Roller::OFF: rollerMv = 0; break;
                    case Roller::IN_STEP: rollerMv = squeezeMv(Power::STEP, tRoller, rollerHot); break;
                    case Roller::IN_FULL: rollerMv = squeezeMv(Power::FULL, tRoller, rollerHot); break;
                    case Roller::IN_LIGHT: rollerMv = squeezeMv(Power::LIGHT, tRoller, rollerHot); break;
                    case Roller::OUT: rollerMv = -pctToMv(config::ROLLER_EXTAKE_PCT); break;
                    case Roller::IN_READY: rollerMv = squeezeMv(Power::READY_ROLLER, tRoller, rollerHot); break;
                }
                drive(clamp_, clampMv);
                drive(roller_, rollerMv);
                pros::delay(10);
            }
        },
        TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "Claw");
}

}  // namespace subsystems
