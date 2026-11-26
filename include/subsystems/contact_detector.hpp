#pragma once
// ContactDetector -- has the pin landed on the stack yet? Pure: no PROS, no clock, fed one tick
// at a time. Robot #1's L2 detector, unchanged; on Robot #2 scoring.cpp feeds it during a score so the
// claw lets go when the pin lands (config::SCORE_CONTACT_*).
// Every signal is measured against a LEARNED baseline of what the arm was just doing, never
// against the nominal commanded speed: gravity resists much of this six-bar's descent, so the arm
// often cannot reach nominal speed at all.
// AGREEMENT: two of LAG/EFFORT/SPEED must be over threshold on the SAME tick -- gravity torque can
// move one signal transiently, while a real landing moves all three. STALL needs no baseline and
// is exempt.

#include <algorithm>
#include <cmath>

namespace subsystems {

class ContactDetector {
  public:
    enum class Trigger { NONE, STALL, LAG, EFFORT, SPEED };

    struct Config {
        double settleMs;
        double ignoreMs;
        double confirmMs;
        double baselineTauMs;
        double outputTauMs;
        double lagDeg;
        double lagLeakMs;
        double effortMv;
        double speedFrac;
        double freezeFrac;
        double stallDegPerS;
        double armTravelDeg;
        double noStartMs;
    };

    void reset() {
        elapsedMs_ = 0.0;
        traveled_ = 0.0;
        armed_ = false;
        baseSpeed_ = 0.0;
        baseMv_ = 0.0;
        outFilt_ = 0.0;
        haveOut_ = false;
        lag_ = 0.0;
        effort_ = 0.0;
        ratio_ = 1.0;
        candidate_ = false;
        candidateMs_ = 0.0;
        pending_ = Trigger::NONE;
        fired_ = Trigger::NONE;
    }

    /** One tick. dt in seconds; measured = UNSIGNED descent speed in deg/s, + = going down (pass
     *  max(-velocity, 0)); outMv = the voltage actually sent, SIGNED, negative = pushing down.
     *  Once something has fired it keeps returning it. */
    Trigger step(double dt, double measured, double outMv, const Config& cfg) {
        if (fired_ != Trigger::NONE) return fired_;
        if (dt <= 0.0) dt = 0.01;
        const double ms = dt * 1000.0;
        elapsedMs_ += ms;
        traveled_ += measured * dt;

        if (!haveOut_) {
            outFilt_ = outMv;
            haveOut_ = true;
        } else {
            outFilt_ += std::min(1.0, ms / std::max(cfg.outputTauMs, 1.0)) * (outMv - outFilt_);
        }

        Trigger which = Trigger::NONE;
        if (measured < cfg.stallDegPerS) which = Trigger::STALL;

        if (!armed_) {
            if (elapsedMs_ >= cfg.settleMs && measured >= cfg.stallDegPerS && traveled_ >= cfg.armTravelDeg) {
                armed_ = true;
                baseSpeed_ = measured;
                baseMv_ = outFilt_;
                lag_ = 0.0;
            }
        } else {
            lag_ += (baseSpeed_ - measured) * dt - lag_ * (ms / std::max(cfg.lagLeakMs, 1.0));
            if (lag_ < 0.0) lag_ = 0.0;
            // outFilt_ is signed with down negative, so a harder downward push makes this grow.
            effort_ = baseMv_ - outFilt_;
            ratio_ = baseSpeed_ > 1.0 ? measured / baseSpeed_ : 1.0;

            const bool lagOver = lag_ >= cfg.lagDeg;
            const bool effOver = effort_ >= cfg.effortMv;
            const bool spdOver = ratio_ < cfg.speedFrac;
            const int agree = (lagOver ? 1 : 0) + (effOver ? 1 : 0) + (spdOver ? 1 : 0);
            if (which == Trigger::NONE && agree >= 2) {
                which = lagOver ? Trigger::LAG : (effOver ? Trigger::EFFORT : Trigger::SPEED);
            }

            // Learn only while nothing looks wrong: a baseline chasing a gentle landing masks it.
            if (which == Trigger::NONE && measured >= cfg.freezeFrac * baseSpeed_) {
                const double a = std::min(1.0, ms / std::max(cfg.baselineTauMs, 1.0));
                baseSpeed_ += a * (measured - baseSpeed_);
                baseMv_ += a * (outFilt_ - baseMv_);
            }
        }

        if (which != Trigger::NONE) {
            if (!candidate_) {
                candidate_ = true;
                candidateMs_ = 0.0;
                pending_ = which;
            } else {
                candidateMs_ += ms;
            }
            const double neededMs = (pending_ == Trigger::STALL && !armed_) ? cfg.noStartMs : cfg.confirmMs;
            if (elapsedMs_ >= cfg.ignoreMs && candidateMs_ >= neededMs) {
                fired_ = pending_;
                return fired_;
            }
        } else {
            candidate_ = false;
            candidateMs_ = 0.0;
            pending_ = Trigger::NONE;
        }
        return Trigger::NONE;
    }

    bool hasFired() const { return fired_ != Trigger::NONE; }
    Trigger firedTrigger() const { return fired_; }
    bool isCandidate() const { return candidate_; }
    bool isArmed() const { return armed_; }

    double lagDeg() const { return lag_; }
    double effortMv() const { return effort_; }
    double speedRatio() const { return ratio_; }
    double baselineSpeed() const { return baseSpeed_; }

    static int triggerCode(Trigger t) {
        switch (t) {
            case Trigger::NONE: return 0;
            case Trigger::STALL: return 1;
            case Trigger::LAG: return 2;
            case Trigger::EFFORT: return 3;
            case Trigger::SPEED: return 4;
        }
        return 0;
    }
    static const char* triggerName(Trigger t) {
        switch (t) {
            case Trigger::NONE: return "";
            case Trigger::STALL: return "stall";
            case Trigger::LAG: return "lag";
            case Trigger::EFFORT: return "eff";
            case Trigger::SPEED: return "spd";
        }
        return "";
    }

  private:
    double elapsedMs_ = 0.0;
    double traveled_ = 0.0;
    bool armed_ = false;
    double baseSpeed_ = 0.0;
    double baseMv_ = 0.0;
    double outFilt_ = 0.0;
    bool haveOut_ = false;
    double lag_ = 0.0;
    double effort_ = 0.0;
    double ratio_ = 1.0;
    bool candidate_ = false;
    double candidateMs_ = 0.0;
    Trigger pending_ = Trigger::NONE;
    Trigger fired_ = Trigger::NONE;
};

}  // namespace subsystems
