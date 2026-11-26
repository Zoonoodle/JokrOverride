#pragma once
/**
 * Lift -- position control for the lift. Positions are LIFT-ARM degrees, positive up, 0 where the arm
 * rests at power-on (its bottom stop): initialize() calls zero() once. With no rotation sensor
 * (ports::LIFT_ROTATION == 0) the position is the motor encoders divided by config::LIFT_GEAR_RATIO.
 * With a sensor, it is read with get_position() (multi-turn) divided by config::LIFT_ROTATION_RATIO.
 * update() is the only code that writes the lift motors; manual power is a mode inside it.
 */

#include "config.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"

#include <atomic>
#include <cstdint>
#include <memory>

namespace subsystems {

class Lift {
  public:
    enum class Phase { DRIVE, BRAKE, APPROACH, HOLD, PARK, DESCEND, FINAL, SEAT };

    struct Gains {
        float holdKp, holdKi, holdKd;
        float velKp, velKi;
    };
    static Gains& gains();

    Lift();

    /** Call once at power-on, before zero() and startTask(). Commands no motion. */
    void initState();
    void startTask();

    /** Sets the current position to 0. Call once from initialize(), with the arm resting at the bottom. */
    void zero();

    /** Never blocks; clamped to DOWN..MAX. A non-precise goal at or below
     *  config::LIFT_BOTTOM_GOAL_DEG is a trip to the bottom that ends SEATED. */
    void setTarget(double degrees, bool precise = false);
    /** waitUntilSettled BLOCKS the caller, never the lift task. timeoutMs = 0 waits forever. */
    void moveTo(double degrees, int timeoutMs = config::LIFT_DEFAULT_TIMEOUT_MS, bool waitUntilSettled = false);
    /** To the bottom on the faster descent bands. Never blocks. speedScale (0.1..1) scales those two bands'
     *  speeds (the auton score passes config::AUTON_SCORE_LIFT_SPEED); the slow zone, FINAL and SEAT are
     *  unchanged, so it lands and seats the same way. */
    void descendFast(double speedScale = 1.0);
    /** L1 / R1: pass +1 (up) or -1 (down) every loop while held, 0 when neither, over any target. Up is
     *  straight config::L1_UP_POWER_PCT voltage, easing into MAX over the last config::L1_TOP_EASE_DEG; down
     *  is a steady config::R1_DOWN_SPEED_PCT on the velocity loop that eases in and stops
     *  config::R1_BOTTOM_STOP_DEG above 0 without pressing. Letting go holds there. */
    void moveHeld(int direction);
    /** True while L1 / R1 is asking for, or doing, a held move. */
    bool driverMoving() const { return heldRequest_.load() != 0 || heldDir_.load() != 0; }
    /** Goes up by one on every new lift command, so a delayed command can tell it was overtaken. */
    std::uint32_t commandSeq() const { return commandSeq_.load(); }
    /** Brake-holds where the lift is; no earlier target resumes. */
    void cancel();

    /** -1..1 of LIFT_MAX_MV. Non-zero cancels any target; 0 brake-holds right there. */
    void driverPower(double input);
    bool isManual() const;

    double getTarget() const { return goal_; }
    bool hasActiveTarget() const { return active_; }
    Phase getPhase() const { return phase_; }
    const char* phaseName() const;

    double getPosition() const;
    double getVelocity() const { return velocity_; }
    /** The voltage update() last sent, mV, negative = down. */
    double getOutputMv() const { return lastOutput_; }
    double getTemperature() const;

    /** Holding a height, or seated on the stop, which is what arrival at DOWN means. */
    bool isSettled() const {
        return active_ && !blocked_ &&
               (phase_ == Phase::HOLD || phase_ == Phase::SEAT || phase_ == Phase::PARK);
    }
    bool isSeated() const { return phase_ == Phase::SEAT; }
    /** The last target could not be reached (stalled); the lift holds where it stopped. */
    bool isBlocked() const { return blocked_; }
    bool isFaulted() const { return faulted_; }
    /** Latched: a power cycle is needed to clear it. */
    bool isSensorBad() const { return sensorBad_; }

    /** The ONLY function allowed to write the lift motors. Called every 10 ms by the lift task. */
    void update();

    /** Tuning log on/off (config::LIFT_TUNING_LOG at power-on): "LIFT,t,target,pos,vel,out,phase" lines
     *  on the PROS terminal while the lift moves to or holds a target. */
    void setTuningLog(bool on) { tuningLog_.store(on); }
    bool tuningLog() const { return tuningLog_.load(); }

  private:
    /** Lift task, every tick: copies what the log prints into the snapshot below (never prints). */
    void snapshotForLog(std::uint32_t now, double position);
    /** Log task: prints the snapshot every config::LIFT_LOG_EVERY_MS while the log is on. */
    void printLog();
    double getMotorPosition() const;
    double getSensorPosition() const;

    void enterDrive(std::uint32_t now, double position);
    void enterBrake(std::uint32_t now);
    void enterHold(std::uint32_t now, double holdAt);
    void enterDescend(std::uint32_t now, double position, double topPct, double midPct);
    void enterFinal(std::uint32_t now);
    void enterSeat(std::uint32_t now, bool shortSeat = false);
    void enterPark(std::uint32_t now, double parkAt, bool timedOut);
    bool updatePark(std::uint32_t now, double position);
    void updateDescent(std::uint32_t now, double dt, double position);
    bool stalled(std::uint32_t now, double position);
    double speedProfile(double dist, double dir) const;
    double runVelocityLoop(double vRef, double dt, double upMaxMv, double downMaxMv);
    void runHold(std::uint32_t now, double dt, double position);
    double descentSpeed(double position) const;
    double arrivalTolerance() const;
    double holdDeadband() const;

    pros::MotorGroup motors_;
    std::unique_ptr<pros::Rotation> rotation_;  // null when no rotation sensor is fitted

    double velocity_ = 0.0;  // arm deg/s, + = up
    double holdVelocity_ = 0.0;  // velocity_ smoothed by config::LIFT_HOLD_D_FILTER, for the hold's KD
    double prevPosition_ = 0.0;
    bool havePrevPosition_ = false;
    std::uint32_t lastUpdate_ = 0;

    bool active_ = false;
    double goal_ = 0.0;
    bool precise_ = false;
    bool descent_ = false;
    bool descentFast_ = false;
    bool fastRequest_ = false;
    double fastScale_ = 1.0;  // descendFast()'s speedScale, read with fastRequest_
    Phase phase_ = Phase::HOLD;
    std::uint32_t phaseStart_ = 0;
    std::uint32_t moveStart_ = 0;
    double minDist_ = 0.0;
    double velI_ = 0.0;
    double holdGoal_ = 0.0;
    double gravityMv_ = 0.0;

    double descentTopPct_ = 0.0;
    double descentMidPct_ = 0.0;
    double descentMidDeg_ = 0.0;
    double descentStart_ = 0.0;
    double descentRef_ = 0.0;
    bool seatHot_ = false;
    int seatTempTick_ = 0;
    bool seatShort_ = false;
    std::uint32_t finalSteadySince_ = 0;

    double parkMv_ = 0.0;
    double parkGoal_ = 0.0;
    bool parkTimeout_ = false;
    std::uint32_t holdSettleSince_ = 0;

    double manualPower_ = 0.0;
    bool wasManual_ = false;
    std::atomic<int> heldRequest_{0};  // moveHeld()'s last direction
    std::atomic<int> heldDir_{0};      // the held move update() is running: +1 up, -1 down, 0 none
    bool l1FullPower_ = false;         // L1 is on straight voltage (not yet in the ease below MAX)
    std::atomic<std::uint32_t> commandSeq_{0};

    double lastOutput_ = 0.0;

    bool blocked_ = false;
    std::uint32_t stallStart_ = 0;
    double stallStartPos_ = 0.0;

    bool faulted_ = false;
    mutable double lastGoodPosition_ = 0.0;
    mutable bool sensorBad_ = false;  // PROS_ERR seen; mutable because the read path is const

    std::atomic<bool> tuningLog_{config::LIFT_TUNING_LOG};
    // The log's snapshot, written by the lift task, read by the log task. logPhase_ -1 = nothing to log.
    std::atomic<std::uint32_t> logNow_{0};
    std::atomic<float> logTarget_{0.0f};
    std::atomic<float> logPos_{0.0f};
    std::atomic<float> logVel_{0.0f};
    std::atomic<float> logOut_{0.0f};
    std::atomic<int> logPhase_{-1};

    std::unique_ptr<pros::Task> task_;
    std::unique_ptr<pros::Task> logTask_;
};

}  // namespace subsystems
