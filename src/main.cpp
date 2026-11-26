#include "main.h"

#include "auton.hpp"
#include "autons.hpp"
#include "config.hpp"
#include "robot.hpp"
#include "scoring.hpp"
#include "screen.hpp"

#include <cstdint>

using namespace robot;

// Button map:
//   Left stick Y / right stick X   arcade drive
//   L1 (hold)                      lift up at full power (L1_UP_POWER_PCT); let go and it holds. Always works
//   R1 (hold)                      lift down at a steady R1_DOWN_SPEED_PCT; stops just above 0; let go
//                                  and it holds. Always works. Neither L1 nor R1 touches the claw, except:
//   R1 (press) at the bottom,      switch the empty-claw mode: READY (clamp shut + roller in) <-> OPEN
//     empty claw                   (clamp driven open at OPEN_MODE_CLAMP_PCT, roller off). A score goes
//                                  back to it. No lift move
//   L2                             clamp OPEN: GRAB (clamp + roller in; the lift does not move).
//                                  Clamp SHUT (a pin held, or READY, which autograbs): SCORE, tap 1 --
//                                  down holding the pin, stops on the stack. Tap 2 -- claw opens, arm to 0,
//                                  then the R1 mode
//   D-pad DOWN (hold)              lift down at R1's steady speed, always (no claw-mode switch); let go
//                                  and it holds
//   R2 (hold)                      side toggle motor on
//   X (hold) / Y (hold)            lift up / down, raw power; let go and it holds
//   B                              lift to the bottom
//   A                              lift tuning log on/off (PROS terminal); one long rumble = on, two = off
// L1, R1, D-pad down, X and Y take the lift from any grab or score (a score still holding keeps the pin).
// B waits while a grab or score owns the lift; L2 waits only while one is running (its second tap never
// waits). Free: D-pad up/left/right.

void initialize() {
    screen::start();
    master.rumble(".");

    // The arm rests on its bottom stop at power-on, so that is 0. Nothing moves.
    lift.initState();
    // lift.zero();
    lift.startTask();
    claw.startTask();
    scoring::startTask();
    sideToggle.set_brake_mode(pros::v5::MotorBrake::coast);

    // Background task: driver control must never wait on the IMU.
    static pros::Task calibrate([] {
        chassis.calibrate();
        screen::calibrated = true;
    });
}

void disabled() {
    scoring::clearRequest();
    lift.moveHeld(0);
    sideToggle.brake();
    // The claw keeps its mode: motors are off while disabled, and a held pin stays held when enabled.
    // Averaging while disabled gives startPose() a settled reading for free.
    while (pros::competition::is_disabled()) {
        auton::startAlignSample();
        pros::delay(20);
    }
}

void competition_initialize() {

    auton::grab();
}

void autonomous() {
    // A drive move needs a heading, so wait -- bounded, so an unplugged IMU costs seconds, not the match.
    const std::uint32_t calibrateStart = pros::millis();
    while (!screen::calibrated &&
           pros::millis() - calibrateStart < static_cast<std::uint32_t>(config::AUTON_CALIBRATE_TIMEOUT_MS)) {
        pros::delay(10);
    }
// leftDrive.move(80);
// rightDrive.move(80);
// pros::delay(1000);
// leftDrive.move(-80);
// rightDrive.move(-80);
// pros::delay(1000);
// leftDrive.move(0);

    // chassis.moveToPoint(0, 24, 2000);
    // chassis.waitUntilDone();
    // chassis.moveToPoint(0,0,2000, {.forwards = false}); // reset the IMU's heading to 0, so the field is 0/90/180/270
    autons::run();
// auton::liftTo(1);
//    auton::moveF(500, 1200, 80);
}

void opcontrol() {

auton::liftTo(0);

        // autons::run();
    // chassis.cancelAllMotions();

    bool manualLift = false;
    bool toggleOn = false;
    bool r1Switched = false;  // this R1 press switched the claw mode, so holding it does not lower

    while (true) {
        chassis.arcade(master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                       master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));

        const bool l1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
        const bool r1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        const bool x = master.get_digital(pros::E_CONTROLLER_DIGITAL_X);
        const bool y = master.get_digital(pros::E_CONTROLLER_DIGITAL_Y);
        const bool r2 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        const bool down = master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
        const bool bNew = master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B);
        const bool l2New = master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2);

        // Lift, manual: X/Y while held, and they take over from anything else. Letting go holds once.
        if (x || y) {
            lift.driverPower(x ? config::LIFT_MANUAL_UP_PCT / 100.0 : -config::LIFT_MANUAL_DOWN_PCT / 100.0);
            manualLift = true;
        } else if (manualLift) {
            lift.driverPower(0.0);
            manualLift = false;
        }
        
      
        // R1 PRESS at the bottom with an empty claw: switch the claw mode (no lift move). Holding R1 down to
        // the bottom never switches it: only a fresh press does.
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) r1Switched = scoring::pressR1();
        if (!r1) r1Switched = false;

        // L1 / R1 / D-pad down (hold): lift up / down, always, over any grab or score. L1 wins if both.
        lift.moveHeld(l1 ? 1 : ((r1 && !r1Switched) || down ? -1 : 0));

        // L2: empty claw = GRAB, holding = SCORE.
        if (l2New) scoring::pressL2();
        // B: lift to the bottom, unless a grab or score owns the lift.
        if (bNew && !x && !y && !l1 && !r1 && !down && !scoring::busy()) lift.descendFast();

        // A: the lift tuning log on/off.
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            lift.setTuningLog(!lift.tuningLog());
            master.rumble(lift.tuningLog() ? "-" : "..");
        }

        // R2: the side toggle motor runs while held.
        if (r2) {
            sideToggle.move_voltage(config::SIDE_TOGGLE_MV);
            toggleOn = true;
        } else if (toggleOn) {
            sideToggle.brake();
            toggleOn = false;
        }

        pros::delay(10);
    }
}
