// Autonomous routes. Edit SELECTED below to pick which one runs.
// FOUR_PIN and SKILLS are the 11/5 RW routes, same coordinates and time limits, on LemLib.
// The claw and lift do what the driver's L2 does: auton::grabAndLift() where the 11/5 code started its
// claw motor on a new pin (7000 mV), auton::liftDown() + auton::score() where it scored, so the lift goes
// all the way to 0 and the 11/5 code's reset() after each score is gone. CHECK on the robot: grabAndLift()
// shuts the clamp at once; if the pin needs the claw open as the robot drives into it, move it later.

#include "autons.hpp"

#include "auton.hpp"
#include "robot.hpp"

namespace autons {

constexpr Route SELECTED = Route::SKILLS;

namespace {

using robot::chassis;

using robot::leftDrive;
using robot::rightDrive;

// Start spot, field-centred inches and compass degrees (the 11/5 code's setPose(-62, 0, 90)).
constexpr double FOUR_PIN_START_X = -62.0;
constexpr double FOUR_PIN_START_Y = 0.0;
constexpr double FOUR_PIN_START_THETA = 90.0;
// The LEFT sensor's reading with the robot exactly on its start spot. 0 = no start correction.
// Measure it: set the robot down on the spot, read DIST L on the brain while disabled.
constexpr double FOUR_PIN_START_LEFT_MM = 0.0;


constexpr int kTestHoldMs = 2000;


/*
auton::clawOpen();      // open before driving into the pin
auton::clawIntake();    // wheels pull in while driving
auton::drive(20, 1000);
auton::grab();          // close + pull in, 100%
auton::wait(300);
auton::clawHold();      // carry at 50% / 50%
auton::liftTo(3);
auton::drive(10, 700);
auton::score();         // open + wheels off; lift stays put
auton::liftDown();

*/
void fourPin() {
    // auton::startPose(FOUR_PIN_START_X, FOUR_PIN_START_Y, FOUR_PIN_START_THETA, FOUR_PIN_START_LEFT_MM);
    // Hold the preload (the 11/5 code ran its claw motor at 1000 mV for this).
    auton::grab();
    // The 11/5 code leaves the toggle motor on until the robot is disabled.
    auton::sideToggle(12000);
    auton::wait(600);
    auton::sideToggle(0);  // wait for the side toggle to move
    // full power for the first 500 ms, then hold power

    // drive to the goal, lifting on the way
    

    chassis.turnToHeading(52, 500);
    pros::delay(200);
    auton::liftTo(1);
   chassis.moveToPoint(-14.1, -11, 1200, {.forwards = false, .maxSpeed = 80});
   pros::delay(600);

    
    

    // score once at the goal
  
    auton::score();
chassis.waitUntilDone();
    pros::delay(1000);

    chassis.moveToPoint(-3, -5.8, 1200, {.minSpeed = 30});

    // back up while the lift goes down


    // go to the inside pin
   chassis.turnToHeading(32, 500);
   auton::liftTo(0);
   auton::clawOpen();      // open before driving into the pin
auton::clawIntake(); 
    chassis.moveToPoint(-20, -36.6, 2000, {.forwards = false, .maxSpeed = 60});
    auton::clawIntake();      // open before driving into the pin
chassis.waitUntil(27);
auton::grab();          // close + pull in, 100%

    // leave and go to the goal
  chassis.turnToHeading(170, 800);
  auton::liftTo(2);
chassis.waitUntilDone();
  

  chassis.moveToPoint(-25, -18, 1000, {.forwards = false, .maxSpeed = 80});
    
   chassis.waitUntil(10);
auton::score();         // open + wheels off; lift stays put

chassis.waitUntilDone();
pros::delay(200);
   chassis.moveToPoint(-22, -36, 1000);
    chassis.turnToHeading(135, 500);
   chassis.moveToPoint(-44, -17, 2000, {.forwards = false, .maxSpeed = 55});
   auton::clawOpen();      // open before driving into the pin
auton::clawIntake(); 
chassis.waitUntil(17);
auton::grab();  
auton::liftTo(3);
chassis.waitUntilDone();
chassis.turnToHeading(268, 500);
chassis.moveToPoint(-28, -15, 1200, {.forwards = false, .maxSpeed = 85});

chassis.waitUntil(10);
auton::score();
chassis.waitUntilDone();

pros::delay(700);
chassis.moveToPoint(chassis.getPose().x-24, chassis.getPose().y, 1200);
chassis.turnToHeading(180, 900);
//    chassis.waitUntilDone();

//     // score
//     auton::liftDown();
//     auton::score();
//     auton::wait(500);
//    chassis.moveToPoint(-47, -13.5, 1000);

//     // turn to the stacks
//     chassis.turnToHeading(90, 500);
//     auton::grabAndLift();
//     auton::drive(27, 1000);

//     // go to the goal
//     auton::turnTo(268, 700);
//     auton::liftTo(3);
//     auton::drive(10, 700, true);
//     auton::waitDrive();
//     auton::liftDown();
//     auton::score();
//     auton::wait(500);

//     // back away and go to the next pin
//     auton::drive(-5, 500, true);
//     auton::turnTo(215, 300, true);
//     auton::drive(30, 1200);
//     auton::grabAndLift();

//     // go to score
//     auton::turnTo(0, 800);
//     auton::liftTo(4);
//     auton::drive(12, 800, true);
//     auton::waitDrive();
//     auton::liftDown();
//     auton::score();

//     // back into the matchloader (the 11/5 code noted this last pin was untested)
//     auton::drive(-5, 500, true);
}

// One trip back to the matchloader, from the goal. backAway / backIn are the two backing drives.
void loaderTrip(double backAway, double backIn) {
    auton::drive(backAway, 750, true);
    auton::turnTo(20, 200);
    auton::drive(backIn, 1000);
    auton::turnTo(270, 600);
    auton::drive(10, 1000, true);
    auton::grabAndLift();
}

void skills() {
       auton::grab();
    // The 11/5 code leaves the toggle motor on until the robot is disabled.
    auton::sideToggle(12000);
    auton::wait(600);
    auton::sideToggle(0);  // wait for the side toggle to move
    // full power for the first 500 ms, then hold power

    // drive to the goal, lifting on the way
    


    chassis.turnToHeading(52, 500);
    

    
   chassis.moveToPoint(-14.1, -11.25, 1400, {.forwards = false, .maxSpeed = 80});
   pros::delay(100);
auton::liftTo(1);
    
    
pros::delay(500);
    // score once at the goal
  
    auton::liftTo(0);
chassis.waitUntilDone();

    pros::delay(700);
    auton::clawOpen();
    auton::clawExtake();
    leftDrive.move(5);
    rightDrive.move(5);
    
    pros::delay(300);
    chassis.moveToPoint(-3, -5.8, 1200, {.minSpeed = 30});
    auton::liftTo(1);
    // back up while the lift goes down


    // go to the inside pin
   chassis.turnToHeading(30, 500);
   auton::liftTo(0);
   auton::clawOpen();      // open before driving into the pin
auton::clawIntake(); 
    chassis.moveToPoint(-19.5, -36, 2200, {.forwards = false, .maxSpeed = 60});
    auton::clawIntake(); 
       auton::clawOpen();       // open before driving into the pin
chassis.waitUntil(29);
auton::grab();          // close + pull in, 100%

    // leave and go to the goal
  chassis.turnToHeading(170, 800);
  auton::liftTo(2);
chassis.waitUntilDone();
  

  chassis.moveToPoint(-23, -19, 1500, {.forwards = false, .maxSpeed = 50});
    
   chassis.waitUntil(10);
auton::score();         // open + wheels off; lift stays put

chassis.waitUntilDone();
pros::delay(200);
   chassis.moveToPoint(-22, -36, 1000);
    chassis.turnToHeading(130, 500);
   chassis.moveToPoint(-43, -17, 2000, {.forwards = false, .maxSpeed = 65});
   auton::clawOpen();      // open before driving into the pin
auton::clawIntake(); 
chassis.waitUntil(19);
auton::grab();  

chassis.waitUntilDone();
chassis.turnToHeading(268, 500);
auton::liftTo(1);
chassis.moveToPoint(-22.5, -14, 2000, {.forwards = false, .maxSpeed = 50});
auton::liftTo(3);
pros::delay(1300);
auton::score();


chassis.waitUntilDone();

pros::delay(300);

// auton::moveF(200, 1200, 60);
chassis.moveToPoint(-54, -16, 1200);
chassis.turnToHeading(175, 900);

chassis.moveToPoint(-54, -1, 1400, {.forwards = false, .maxSpeed = 65});

auton::clawClose();
pros::delay(100);
auton::clawIntake();
chassis.waitUntilDone();
auton::liftTo(1);
auton::moveB(425, 1200, 60);

chassis.turnToHeading(265, 600);

chassis.moveToPoint(-23, chassis.getPose().y, 2000, {.forwards = false, .maxSpeed = 50});
auton::liftTo(5);
chassis.waitUntil(19);
auton::score();

chassis.waitUntilDone();
pros::delay(200);
auton::clawOpen();
pros::delay(200);
// auton::moveF(200, 1200, 60);
chassis.moveToPoint(-54, -16, 1200);
chassis.turnToHeading(175, 900);

chassis.moveToPoint(-54, -1, 1400, {.forwards = false, .maxSpeed = 50});

auton::clawClose();
pros::delay(100);
auton::clawIntake();
chassis.waitUntilDone();
auton::liftTo(1);


// chassis.moveToPoint(-52, -14, 1000);
auton::moveB(425, 1500, 60);
chassis.turnToHeading(265, 600);

chassis.moveToPoint(-22, chassis.getPose().y, 1500, {.forwards = false, .maxSpeed = 50});
auton::liftTo(6);
chassis.waitUntil(17);
auton::score();
// open before driving into the pin
chassis.waitUntilDone();
pros::delay(200);
auton::clawOpen();
pros::delay(200);
chassis.moveToPoint(-54, -16, 1200);
chassis.turnToHeading(175, 900);

chassis.moveToPoint(-54, -1, 1400, {.forwards = false, .maxSpeed = 65});

auton::clawClose();
pros::delay(100);
auton::clawIntake();
chassis.waitUntilDone();
pros::delay(200);
auton::liftTo(1);


// chassis.moveToPoint(-52, -14, 1000);
auton::moveB(425, 1500, 60);
chassis.turnToHeading(265, 600);

chassis.moveToPoint(-21, chassis.getPose().y, 2000, {.forwards = false, .maxSpeed = 50});
auton::liftTo(6);
chassis.waitUntil(17);
auton::score();
// open before driving into the pin
chassis.waitUntilDone();
pros::delay(200);
auton::clawOpen();
pros::delay(200);

// auton::moveF(200, 1200, 60);
chassis.moveToPoint(-52, -15, 1200);
// chassis.turnToHeading(180, 900);

// chassis.moveToPoint(-51, -5, 1500, {.forwards = false, .maxSpeed = 50});

// auton::clawClose();
// pros::delay(100);
// auton::clawIntake();
// chassis.waitUntilDone();
// pros::delay(500);
// auton::liftTo(1);


// chassis.moveToPoint(-51, -14, 1000);
// // auton::moveB(425, 1200, 60);
// chassis.turnToHeading(0, 800);
// chassis.moveToPoint(-38.7, -34, 1300, {.forwards = false, .maxSpeed = 75});
// auton::liftTo(1);
// chassis.waitUntil(15);
// auton::liftTo(0);
// // open before driving into the pin
// chassis.waitUntilDone();
// pros::delay(400);
// auton::clawOpen();
// pros::delay(500);

// chassis.moveToPoint(-52, -15, 1200);
// chassis.turnToHeading(180, 900);

// chassis.moveToPoint(-51, -5, 1500, {.forwards = false, .maxSpeed = 50});

// auton::clawClose();
// pros::delay(100);
// auton::clawIntake();
// chassis.waitUntilDone();
// pros::delay(500);
// auton::liftTo(1);


// chassis.moveToPoint(-51, -14, 1000);
// // auton::moveB(425, 1200, 60);
// chassis.turnToHeading(0, 800);
// chassis.moveToPoint(-38.7, -34, 1300, {.forwards = false, .maxSpeed = 75});
// auton::liftTo(2);
// chassis.waitUntil(15);
// auton::score();
// chassis.waitUntilDone();
// pros::delay(300);

// chassis.moveToPoint(-52, -15, 1200);
// chassis.turnToHeading(180, 900);

// chassis.moveToPoint(-52, -4,2000, {.forwards = false, .maxSpeed = 50});

// auton::clawClose();
// pros::delay(100);
// auton::clawIntake();
// chassis.waitUntilDone();
// pros::delay(500);
// auton::liftTo(1);


// chassis.moveToPoint(-51, -14, 1000);
// // auton::moveB(425, 1200, 60);
// chassis.turnToHeading(0, 800);
// chassis.moveToPoint(-38.7, -34, 1300, {.forwards = false, .maxSpeed = 75});
// auton::liftTo(3);
// chassis.waitUntil(15);
// auton::score();
// chassis.waitUntilDone();
// pros::delay(200);
// auton::clawOpen();
// pros::delay(200);

// chassis.moveToPoint(-47, -18.7, 1000);
// chassis.turnToHeading(358, 400);
// chassis.moveToPoint(-43.7, -60, 1500, {.forwards=false, .maxSpeed = 90});
// chassis.turnToHeading(269, 500);
// auton::liftTo(0);
// chassis.moveToPoint(-46.5, -60.5, 500);
// pros::delay(200);
//  auton::sideToggle(12000);
//     auton::wait(300);
//     auton::sideToggle(0);  // wait for the side toggle to move
//     // full power for the first 500 ms, then hold power

//     // drive to the goal, lifting on the way
    


    chassis.moveToPoint(2, -58.5, 5000, {.forwards=false, .maxSpeed = 55});
    auton::liftTo(1);
//-38.7, -30
}

// LIFT_TEST: lift only, no drive. Safe on a stand.
void liftTest() {
    auton::liftTo(1);
    auton::waitLift();
    auton::wait(kTestHoldMs);
    auton::liftTo(3);
    auton::waitLift();
    auton::wait(kTestHoldMs);
    auton::liftDown();
    auton::waitLift();
}

// ODOM_TEST: forward 24 in and back; it should end on the starting tape at about (0, 0).
void odomTest() {
    auton::startPose(0, 0, 0, 0);
    robot::chassis.moveToPoint(0, 24, 2000);
    robot::chassis.moveToPoint(0, 0, 2000, {.forwards = false});
    robot::chassis.waitUntilDone();
}

}  // namespace

Route selected() { return SELECTED; }

double expectedLeftMm() {
    switch (SELECTED) {
        case Route::FOUR_PIN:
        case Route::SKILLS: return FOUR_PIN_START_LEFT_MM;
        default: return 0.0;
    }
}

const char* selectedName() {
    switch (SELECTED) {
        case Route::FOUR_PIN: return "FOUR_PIN";
        case Route::SKILLS: return "SKILLS";
        case Route::LIFT_TEST: return "LIFT_TEST";
        case Route::ODOM_TEST: return "ODOM_TEST";
        case Route::NONE: return "NONE";
    }
    return "?";
}

void run() {
    switch (SELECTED) {
        case Route::FOUR_PIN: fourPin(); break;
        case Route::SKILLS: skills(); break;
        case Route::LIFT_TEST: liftTest(); break;
        case Route::ODOM_TEST: odomTest(); break;
        case Route::NONE: break;
    }
}

}  // namespace autons
