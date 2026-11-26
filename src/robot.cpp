#include "robot.hpp"

#include "config.hpp"
#include "ports.hpp"

namespace robot {

pros::Controller master(pros::E_CONTROLLER_MASTER);

// 4 x 11 W blue motors. Robot #1 had 2 more 5.5 W motors on the drive, so expect it to feel weaker
// and retune the gains below.
pros::MotorGroup leftDrive(ports::LEFT_DRIVE, pros::v5::MotorGears::blue);
pros::MotorGroup rightDrive(ports::RIGHT_DRIVE, pros::v5::MotorGears::blue);

static lemlib::Drivetrain drivetrain(&leftDrive, &rightDrive, config::TRACK_WIDTH_IN, config::DRIVE_WHEEL_DIAMETER_IN,
                                     config::DRIVE_RPM, config::HORIZONTAL_DRIFT);

pros::Imu imu(ports::IMU);
pros::Rotation verticalEncoder(ports::VERTICAL_TRACKER);
static lemlib::TrackingWheel verticalWheel(&verticalEncoder, config::ODOM_WHEEL_DIAMETER_IN,
                                           config::ODOM_VERTICAL_OFFSET_IN);
static lemlib::OdomSensors sensors(&verticalWheel, nullptr, nullptr, nullptr, &imu);

// Drive PID and the drive curves live here, not in config.hpp, on purpose.
// Robot #1's tuned values: a starting point only. RETUNE for the 4-motor drive.
lemlib::ControllerSettings lateral(9.1, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              10, // derivative gain (kD)
                                              0, // anti windup
                                              1, // small error range, in inches
                                              150, // small error range timeout, in milliseconds
                                              5, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

lemlib::ControllerSettings angular(3.1, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              26, // derivative gain (kD)
                                              0, // anti windup
                                              1, // small error range, in inches
                                              150, // small error range timeout, in milliseconds
                                              7, // large error range, in inches
                                              800, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

static lemlib::ExpoDriveCurve throttleCurve(3, 10, 1.01);
static lemlib::ExpoDriveCurve steerCurve(5, 15, 1.03);

lemlib::Chassis chassis(drivetrain, lateral, angular, sensors, &throttleCurve, &steerCurve);

pros::Distance leftDistance(ports::LEFT_DISTANCE);    // the start correction (auton::startPose())
pros::Distance frontDistance(ports::FRONT_DISTANCE);  // the feedback for auton::moveF()
pros::Distance backDistance(ports::BACK_DISTANCE);    // the feedback for auton::moveB()
// No right distance sensor on this robot.

pros::Motor sideToggle(ports::SIDE_TOGGLE, pros::v5::MotorGears::green);

subsystems::Lift lift;
subsystems::Claw claw;

}  // namespace robot
