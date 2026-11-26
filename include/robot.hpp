#pragma once
/** Global robot objects, created once in robot.cpp. */

#include "lemlib/api.hpp"
#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "subsystems/claw.hpp"
#include "subsystems/lift.hpp"

namespace robot {
extern pros::Controller master;

extern lemlib::Chassis chassis;
extern pros::MotorGroup leftDrive;
extern pros::MotorGroup rightDrive;
extern pros::Imu imu;
extern pros::Rotation verticalEncoder;
extern pros::Distance leftDistance;   // port 13
extern pros::Distance frontDistance;  // port 3
extern pros::Distance backDistance;   // port 9 (no right sensor)
/** Drives the toggle flippers. */
extern pros::Motor sideToggle;
extern subsystems::Lift lift;
extern subsystems::Claw claw;
}  // namespace robot
