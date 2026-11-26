#pragma once
// Every smart port on Robot #2, in one place. A negative port reverses that motor or sensor.

#include <cstdint>
#include <vector>

namespace ports {

// Drive: 4 x 11 W blue motors, 2 per side (from the 11/5 RW code).
inline const std::vector<std::int8_t> LEFT_DRIVE = {-2, -1};
inline const std::vector<std::int8_t> RIGHT_DRIVE = {11, 12};

inline constexpr std::int8_t IMU = 5;

// Odometry. Push the robot forward by hand: the vertical wheel's reading must go UP
// (the 11/4 code had this reversed on 17, the 11/5 code has it forward on 16).
inline constexpr std::int8_t VERTICAL_TRACKER = 16;
// Declared by the 11/5 code but never used in its odometry. Not wired into LemLib here;
// add it to robot.cpp only if a horizontal wheel is really fitted.
inline constexpr std::int8_t HORIZONTAL_TRACKER = 4;

// Lift: 2 x 11 W red motors on 10 and 19. The directions are the 11/5 code's: if the lift runs
// backwards, flip both signs; if the two motors fight each other, flip one.
inline const std::vector<std::int8_t> LIFT = {-10, 19};
// 0 = no lift rotation sensor: the lift reads its motor encoders (the 11/5 code had none).
inline constexpr std::int8_t LIFT_ROTATION = 0;

// Claw: two separate 5.5 W motors.
// CLAMP opens and closes the claw: positive voltage CLOSES it. Reversed (negative port), confirmed on the robot.
inline constexpr std::int8_t CLAW_CLAMP = -7;
// ROLLER spins the flex wheels: positive voltage pulls a pin IN. Reversed (negative port), confirmed on the robot.
inline constexpr std::int8_t CLAW_ROLLER = -18;

// Side toggle flippers: 1 motor. Still to confirm: is it a 5.5 W or an 11 W motor?
inline constexpr std::int8_t SIDE_TOGGLE = 8;

// Distance sensors: back, front and left. There is NO right sensor. Ports confirmed by the user, 11/20.
inline constexpr std::int8_t BACK_DISTANCE = 9;    // confirmed by the user
inline constexpr std::int8_t FRONT_DISTANCE = 3;   // confirmed by the user
inline constexpr std::int8_t LEFT_DISTANCE = 13;   // confirmed by the user

}  // namespace ports
