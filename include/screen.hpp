#pragma once
// Brain screen for tuning: pose, lift, claw power, the three distance sensors, the selected route,
// and a `!!` line for each device that is missing or the wrong type on its port.

namespace screen {

/** True once the background chassis.calibrate() has finished. */
extern bool calibrated;

/** Call once from initialize(). */
void start();

}  // namespace screen
