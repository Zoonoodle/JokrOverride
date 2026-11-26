#pragma once

namespace autons {

enum class Route {
    FOUR_PIN,
    SKILLS,
    // Tests
    LIFT_TEST,  // lift only, no drive: safe on a stand
    ODOM_TEST,  // 24 in forward and back
    NONE,
};

/** Run the selected route; autonomous() has already waited for the IMU. */
void run();

Route selected();
const char* selectedName();
/** The selected route's expected left-wall reading at its start spot, mm (0 = no start correction). */
double expectedLeftMm();

}  // namespace autons
