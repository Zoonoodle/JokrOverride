#include "screen.hpp"

#include "auton.hpp"
#include "autons.hpp"
#include "config.hpp"
#include "ports.hpp"
#include "robot.hpp"
#include "scoring.hpp"

#include "pros/device.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace screen {

bool calibrated = false;

using namespace robot;

namespace {

/** Capped so warnings never push the status lines off the screen. */
constexpr int kMaxWarnings = 3;

/** nullptr if the right device is on the port, otherwise a short "what's wrong" message. */
const char* portProblem(int port, pros::DeviceType expected) {
    if (port == 0) return nullptr;
    const pros::DeviceType found = pros::Device::get_plugged_type(static_cast<std::uint8_t>(std::abs(port)));
    if (found == expected) return nullptr;
    if (found == pros::DeviceType::none) return "not connected";
    return "WRONG DEVICE";
}

/** One sensor's reading for the DIST line: mm, or NC (PROS_ERR: nothing, or not a distance sensor, on
 *  the port), far (nothing in range: 9999), -- (0: no measurement, e.g. something right on the lens). */
void formatMm(char* out, std::size_t n, std::int32_t mm) {
    if (mm == PROS_ERR) std::snprintf(out, n, "NC");
    else if (mm >= config::MOVEB_OUT_OF_RANGE_MM) std::snprintf(out, n, "far");
    else if (mm <= 0) std::snprintf(out, n, "--");
    else std::snprintf(out, n, "%d", static_cast<int>(mm));
}

void draw() {
    // The pose means nothing until the IMU has calibrated.
    if (!calibrated) {
        pros::screen::print(pros::E_TEXT_MEDIUM, 0, "POSE  calibrating...                 ");
    } else {
        const lemlib::Pose pose = chassis.getPose();
        pros::screen::print(pros::E_TEXT_MEDIUM, 0, "POSE  X %.1f  Y %.1f  T %.1f      ", pose.x, pose.y, pose.theta);
    }

    const char* status = lift.isSensorBad() ? " SENSOR BAD"
                         : lift.isFaulted() ? " FAULT"
                         : lift.isBlocked() ? " BLOCKED"
                                            : "";
    if (lift.hasActiveTarget()) {
        pros::screen::print(pros::E_TEXT_MEDIUM, 1, "LIFT  %.1f deg  goal %.1f %s%s           ", lift.getPosition(),
                            lift.getTarget(), lift.phaseName(), status);
    } else {
        pros::screen::print(pros::E_TEXT_MEDIUM, 1, "LIFT  %.1f deg  idle%s                   ", lift.getPosition(),
                            status);
    }

    // What the claw is doing, [the R1 empty-claw mode], then the last score's claw (SCORE hold /
    // REL stall / REL bottom ...) if there is one, else BUSY.
    const char* scoreText = scoring::statusText();
    pros::screen::print(pros::E_TEXT_MEDIUM, 2, "CLAW  %s [%s]  ROL %.1fW  TOG %.0fC  %s        ", claw.modeName(),
                        scoring::emptyModeName(), claw.rollerPowerW(), sideToggle.get_temperature(),
                        scoreText[0] != '\0' ? scoreText : (scoring::busy() ? "BUSY" : ""));

    // Each sensor labelled with its port, so a swapped cable shows up: F3 = front, L13 = left, B9 = back.
    char f[8], l[8], b[8];
    formatMm(f, sizeof(f), frontDistance.get());
    formatMm(l, sizeof(l), leftDistance.get());
    formatMm(b, sizeof(b), backDistance.get());
    pros::screen::print(pros::E_TEXT_MEDIUM, 3, "DIST  F%d %s  L%d %s  B%d %s mm           ",
                        std::abs(ports::FRONT_DISTANCE), f, std::abs(ports::LEFT_DISTANCE), l,
                        std::abs(ports::BACK_DISTANCE), b);

    if (auton::startPoseRan()) {
        pros::screen::print(pros::E_TEXT_MEDIUM, 4, "START %s  shift %+.2f in  left %.0f mm      ",
                            auton::startAligned() ? "fixed" : "as set", auton::startShiftIn(), auton::startLeftMm());
    } else {
        pros::screen::print(pros::E_TEXT_MEDIUM, 4, "AUTON %s  expect L %.0f mm  now %.0f      ", autons::selectedName(),
                            autons::expectedLeftMm(), auton::startAlignPreview());
    }

    struct Check {
        const char* name;
        int port;
        pros::DeviceType type;
    };
    const Check checks[] = {
        {"IMU", ports::IMU, pros::DeviceType::imu},
        {"TRACKER", ports::VERTICAL_TRACKER, pros::DeviceType::rotation},
        {"CLAMP", ports::CLAW_CLAMP, pros::DeviceType::motor},
        {"ROLLER", ports::CLAW_ROLLER, pros::DeviceType::motor},
        {"TOGGLE", ports::SIDE_TOGGLE, pros::DeviceType::motor},
        {"DIST F", ports::FRONT_DISTANCE, pros::DeviceType::distance},
        {"DIST L", ports::LEFT_DISTANCE, pros::DeviceType::distance},
        {"DIST B", ports::BACK_DISTANCE, pros::DeviceType::distance},  // no right sensor on this robot
    };
    int line = 5;
    for (const Check& c : checks) {
        if (line >= 5 + kMaxWarnings) break;
        const char* what = portProblem(c.port, c.type);
        if (!what) continue;
        pros::screen::print(pros::E_TEXT_MEDIUM, line++, "!! %s port %d: %s            ", c.name, std::abs(c.port), what);
    }
    while (line < 5 + kMaxWarnings) pros::screen::print(pros::E_TEXT_MEDIUM, line++, "%40s", "");
}

}  // namespace

void start() {
    static pros::Task task([] {
        while (true) {
            draw();
            pros::delay(100);
        }
    });
}

}  // namespace screen
