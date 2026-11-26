#pragma once
/**
 * Claw -- two separate 5.5 W motors: the CLAMP opens and closes the claw, the ROLLER spins the flex
 * wheels in and out. Both run from one task, and each motor keeps its own command, so a route can
 * change one and leave the other alone.
 * The driver's four modes set both motors:
 *   HOLD     clamp closes and roller pulls in: full power for config::GRAB_FULL_MS, then
 *            config::GRAB_HOLD_PCT for as long as the mode lasts. The claw is HOLDING.
 *   RELEASE  clamp opens (full power for config::CLAMP_OPEN_MS, then off); roller off. EMPTY.
 *   EXTAKE   clamp opens the same way; roller spins out at config::ROLLER_EXTAKE_PCT until the next
 *            command. EMPTY.
 *   IDLE     both off (power-on). EMPTY.
 * The route commands: grabFull() and holdLight() set both motors (HOLDING); clampOpen() sets only the
 * clamp (EMPTY); rollerIn() and rollerOut() set only the roller (HOLDING or EMPTY stays as it was).
 * HOLDING = the clamp is closing. Over config::CLAW_TEMP_LIMIT_C a motor's long close or pull-in drops
 * to config::CLAW_HOT_HOLD_PCT (never during the first config::GRAB_FULL_MS of a full-power command).
 * The only code that writes either motor.
 */

#include "pros/motors.hpp"
#include "pros/rtos.hpp"

#include <atomic>
#include <cstdint>
#include <memory>

namespace subsystems {

class Claw {
  public:
    Claw();
    /** Starts the claw task. Call once from initialize(). */
    void startTask();

    // The driver's modes (both motors).
    void hold();
    void release();
    void extake();
    /** Both motors off (disabled()). */
    void stop();

    // Route commands.
    /** Clamp closes and roller pulls in, both at 100%, until the next command. */
    void grabFull();
    /** Clamp closes and roller pulls in, both at config::GRAB_HOLD_PCT. */
    void holdLight();
    /** Clamp opens (full power for config::CLAMP_OPEN_MS, then off). The roller is not touched. */
    void clampOpen();
    /** Clamp closes: full power for config::GRAB_FULL_MS, then config::GRAB_HOLD_PCT (HOLDING). Roller untouched. */
    void clampClose();
    /** Roller pulls in at 100% until the next roller command. The clamp is not touched. */
    void rollerIn();
    /** Roller spins out at config::ROLLER_EXTAKE_PCT until the next roller command. The clamp is not touched. */
    void rollerOut();

    // READY (driver, after an L2 score): an EMPTY claw waiting at the bottom, clamp shut and roller in.
    /** Clamp closes: full power for config::GRAB_FULL_MS, then config::READY_CLAMP_HOLD_PCT. Roller untouched. */
    void readyClose();
    /** Roller pulls in at config::READY_ROLLER_PCT. Clamp untouched. */
    void readyIntake();
    /** The driver's OPEN mode: the clamp drives open at config::OPEN_MODE_CLAMP_PCT for as long as the mode
     *  lasts (not the timed open), roller stopped. Over config::CLAW_TEMP_LIMIT_C it drops to
     *  config::CLAW_HOT_HOLD_PCT ("OPEN(hot)"). */
    void openHold();

    const char* modeName() const;
    /** True while the clamp is closing on a pin. A READY clamp is shut on nothing, so it is not holding. */
    bool holding() const;
    /** True while the clamp is shut or shutting -- on a pin or not: HOLD, GRAB, SHUT and READY. */
    bool clampClosed() const;
    double rollerPowerW() const;
    bool isHot() const { return clampHot_.load() || rollerHot_.load(); }

  private:
    // What each motor is doing. STEP = full power for config::GRAB_FULL_MS, then config::GRAB_HOLD_PCT
    // (the driver's HOLD). FULL = 100%. LIGHT = config::GRAB_HOLD_PCT. READY = readyClose() / readyIntake().
    // OPEN = the timed open; OPEN_HOLD = openHold(), open for as long as the mode lasts.
    enum class Clamp { OFF, OPEN, SHUT_STEP, SHUT_FULL, SHUT_LIGHT, SHUT_READY, OPEN_HOLD };
    enum class Roller { OFF, IN_STEP, IN_FULL, IN_LIGHT, OUT, IN_READY };

    void set(Clamp clamp, Roller roller);
    void setClamp(Clamp clamp);
    void setRoller(Roller roller);
    static Clamp clampOf(int cmd) { return static_cast<Clamp>(cmd & 0xFF); }
    static Roller rollerOf(int cmd) { return static_cast<Roller>(cmd >> 8); }

    pros::Motor clamp_;
    pros::Motor roller_;
    std::atomic<int> cmd_{0};  // Clamp in the low byte, Roller in the next; 0 = both OFF
    std::atomic<std::uint32_t> clampStart_{0};
    std::atomic<std::uint32_t> rollerStart_{0};
    std::atomic<bool> clampHot_{false};
    std::atomic<bool> rollerHot_{false};
    std::unique_ptr<pros::Task> task_;
};

}  // namespace subsystems
