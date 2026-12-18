/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2020 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 */

/**
 * Toybox: firmware-retraction (FWRETRACT / FWRETRACT_AUTORETRACT / TBOX_ADV_AUTORETRACT)
 * behaviour tests. G-code is pushed through the parser and executed, the planner is drained
 * by the (simulated) stepper ISR, and the *physical* E movement is read back from the stepper.
 *
 * Run with:  make unit-test-single-local-docker UNIT_TEST_CONFIG=default              (Alpha3-style: no TBOX_ADV_AUTORETRACT)
 *            make unit-test-single-local-docker UNIT_TEST_CONFIG=tbox_adv_autoretract (Alpha4-style: TBOX_ADV_AUTORETRACT)
 */

#include "../test/unit_tests.h"

#if ENABLED(FWRETRACT)

#include <src/MarlinCore.h>
#include <src/gcode/gcode.h>
#include <src/gcode/parser.h>
#include <src/module/motion.h>
#include <src/module/planner.h>
#include <src/module/stepper.h>
#include <src/module/settings.h>
#include <src/module/temperature.h>
#include <src/feature/fwretract.h>
#ifdef __PLAT_LINUX__
  #include <src/HAL/LINUX/hardware/Timer.h>
  #include <src/HAL/LINUX/hardware/Gpio.h>
  extern Timer timers[2];
  static void noop_timer_cb() {}

  // Counts the step pulses actually emitted on the E0 step pin. Unlike stepper.position() this can
  // not be "re-based" by set_position()/G92/sync_plan_position_e(), so it is the ground truth for
  // how far the filament physically moved.
  struct EStepCounter : public Peripheral {
    long steps = 0;
    void update() override {}
    void interrupt(GpioEvent ev) override {
      if (ev.pin_id == E0_STEP_PIN && ev.event == GpioEvent::RISE)
        steps += (Gpio::get(E0_DIR_PIN) == (INVERT_E0_DIR ? LOW : HIGH)) ? 1 : -1;   // FWD_E_DIR -> E0_DIR_WRITE(HIGH)
    }
  };
  static EStepCounter e_step_counter;
#endif

#include <stdio.h>
#include <thread>
#include <atomic>
#include <mutex>
#include <string>
#include "../toybox/test_serial.h"
#define TRACE(...) do { fprintf(stderr, "[fwretract-test] " __VA_ARGS__); fputc('\n', stderr); fflush(stderr); } while (0)

namespace {

  constexpr float E_TOL = 0.02f;   // mm: < 2 E-steps at 90 steps/mm (LIN_ADVANCE may shift a single step between blocks)

  // The simulated serial port has a 128-byte TX ring buffer and write() spins when it is full.
  // Nothing drains it in the unit-test binary, so run a drainer thread (like HAL/LINUX/main.cpp does)
  // and capture the bytes so tests can measure how chatty a command is.
  // Serial drain/capture is shared across all test files (one drainer per binary): see test_serial.h.
  void start_serial_drainer() { test_serial::start(); }

  float e_steps_per_mm() { return planner.settings.axis_steps_per_mm[E_AXIS_N(0)]; }

  // Physical E position (step pulses actually emitted), in mm.
  float stepper_e_mm() {
    #ifdef __PLAT_LINUX__
      return float(e_step_counter.steps) / e_steps_per_mm();
    #else
      return float(stepper.position(E_AXIS)) / e_steps_per_mm();
    #endif
  }

  // Execute everything in the planner by stepping the stepper ISR synchronously (the signal-driven
  // simulated timer is far too slow and would race with us, so its callback is a no-op).
  void drain_planner() {
    uint32_t spins = 0;
    while (planner.busy()) {   // blocks, plus input-shaping / LA echoes still owed by the ISR
      stepper.isr();
      if (++spins > 50000000UL) { TEST_FAIL_MESSAGE("planner did not drain"); return; }
    }
    idle();
  }

  void gcode_run(const char *cmd) {
    char buf[96];
    strncpy(buf, cmd, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    TRACE("run: %s", buf);
    parser.parse(buf);
    gcode.process_parsed_command();
    TRACE("done: %s  cp.e=%.3f planned_e=%.3f stepper_e=%.3f queued=%u", buf, (double)current_position.e,
          (double)(planner.position.e / e_steps_per_mm()), (double)stepper_e_mm(), planner.movesplanned());
  }

  void gcode_run_sync(const char *cmd) { gcode_run(cmd); drain_planner(); }

  // Bring the machine to a known, fully un-retracted state with E == 0 everywhere.
  void begin_fwretract_test() {
    static bool initialized = false;
    if (!initialized) {
      initialized = true;
      start_serial_drainer();
      TRACE("settings.reset()");
      settings.reset();          // planner settings, fwretract defaults, etc. (normally done in setup())
      #ifdef __PLAT_LINUX__
        TRACE("HAL_timer_init()");
        Clock::setFrequency(F_CPU);
        Clock::setTimeMultiplier(1.0);
        HAL_timer_init();
        timers[MF_TIMER_STEP].init(MF_TIMER_STEP, STEPPER_TIMER_RATE, noop_timer_cb);  // we step the ISR ourselves
      #endif
      TRACE("stepper.init()");
      stepper.init();
      #ifdef __PLAT_LINUX__
        Gpio::attachPeripheral(E0_STEP_PIN, &e_step_counter);
      #endif
      #if HAS_KILL
        WRITE(KILL_PIN, !KILL_PIN_STATE);   // simulated inputs read LOW by default -> idle() would kill()
      #endif
      TRACE("init done, e_steps_per_mm=%.2f", (double)e_steps_per_mm());
    }
    marlin_state = MarlinState::MF_RUNNING;
    set_all_homed();               // NO_MOTION_BEFORE_HOMING: XYZ moves need trusted axes
    TERN_(PREVENT_COLD_EXTRUSION, thermalManager.allow_cold_extrude = true);
    drain_planner();

    #ifdef TBOX_ADV_AUTORETRACT
      gcode_run_sync("M209 S2");   // ADVANCED is the only mode that can drive retracted_amnt back to 0
    #endif
    gcode_run_sync("G11");         // recover whatever a previous test left retracted
    fwretract.reset();
    fwretract.retracted.reset();
    fwretract.current_hop = 0;
    EXTRUDER_LOOP() fwretract.current_retract[e] = 0;
    current_position.reset();
    sync_plan_position();          // re-base the planner on current_position with no retract modifier
    #ifdef TBOX_ADV_AUTORETRACT
      TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, fwretract.get_retracted_amnt());
    #endif

    gcode_run_sync("G90");
    gcode_run_sync("M82");
    TERN_(LIN_ADVANCE, gcode_run_sync("M900 K0"));
    gcode_run_sync("G92 X0 Y0 Z0 E0");
    feedrate_mm_s = 50;
    drain_planner();
    #ifdef __PLAT_LINUX__
      e_step_counter.steps = 0;
    #endif
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.0f, stepper_e_mm());
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.0f, current_position.e);
  }

  // Like gcode_run_sync() but with the stepper ISR running concurrently (needed for commands that
  // queue more blocks than the buffer holds, e.g. arcs, which would otherwise spin in idle()).
  __attribute__((unused)) void gcode_run_live(const char *cmd) {
    std::atomic<bool> stop{false};
    std::thread isr_thread([&]{ while (!stop) { if (planner.busy()) stepper.isr(); else std::this_thread::yield(); } });
    gcode_run(cmd);
    while (planner.busy()) std::this_thread::yield();
    stop = true;
    isr_thread.join();
    idle();
  }

  // Run one command and return the physical E delta it produced.
  float physical_e_delta(const char *cmd) {
    const float before = stepper_e_mm();
    gcode_run_sync(cmd);
    return stepper_e_mm() - before;
  }

  // Run one command and return the serial output it generated.
  std::string serial_text_for(const char *cmd) {
    test_serial::clear();
    gcode_run_sync(cmd);
    return test_serial::text();
  }

  // Bytes of serial output, not counting lines that belong to another subsystem's debug output
  // (the planner's "Backwards E move:" / "Pure E move:" dumps are gated in the planner series).
  uint32_t serial_bytes_for(const char *cmd) {
    const std::string text = serial_text_for(cmd);
    uint32_t bytes = 0;
    std::size_t pos = 0;
    while (pos < text.size()) {
      std::size_t eol = text.find('\n', pos);
      if (eol == std::string::npos) eol = text.size(); else ++eol;
      const std::string line = text.substr(pos, eol - pos);
      if (line.rfind("Backwards E move:", 0) != 0 && line.rfind("Pure E move:", 0) != 0) bytes += line.size();
      pos = eol;
    }
    TRACE("serial for '%s': %u bytes counted (%u raw)", cmd, bytes, (unsigned)text.size());
    return bytes;
  }

} // namespace

//
// ---- Behaviour common to every FWRETRACT configuration -------------------------------------
//

// G10 then G11 from an un-retracted state must physically retract and then recover the same amount.
MARLIN_TEST(fwretract, g10_g11_roundtrip_default_mode) {
  begin_fwretract_test();
  const float d1 = physical_e_delta("G10");
  TEST_ASSERT_FLOAT_WITHIN(E_TOL, -fwretract.settings.retract_length, d1);
  TEST_ASSERT_TRUE(fwretract.retracted[0]);
  const float d2 = physical_e_delta("G11");
  TEST_ASSERT_FLOAT_WITHIN(E_TOL, fwretract.settings.retract_length, d2);
  TEST_ASSERT_FALSE(fwretract.retracted[0]);
  TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.0f, stepper_e_mm());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, fwretract.current_retract[0]);
}

// M209 S1 (NORMAL auto-retract): a slicer E-only retract/recover pair is converted to G10/G11
// and must net to zero physical E movement.
MARLIN_TEST(fwretract, normal_autoretract_g1_roundtrip) {
  begin_fwretract_test();
  gcode_run_sync("M209 S1");
  TEST_ASSERT_TRUE(fwretract.autoretract_enabled);
  const float d1 = physical_e_delta("G1 E-1 F2400");
  TEST_ASSERT_FLOAT_WITHIN(E_TOL, -fwretract.settings.retract_length, d1);
  const float d2 = physical_e_delta("G1 E0 F2400");
  TEST_ASSERT_FLOAT_WITHIN(E_TOL, fwretract.settings.retract_length, d2);
  TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.0f, stepper_e_mm());
  // And a following extrusion must move by exactly the slicer's delta
  const float d3 = physical_e_delta("G1 X5 E1 F1200");
  TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d3);
}

// Repeated NORMAL-mode retract/recover pairs must not drift.
MARLIN_TEST(fwretract, normal_autoretract_no_drift) {
  begin_fwretract_test();
  gcode_run_sync("M209 S1");
  gcode_run_sync("G1 X1 E1 F1200");
  const float base = stepper_e_mm();
  for (uint8_t i = 0; i < 3; ++i) {
    gcode_run_sync("G1 E0 F2400");   // slicer retract (-1)
    gcode_run_sync("G1 E1 F2400");   // slicer recover (+1)
  }
  TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
}

// Ordinary slicer retract / recover / extrude moves must not generate serial traffic: the host
// link is shared with M118 responses and the TX path blocks the main loop when the buffer is full.
MARLIN_TEST(fwretract, slicer_moves_are_serial_quiet) {
  begin_fwretract_test();
  gcode_run_sync("G1 X1 E1 F1200");
  const uint32_t base = serial_bytes_for("G1 X2 F3000");          // plain travel: just the "ok" line
  const uint32_t b1 = serial_bytes_for("G1 E0.6 F2400");           // slicer retract
  const uint32_t b2 = serial_bytes_for("G1 E1 F2400");             // slicer recover
  const uint32_t b3 = serial_bytes_for("G1 X3 E2 F1200");          // extrusion
  #ifdef TBOX_ADV_AUTORETRACT
    const uint32_t b4 = serial_bytes_for("G10");
    const uint32_t b5 = serial_bytes_for("G11");
  #else
    const uint32_t b4 = base, b5 = base;
  #endif
  TRACE("serial bytes: travel(ok only)=%u retract=%u recover=%u extrude=%u G10=%u G11=%u", base, b1, b2, b3, b4, b5);
  TEST_ASSERT_LESS_OR_EQUAL_UINT32_MESSAGE(base, b1, "slicer retract produced serial output beyond 'ok'");
  TEST_ASSERT_LESS_OR_EQUAL_UINT32_MESSAGE(base, b2, "slicer recover produced serial output beyond 'ok'");
  TEST_ASSERT_LESS_OR_EQUAL_UINT32_MESSAGE(base, b3, "extrusion produced serial output beyond 'ok'");
  TEST_ASSERT_LESS_OR_EQUAL_UINT32_MESSAGE(base, b4, "G10 produced serial output beyond 'ok'");
  TEST_ASSERT_LESS_OR_EQUAL_UINT32_MESSAGE(base, b5, "G11 produced serial output beyond 'ok'");
}

#if SAVED_POSITIONS

  // G61 E<offset> must apply the offset to the planner too, so the next E move extrudes exactly
  // what the G-code asks for (upstream semantics: SYNC_E sets motion and planner to the same value).
  MARLIN_TEST(fwretract, g61_e_offset_is_applied_to_planner) {
    begin_fwretract_test();
    gcode_run_sync("G1 X5 E10 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 10.0f, stepper_e_mm());
    gcode_run_sync("G60 S0");
    gcode_run_sync("G61 S0 E5");                        // E := 15 without moving
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 15.0f, current_position.e);
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 10.0f, stepper_e_mm());
    const float d = physical_e_delta("G1 X6 E16 F2400"); // logical delta is +1
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d);
  }

  // G60 must capture the E position the planner will end at, even when moves are still queued.
  MARLIN_TEST(fwretract, g60_captures_planned_e_with_queued_moves) {
    begin_fwretract_test();
    gcode_run("G1 X5 E10 F300");    // slow: still in the planner when G60 runs
    gcode_run("G60 S0");
    drain_planner();
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 10.0f, stored_position[0].e);
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 10.0f, stored_planner_e_position_mm[0]);
    gcode_run_sync("G61 S0 E0");
    const float d = physical_e_delta("G1 X6 E11 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d);
  }

#endif // SAVED_POSITIONS

//
// ---- TBOX_ADV_AUTORETRACT (Alpha4) -------------------------------------------------------
//
#ifdef TBOX_ADV_AUTORETRACT

  // ADVANCED: an E-only retract inside the permitted window is passed through unchanged and
  // retracted[] follows retracted_amnt (it is read by NORMAL mode, pause.cpp, tool_change...).
  MARLIN_TEST(fwretract_adv, g1_retract_within_limit) {
    begin_fwretract_test();
    TEST_ASSERT_TRUE(fwretract.in_advanced_autoretract_mode());
    const float d1 = physical_e_delta("G1 E-0.4 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, -0.4f, d1);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.4f, fwretract.get_retracted_amnt());
    TEST_ASSERT_TRUE_MESSAGE(fwretract.retracted[0], "retracted[] must follow retracted_amnt after clamp_move()");
    const float d2 = physical_e_delta("G1 E0 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.4f, d2);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, fwretract.get_retracted_amnt());
    TEST_ASSERT_FALSE(fwretract.retracted[0]);
  }

  // ADVANCED is designed for the print itself: every E-only move is assumed to be a slicer
  // retract/recover, so an E-only *extrusion* while nothing is retracted is treated as a recover
  // of nothing and hidden. Filament loads / purges must be done in NORMAL or OFF mode.
  MARLIN_TEST(fwretract_adv, e_only_extrusion_is_treated_as_recover) {
    begin_fwretract_test();
    const float d = physical_e_delta("G1 E10 F300");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.0f, d);
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 10.0f, current_position.e);   // logical E still follows the G-code
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, fwretract.get_retracted_amnt());
    const float d2 = physical_e_delta("G1 X5 E11 F1200");          // extrusion continues exactly
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d2);
  }

  // ADVANCED: a slicer retract larger than the permitted maximum is clamped, and the matching
  // recover is clamped by the same amount.
  MARLIN_TEST(fwretract_adv, g1_retract_is_clamped) {
    begin_fwretract_test();
    const float d1 = physical_e_delta("G1 E-3 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, -(TBOX_ADV_AUTORETRACT_MAX_PERMITED_RETRACT_LENGTH), d1);
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, -3.0f, current_position.e);   // logical E follows the slicer
    const float d2 = physical_e_delta("G1 E0 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, TBOX_ADV_AUTORETRACT_MAX_PERMITED_RETRACT_LENGTH, d2);
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.0f, stepper_e_mm());
    const float d3 = physical_e_delta("G1 X5 E1 F1200");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d3);
  }

  // ADVANCED: successive small retracts accumulate up to the limit only.
  MARLIN_TEST(fwretract_adv, successive_retracts_accumulate_to_limit) {
    begin_fwretract_test();
    float total = 0;
    total += physical_e_delta("G1 E-0.5 F2400");
    total += physical_e_delta("G1 E-1.0 F2400");
    total += physical_e_delta("G1 E-1.5 F2400");
    total += physical_e_delta("G1 E-2.0 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, -(TBOX_ADV_AUTORETRACT_MAX_PERMITED_RETRACT_LENGTH), total);
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, TBOX_ADV_AUTORETRACT_MAX_PERMITED_RETRACT_LENGTH, fwretract.get_retracted_amnt());
    const float back = physical_e_delta("G1 E0 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, TBOX_ADV_AUTORETRACT_MAX_PERMITED_RETRACT_LENGTH, back);
  }

  // ADVANCED: a combined XY+E move with negative E (wipe-while-retract) is clamped too.
  MARLIN_TEST(fwretract_adv, combined_move_retract_is_clamped) {
    begin_fwretract_test();
    const float d1 = physical_e_delta("G1 X10 E-3 F1200");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, -(TBOX_ADV_AUTORETRACT_MAX_PERMITED_RETRACT_LENGTH), d1);
    const float d2 = physical_e_delta("G1 E0 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, TBOX_ADV_AUTORETRACT_MAX_PERMITED_RETRACT_LENGTH, d2);
  }

  // ADVANCED: G10 only tops the retraction up to RETRACT_LENGTH; G11 recovers everything; doubles are no-ops.
  MARLIN_TEST(fwretract_adv, g10_g11_relative_to_retracted_amnt) {
    begin_fwretract_test();
    const float half = fwretract.settings.retract_length * 0.5f;
    char cmd[32];
    sprintf(cmd, "G1 E-%.3f F2400", half);
    const float d0 = physical_e_delta(cmd);
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, -half, d0);
    const float d1 = physical_e_delta("G10");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, -half, d1);          // top-up only
    TEST_ASSERT_TRUE(fwretract.retracted[0]);
    const float d2 = physical_e_delta("G10");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.0f, d2);           // already at RETRACT_LENGTH
    const float d3 = physical_e_delta("G11");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, fwretract.settings.retract_length, d3);
    TEST_ASSERT_FALSE(fwretract.retracted[0]);
    const float d4 = physical_e_delta("G11");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.0f, d4);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, fwretract.get_retracted_amnt());
    // The slicer's own recover of its 'half' is now hidden (already recovered by G11)
    const float d5 = physical_e_delta("G1 E0 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.0f, d5);
    // ...and normal extrusion continues exactly
    const float d6 = physical_e_delta("G1 X5 E1 F1200");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d6);
  }

  // Pause/resume flow: slicer retract, host G10 (no-op), host G11 recovers, slicer recover hidden.
  MARLIN_TEST(fwretract_adv, host_pause_resume_flow) {
    begin_fwretract_test();
    gcode_run_sync("G1 X1 E1 F1200");
    const float base = stepper_e_mm();
    gcode_run_sync("G1 E0.6 F2400");   // slicer retract 0.4
    gcode_run_sync("G10");             // host pause retract (already at RETRACT_LENGTH -> nothing)
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - 0.4f, stepper_e_mm());
    gcode_run_sync("G11");             // host resume recover
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
    gcode_run_sync("G1 E1 F2400");     // slicer recover: must be hidden
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
    const float d = physical_e_delta("G1 X2 E2 F1200");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d);
  }

  // The ESP pause sequence (absolute E, mid-print): fast-pause, "G60 S0", "G1 E-3" (clamped to the
  // permitted retract, which shifts the logical E frame), cool-down "G1 E-3", then on resume
  // G61 S0 XYZE + G11. G61 must put both current_position.e and the planner back in the file's E
  // frame so the next file move extrudes only its own delta. G60 runs while the last file move is
  // still in the planner, so it must capture the planned end E, not the mid-move stepper E.
  #if SAVED_POSITIONS
    MARLIN_TEST(fwretract_adv, host_pause_resume_absolute_e_frame) {
      begin_fwretract_test();
      gcode_run_sync("G1 X1 E13 F1200");
      gcode_run("G1 X2 E14 F300");          // slow: still queued when G60 runs
      TEST_ASSERT_TRUE(planner.has_blocks_queued());
      gcode_run("G60 S0");
      drain_planner();
      const float base = stepper_e_mm();
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, 14.0f, stored_position[0].e);
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, 14.0f, stored_planner_e_position_mm[0]);
      gcode_run_sync("G1 E-3 F2400");       // pause retract: clamped
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - TBOX_ADV_AUTORETRACT_MAX_PERMITED_RETRACT_LENGTH, stepper_e_mm());
      gcode_run_sync("G1 E-3 F2400");       // cool_hotend() retract: already clamped, no-op
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - TBOX_ADV_AUTORETRACT_MAX_PERMITED_RETRACT_LENGTH, stepper_e_mm());
      gcode_run_sync("G90");
      gcode_run_sync("M82");
      gcode_run_sync("G61 S0 XYZE RQTUV F3000");
      gcode_run_sync("G11");
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
      const float d = physical_e_delta("G1 X3 E15 F1200");
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d);
    }

    // Same thing with the retract *before* G60 (the order the ESP used to send): the saved E is
    // then in the shifted frame and G61 can't recover the file frame. Documents why the host must
    // save first; the resume over-extrudes by the whole hidden offset.
    MARLIN_TEST(fwretract_adv, host_pause_retract_before_g60_loses_e_frame) {
      begin_fwretract_test();
      gcode_run_sync("G1 X1 E14 F1200");
      const float base = stepper_e_mm();
      gcode_run_sync("G1 E-3 F2400");
      gcode_run_sync("G60 S0");
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, -3.0f, stored_position[0].e);
      gcode_run_sync("G61 S0 XYZE RQTUV F3000");
      gcode_run_sync("G11");
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
      const float d = physical_e_delta("G1 X2 E15 F1200");
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, 18.0f, d);
    }
  #endif

  // NORMAL (M209 S1) with TBOX_ADV_AUTORETRACT compiled in: G10 then G11 must net to zero.
  MARLIN_TEST(fwretract_adv, normal_mode_g10_g11_roundtrip) {
    begin_fwretract_test();
    gcode_run_sync("M209 S1");
    TEST_ASSERT_FALSE(fwretract.in_advanced_autoretract_mode());
    const float d1 = physical_e_delta("G10");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, -fwretract.settings.retract_length, d1);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, fwretract.settings.retract_length, fwretract.get_retracted_amnt());
    const float d2 = physical_e_delta("G11");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, fwretract.settings.retract_length, d2);
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.0f, stepper_e_mm());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, fwretract.current_retract[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, fwretract.get_retracted_amnt());
  }

  // OFF (M209 S0): slicer E moves pass through untouched, explicit G10/G11 still work.
  MARLIN_TEST(fwretract_adv, off_mode_passthrough_and_g10_g11) {
    begin_fwretract_test();
    gcode_run_sync("M209 S0");
    TEST_ASSERT_FALSE(fwretract.autoretract_enabled);
    const float d1 = physical_e_delta("G1 E-3 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, -3.0f, d1);
    const float d2 = physical_e_delta("G1 E0 F2400");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 3.0f, d2);
    const float d3 = physical_e_delta("G10");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, -fwretract.settings.retract_length, d3);
    const float d4 = physical_e_delta("G11");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, fwretract.settings.retract_length, d4);
  }

  // ---- M209 mode switches while the slicer has the filament retracted. The slicer's own recover
  // is still coming; after the switch it must physically happen exactly once in every mode.

  // ADVANCED -> NORMAL: the recover becomes a G11 and must recover what is physically retracted.
  MARLIN_TEST(fwretract_adv, switch_adv_to_normal_while_retracted) {
    begin_fwretract_test();
    gcode_run_sync("G1 X1 E1 F1200");
    const float base = stepper_e_mm();
    gcode_run_sync("G1 E0.6 F2400");          // slicer retract 0.4 (ADVANCED, clamp_move)
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - 0.4f, stepper_e_mm());
    gcode_run_sync("M209 S1");                // -> NORMAL (no movement)
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - 0.4f, stepper_e_mm());
    gcode_run_sync("G1 E1 F2400");            // slicer recover
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, fwretract.get_retracted_amnt());
    const float d = physical_e_delta("G1 X2 E2 F1200");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d);
  }

  // NORMAL -> ADVANCED: the converted G10 must be recovered by the slicer's clamp_move()'d recover.
  MARLIN_TEST(fwretract_adv, switch_normal_to_adv_while_retracted) {
    begin_fwretract_test();
    gcode_run_sync("M209 S1");
    gcode_run_sync("G1 X1 E1 F1200");
    const float base = stepper_e_mm();
    gcode_run_sync("G1 E0.6 F2400");          // slicer retract -> G10 (RETRACT_LENGTH)
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - fwretract.settings.retract_length, stepper_e_mm());
    gcode_run_sync("M209 S2");                // -> ADVANCED (no movement)
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - fwretract.settings.retract_length, stepper_e_mm());
    TEST_ASSERT_TRUE(fwretract.retracted[0]);
    gcode_run_sync("G1 E1 F2400");            // slicer recover
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
    const float d = physical_e_delta("G1 X2 E2 F1200");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d);
  }

  // ADVANCED -> OFF: the slicer's recover is executed literally; nothing may be recovered at M209.
  MARLIN_TEST(fwretract_adv, switch_adv_to_off_while_retracted) {
    begin_fwretract_test();
    gcode_run_sync("G1 X1 E1 F1200");
    const float base = stepper_e_mm();
    gcode_run_sync("G1 E0.6 F2400");          // slicer retract 0.4 (ADVANCED)
    gcode_run_sync("M209 S0");                // -> OFF (no movement)
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - 0.4f, stepper_e_mm());
    gcode_run_sync("G1 E1 F2400");            // slicer recover, literal
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, fwretract.get_retracted_amnt());
    const float d = physical_e_delta("G1 X2 E2 F1200");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d);
  }

  // NORMAL -> OFF: the slicer's recover is literal and explicit G10/G11 start from a clean state.
  MARLIN_TEST(fwretract_adv, switch_normal_to_off_while_retracted) {
    begin_fwretract_test();
    gcode_run_sync("M209 S1");
    gcode_run_sync("G1 X1 E1 F1200");
    const float base = stepper_e_mm();
    gcode_run_sync("G1 E0.6 F2400");          // -> G10
    gcode_run_sync("M209 S0");                // -> OFF (no movement)
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - fwretract.settings.retract_length, stepper_e_mm());
    gcode_run_sync("G1 E1 F2400");            // slicer recover, literal
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
    const float d3 = physical_e_delta("G10");  // not stuck on a stale retracted[] flag
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, -fwretract.settings.retract_length, d3);
    const float d4 = physical_e_delta("G11");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, fwretract.settings.retract_length, d4);
  }

  // OFF -> NORMAL: a literal slicer retract is known via retracted_amnt; the recover (now a G11)
  // must recover it.
  MARLIN_TEST(fwretract_adv, switch_off_to_normal_while_retracted) {
    begin_fwretract_test();
    gcode_run_sync("M209 S0");
    gcode_run_sync("G1 X1 E1 F1200");
    const float base = stepper_e_mm();
    gcode_run_sync("G1 E0.6 F2400");          // literal retract 0.4
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - 0.4f, stepper_e_mm());
    gcode_run_sync("M209 S1");                // -> NORMAL (no movement)
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - 0.4f, stepper_e_mm());
    gcode_run_sync("G1 E1 F2400");            // slicer recover -> G11
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, fwretract.get_retracted_amnt());
    const float d = physical_e_delta("G1 X2 E2 F1200");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d);
  }

  // OFF -> ADVANCED: same, with the recover going through clamp_move().
  MARLIN_TEST(fwretract_adv, switch_off_to_adv_while_retracted) {
    begin_fwretract_test();
    gcode_run_sync("M209 S0");
    gcode_run_sync("G1 X1 E1 F1200");
    const float base = stepper_e_mm();
    gcode_run_sync("G1 E0.6 F2400");          // literal retract 0.4
    gcode_run_sync("M209 S2");                // -> ADVANCED (no movement)
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - 0.4f, stepper_e_mm());
    TEST_ASSERT_TRUE(fwretract.retracted[0]);
    gcode_run_sync("G1 E1 F2400");            // slicer recover
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
    const float d = physical_e_delta("G1 X2 E2 F1200");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d);
  }

  // M209 argument handling.
  MARLIN_TEST(fwretract_adv, m209_parsing) {
    begin_fwretract_test();
    gcode_run_sync("M209 S0");
    TEST_ASSERT_EQUAL(uint8_t(AutoRetractMode::OFF), uint8_t(fwretract.get_autoretract_mode()));
    gcode_run_sync("M209 S3");                // invalid: ignored
    TEST_ASSERT_EQUAL(uint8_t(AutoRetractMode::OFF), uint8_t(fwretract.get_autoretract_mode()));
    gcode_run_sync("M209");                   // report only
    TEST_ASSERT_EQUAL(uint8_t(AutoRetractMode::OFF), uint8_t(fwretract.get_autoretract_mode()));
    gcode_run_sync("M209 S2");
    TEST_ASSERT_EQUAL(uint8_t(AutoRetractMode::ADVANCED), uint8_t(fwretract.get_autoretract_mode()));
    TEST_ASSERT_TRUE(fwretract.autoretract_enabled);
  }

  // M502 (settings.reset) while retracted in ADVANCED mode must leave a consistent state:
  // a following G11 recovers exactly what is physically retracted, and extrusion stays exact.
  MARLIN_TEST(fwretract_adv, m502_while_retracted) {
    begin_fwretract_test();
    gcode_run_sync("G1 X1 E1 F1200");
    const float base = stepper_e_mm();
    gcode_run_sync("G10");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base - fwretract.settings.retract_length, stepper_e_mm());
    gcode_run_sync("M502");
    TERN_(LIN_ADVANCE, gcode_run_sync("M900 K0"));
    TEST_ASSERT_TRUE(fwretract.in_advanced_autoretract_mode());
    gcode_run_sync("G11");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, base, stepper_e_mm());
    const float d = physical_e_delta("G1 X2 E2 F1200");
    TEST_ASSERT_FLOAT_WITHIN(E_TOL, 1.0f, d);
  }

  #if ENABLED(ARC_SUPPORT)
    // G2/G3 with negative E is clamped like G1.
    MARLIN_TEST(fwretract_adv, arc_retract_is_clamped) {
      begin_fwretract_test();
      gcode_run_sync("G1 X10 Y0 F3000");
      const float before = stepper_e_mm();
      gcode_run_live("G2 X0 Y0 I-5 J0 E-3 F1200");
      const float d1 = stepper_e_mm() - before;
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, -(TBOX_ADV_AUTORETRACT_MAX_PERMITED_RETRACT_LENGTH), d1);
      const float d2 = physical_e_delta("G1 E0 F2400");
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, TBOX_ADV_AUTORETRACT_MAX_PERMITED_RETRACT_LENGTH, d2);
    }

    // A degenerate arc (near-zero length, E change only) must account for its E change once:
    // G2_G3() has already clamped/tracked it before plan_arc() falls back to a straight line.
    MARLIN_TEST(fwretract_adv, degenerate_arc_e_change_counted_once) {
      begin_fwretract_test();
      const float d1 = physical_e_delta("G2 X0.00001 Y0 I0.000005 J0 E-0.4 F1200");   // flat_mm ~ 1.6e-5
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, -0.4f, d1);
      TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.4f, fwretract.get_retracted_amnt());
      const float d2 = physical_e_delta("G1 E0 F2400");
      TEST_ASSERT_FLOAT_WITHIN(E_TOL, 0.4f, d2);
      TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, fwretract.get_retracted_amnt());
      TEST_ASSERT_FALSE(fwretract.retracted[0]);
    }
  #endif

#endif // TBOX_ADV_AUTORETRACT

#endif // FWRETRACT
