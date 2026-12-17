/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2024 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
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
 * Tests for the Toybox G0/G1 "min move / min abs position / safe move"
 * parameters (L M N / P Q R / S) added in Marlin/src/gcode/motion/G0_G1.cpp.
 *
 * These tests drive the real GcodeSuite::G0_G1() through parser.parse() +
 * gcode.process_parsed_command(). The native test binary never calls setup(),
 * so the planner has no steps/mm and no stepper ISR runs; G0_G1 still updates
 * current_position (= destination) in prepare_line_to_destination(), which is
 * what we assert on.
 */

#include "../test/unit_tests.h"
#include <src/MarlinCore.h>
#include <src/gcode/gcode.h>
#include <src/gcode/parser.h>
#include <src/module/motion.h>
#include <src/module/planner.h>

#if ALL(FWRETRACT, FWRETRACT_AUTORETRACT)
  #include <src/feature/fwretract.h>
#endif

#include <cstring>

namespace {

  // The native test binary never starts the HAL serial drain thread, so any
  // test that logs more than the 128-byte TX ring buffer would spin forever in
  // HalSerial::write(). Disconnect the host so writes are dropped.
  void mute_serial() {
    #ifdef __PLAT_LINUX__
      MYSERIAL1.host_connected = false;
    #endif
  }

  void run_gcode(const char *line) {
    char buf[128];
    strncpy(buf, line, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    parser.parse(buf);
    gcode.process_parsed_command(true);
  }

  // Put the machine in a state where MOTION_CONDITIONS passes and all axes are
  // homed + trusted at the given XYZ, with absolute positioning.
  void motion_setup(const float x, const float y, const float z) {
    mute_serial();
    marlin_state = MarlinState::MF_RUNNING;
    set_all_homed();
    #if HAS_SOFTWARE_ENDSTOPS
      soft_endstop._enabled = true;
      soft_endstop._loose = false;
    #endif
    planner.clear_block_buffer();
    gcode.set_relative_mode(false);
    current_position.set(x, y, z);
    TERN_(HAS_EXTRUDERS, current_position.e = 0);
    sync_plan_position();
    TERN_(HAS_EXTRUDERS, sync_plan_position_e());
    destination = current_position;
    feedrate_mm_s = 10;
    #if ALL(FWRETRACT, FWRETRACT_AUTORETRACT)
      fwretract.reset();
      fwretract.autoretract_enabled = false;
    #endif
  }

} // namespace

// ---------------------------------------------------------------------------
// Parser-level facts the feature depends on
// ---------------------------------------------------------------------------

// A host line number "N123 ..." must NOT be visible as a G1 'N' (min Z delta).
MARLIN_TEST(g0g1_minmove, parser_line_number_is_not_param_N) {
  mute_serial();
  char cmd[] = "N123 G1 X10 Z30*57";
  parser.parse(cmd);
  TEST_ASSERT_EQUAL('G', parser.command_letter);
  TEST_ASSERT_EQUAL(1, parser.codenum);
  TEST_ASSERT_FALSE(parser.seen('N'));
  TEST_ASSERT_FALSE(parser.seenval('N'));
  TEST_ASSERT_TRUE(parser.seenval('X'));
  TEST_ASSERT_TRUE(parser.seenval('Z'));
  TEST_ASSERT_EQUAL_FLOAT(30.0f, parser.linearval('Z'));
}

// An explicit 'N' after the command IS visible, and the checksum is stripped.
MARLIN_TEST(g0g1_minmove, parser_explicit_N_param_is_visible) {
  mute_serial();
  char cmd[] = "N124 G1 N-5 L2.5*12";
  parser.parse(cmd);
  TEST_ASSERT_EQUAL(1, parser.codenum);
  TEST_ASSERT_TRUE(parser.seenval('N'));
  TEST_ASSERT_EQUAL_FLOAT(-5.0f, parser.linearval('N'));
  TEST_ASSERT_TRUE(parser.seenval('L'));
  TEST_ASSERT_EQUAL_FLOAT(2.5f, parser.linearval('L'));
  TEST_ASSERT_FALSE(parser.seen('*'));
}

// 'M' as a parameter letter on a G1 does not confuse the command letter.
MARLIN_TEST(g0g1_minmove, parser_M_param_on_G1) {
  mute_serial();
  char cmd[] = "N1 G1 M2.5 X1*99";
  parser.parse(cmd);
  TEST_ASSERT_EQUAL('G', parser.command_letter);
  TEST_ASSERT_EQUAL(1, parser.codenum);
  TEST_ASSERT_TRUE(parser.seenval('M'));
  TEST_ASSERT_EQUAL_FLOAT(2.5f, parser.linearval('M'));
}

// ---------------------------------------------------------------------------
// Regression guards for behaviour that is intended as-is
// ---------------------------------------------------------------------------

MARLIN_TEST(g0g1_minmove, min_delta_overrides_shorter_move) {
  motion_setup(0, 0, 10);
  run_gcode("G1 Z9 N-5");           // asked -1, min -5 → -5
  TEST_ASSERT_EQUAL_FLOAT(5.0f, current_position.z);
  run_gcode("G1 Z0 N-5");           // asked -5, min -5 → unchanged
  TEST_ASSERT_EQUAL_FLOAT(0.0f, current_position.z);
  run_gcode("G1 Z20 N5");           // asked +20, min +5 → +20
  TEST_ASSERT_EQUAL_FLOAT(20.0f, current_position.z);
}

MARLIN_TEST(g0g1_minmove, min_delta_alone_moves_axis) {
  motion_setup(0, 0, 10);
  run_gcode("G1 N-3");
  TEST_ASSERT_EQUAL_FLOAT(7.0f, current_position.z);
  run_gcode("G1 L2 M4");
  TEST_ASSERT_EQUAL_FLOAT(2.0f, current_position.x);
  TEST_ASSERT_EQUAL_FLOAT(4.0f, current_position.y);
  TEST_ASSERT_EQUAL_FLOAT(7.0f, current_position.z);
}

MARLIN_TEST(g0g1_minmove, min_delta_in_relative_mode) {
  motion_setup(0, 0, 10);
  run_gcode("G91");
  run_gcode("G1 Z-1 N-5");
  TEST_ASSERT_EQUAL_FLOAT(5.0f, current_position.z);
  run_gcode("G1 Z1 R20");           // relative Z+1 but min abs 20
  TEST_ASSERT_EQUAL_FLOAT(20.0f, current_position.z);
  run_gcode("G90");
}

MARLIN_TEST(g0g1_minmove, min_abs_pos_on_trusted_axis) {
  motion_setup(0, 0, 0);
  run_gcode("G1 X5 P10");
  TEST_ASSERT_EQUAL_FLOAT(10.0f, current_position.x);
  run_gcode("G1 X20 P10");
  TEST_ASSERT_EQUAL_FLOAT(20.0f, current_position.x);
  run_gcode("G1 Q7");               // Y not given → Y = max(cur, 7)
  TEST_ASSERT_EQUAL_FLOAT(7.0f, current_position.y);
}

MARLIN_TEST(g0g1_minmove, safe_mode_blocks_untrusted_axis_only) {
  motion_setup(0, 0, 0);
  set_axis_untrusted(X_AXIS);
  run_gcode("G1 S X10 Y10");
  TEST_ASSERT_EQUAL_FLOAT(0.0f, current_position.x);   // untrusted → skipped
  TEST_ASSERT_EQUAL_FLOAT(10.0f, current_position.y);  // trusted → moves
  set_axis_trusted(X_AXIS);
  run_gcode("G1 S X10");
  TEST_ASSERT_EQUAL_FLOAT(10.0f, current_position.x);
}

// With Z untrusted, "R" used to set force_considered_safe and bypass the S
// check while the destination still came from the Z parameter → an arbitrary
// move on an axis whose position is unknown, despite S ("don't move if not
// homed"). There is no bypass any more: S applies to every untrusted axis.
MARLIN_TEST(g0g1_minmove, safe_mode_not_bypassed_by_R_on_untrusted_z) {
  motion_setup(0, 0, Z_MIN_POS);
  set_axis_untrusted(Z_AXIS);
  run_gcode("G1 S Z60 R0");
  TEST_ASSERT_EQUAL_FLOAT(Z_MIN_POS, current_position.z);
  run_gcode("G1 S R0");
  TEST_ASSERT_EQUAL_FLOAT(Z_MIN_POS, current_position.z);
  run_gcode("G1 Z60 R0");           // without S: allowed, unless NO_MOTION_BEFORE_HOMING refuses untrusted Z
  TEST_ASSERT_EQUAL_FLOAT(TERN(NO_MOTION_BEFORE_HOMING, Z_MIN_POS, 60.0f), current_position.z);
  set_axis_trusted(Z_AXIS);
  run_gcode("G1 S Z-100 R1");       // trusted: clamp to R (then soft endstops)
  TEST_ASSERT_EQUAL_FLOAT(1.0f, current_position.z);
}

// ---------------------------------------------------------------------------
// Fixes
// ---------------------------------------------------------------------------

#if ALL(FWRETRACT, FWRETRACT_AUTORETRACT)

  // A move that carries only min-move/min-pos letters plus E must not be
  // classified as "E-only" by the autoretract code. In NORMAL autoretract
  // mode an E-only move is converted to G10/G11 and G0_G1 returns before the
  // min-move block, so the commanded Z motion would be silently dropped.
  MARLIN_TEST(g0g1_minmove, min_move_with_E_is_not_an_e_only_move) {
    motion_setup(0, 0, 10);
    run_gcode("M209 S1");           // NORMAL (non-advanced) autoretract
    TEST_ASSERT_TRUE(fwretract.autoretract_enabled);
    run_gcode("G1 N-2 E-1");        // same as "G1 Z8 E-1" — must not be a retract
    TEST_ASSERT_EQUAL_FLOAT(8.0f, current_position.z);
    run_gcode("G1 R12 E-1");
    TEST_ASSERT_EQUAL_FLOAT(12.0f, current_position.z);
    run_gcode("G1 L3 E-1");
    TEST_ASSERT_EQUAL_FLOAT(3.0f, current_position.x);
    fwretract.autoretract_enabled = false;
  }

#endif

// When both a min-delta and a min-pos letter are given for one axis the code
// logs an error and skips the axis. The skip must also drop the plain X/Y/Z
// value for that axis, otherwise the error path bypasses the S (safe) check
// and moves an untrusted axis. Other axes on the same line still move.
MARLIN_TEST(g0g1_minmove, conflicting_flags_do_not_move_axis) {
  motion_setup(0, 0, 0);
  set_axis_untrusted(X_AXIS);
  run_gcode("G1 S X10 Y10 L5 P5");
  TEST_ASSERT_EQUAL_FLOAT(0.0f, current_position.x);   // ambiguous → unmoved
  TEST_ASSERT_EQUAL_FLOAT(10.0f, current_position.y);  // unaffected axis moves
  set_axis_trusted(X_AXIS);
  run_gcode("G1 X10 L5 P5");                            // trusted, no S: still unmoved
  TEST_ASSERT_EQUAL_FLOAT(0.0f, current_position.x);
}

// S is a flag parameter: "S" and "S1" enable safe mode, "S0" disables it.
// With NO_MOTION_BEFORE_HOMING an untrusted X is refused outright without S, so
// prove S0 != safe mode the other way round: safe mode clamps to the soft
// endstops, a plain move is clamped too but only once soft endstops are on.
MARLIN_TEST(g0g1_minmove, S0_does_not_enable_safe_mode) {
  motion_setup(0, 0, 0);
  set_axis_untrusted(X_AXIS);
  run_gcode("G1 S0 X10");
  TEST_ASSERT_EQUAL_FLOAT(TERN(NO_MOTION_BEFORE_HOMING, 0.0f, 10.0f), current_position.x);
  set_axis_trusted(X_AXIS);
  run_gcode("G1 S0 X10");
  TEST_ASSERT_EQUAL_FLOAT(10.0f, current_position.x);
  set_axis_untrusted(X_AXIS);
  run_gcode("G1 S1 X20");
  TEST_ASSERT_EQUAL_FLOAT(10.0f, current_position.x);
  run_gcode("G1 S X20");
  TEST_ASSERT_EQUAL_FLOAT(10.0f, current_position.x);
  set_axis_trusted(X_AXIS);
}

// P/Q/R are absolute positions given in logical (workspace) coordinates, like
// X/Y/Z, but destination[] is native. They must be converted with
// LOGICAL_TO_NATIVE before being compared/assigned. The Toybox configs define
// NO_WORKSPACE_OFFSETS (conversion is the identity), so this test only runs
// with a config that enables workspace offsets:
//   make unit-test-single-local-docker UNIT_TEST_CONFIG=workspace_offsets
#if HAS_WORKSPACE_OFFSET

  MARLIN_TEST(g0g1_minmove, min_abs_pos_is_in_logical_coordinates) {
    motion_setup(0, 0, 0);
    run_gcode("G92 X10 Z5");                  // logical = native + (10, 0, 5)
    TEST_ASSERT_EQUAL_FLOAT(10.0f, workspace_offset.x);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, workspace_offset.z);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, current_position.x);  // native unchanged

    run_gcode("G1 P30");                      // logical floor 30 → native 20
    TEST_ASSERT_EQUAL_FLOAT(20.0f, current_position.x);
    run_gcode("G1 X35 P30");                  // X35 logical = native 25 ≥ floor
    TEST_ASSERT_EQUAL_FLOAT(25.0f, current_position.x);

    #if DISABLED(NO_MOTION_BEFORE_HOMING)     // (otherwise untrusted Z is refused without S)
      set_axis_untrusted(Z_AXIS);             // untrusted Z: floor = min(cur, R) in native
      run_gcode("G1 R5");                     // logical 5 = native 0 = cur → no move
      TEST_ASSERT_EQUAL_FLOAT(0.0f, current_position.z);
      run_gcode("G1 Z20 R5");                 // Z20 logical = native 15
      TEST_ASSERT_EQUAL_FLOAT(15.0f, current_position.z);
      set_axis_trusted(Z_AXIS);
    #endif
    run_gcode("G1 Z0 R10");                   // trusted: floor logical 10 = native 5
    TEST_ASSERT_EQUAL_FLOAT(5.0f, current_position.z);

    workspace_offset.reset();
  }

#endif

// On an untrusted X/Y axis a "min ABS position" P/Q used to be applied as a
// DELTA (destination = max(dest, current + P)), moving an axis of unknown
// position by P mm. All three axes now use the same rule:
// max(dest, min(cur, P)) — never raise the floor above the believed position.
MARLIN_TEST(g0g1_minmove, min_abs_pos_on_untrusted_xy_uses_z_rule) {
  motion_setup(50, 50, 50);
  set_axis_untrusted(X_AXIS);
  set_axis_untrusted(Y_AXIS);
  set_axis_untrusted(Z_AXIS);
  run_gcode("G1 P10 Q10 R10");                    // floor = min(50, 10) = 10 → no move
  TEST_ASSERT_EQUAL_FLOAT(50.0f, current_position.x);
  TEST_ASSERT_EQUAL_FLOAT(50.0f, current_position.y);
  TEST_ASSERT_EQUAL_FLOAT(50.0f, current_position.z);
  // NO_MOTION_BEFORE_HOMING refuses the whole move on untrusted axes without S
  constexpr float moved = TERN(NO_MOTION_BEFORE_HOMING, 50.0f, 10.0f);
  run_gcode("G1 X5 Y5 Z5 P10 Q10 R10");           // asked 5, floor 10 → 10 on every axis
  TEST_ASSERT_EQUAL_FLOAT(moved, current_position.x);
  TEST_ASSERT_EQUAL_FLOAT(moved, current_position.y);
  TEST_ASSERT_EQUAL_FLOAT(moved, current_position.z);
  run_gcode("G1 S X60 Y60 Z60 P0 Q0 R0");         // S + untrusted: nothing moves
  TEST_ASSERT_EQUAL_FLOAT(moved, current_position.x);
  TEST_ASSERT_EQUAL_FLOAT(moved, current_position.y);
  TEST_ASSERT_EQUAL_FLOAT(moved, current_position.z);
  set_axis_trusted(X_AXIS);
  set_axis_trusted(Y_AXIS);
  set_axis_trusted(Z_AXIS);
}

// G92 T marks the given axes (all if none) trusted without moving so jog
// screens can G0/G1 after an M18 (HOME_AFTER_DEACTIVATE).
MARLIN_TEST(g0g1_minmove, g92_t_trusts_axes_without_motion) {
  motion_setup(0, 0, 0);
  set_axis_untrusted(X_AXIS);
  set_axis_untrusted(Y_AXIS);
  set_axis_untrusted(Z_AXIS);
  run_gcode("G92 X0 T");
  TEST_ASSERT_TRUE(axis_is_trusted(X_AXIS));
  TEST_ASSERT_FALSE(axis_is_trusted(Y_AXIS));
  TEST_ASSERT_FALSE(axis_is_trusted(Z_AXIS));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, current_position.x);
  run_gcode("G1 X10");
  TEST_ASSERT_EQUAL_FLOAT(10.0f, current_position.x);
  run_gcode("G1 Y10");
  TEST_ASSERT_EQUAL_FLOAT(TERN(NO_MOTION_BEFORE_HOMING, 0.0f, 10.0f), current_position.y);
  run_gcode("G92 T");
  TEST_ASSERT_TRUE(axis_is_trusted(Y_AXIS));
  TEST_ASSERT_TRUE(axis_is_trusted(Z_AXIS));
  TEST_ASSERT_TRUE(all_axes_homed());
  TEST_ASSERT_EQUAL_FLOAT(10.0f, current_position.x);   // T alone moves/changes nothing
  run_gcode("G1 Y10");
  TEST_ASSERT_EQUAL_FLOAT(10.0f, current_position.y);
}
