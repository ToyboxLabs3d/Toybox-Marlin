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

// Intended behaviour (author decision): with Z untrusted, an "R" (min abs Z)
// overrides safe mode for the Z axis. The emphasis is on guaranteeing nozzle
// clearance; a move on an untrusted Z may grind at z_max but cannot damage
// the printer. The firmware logs "warning: G0/G1 safe mode overridden for Z
// axis" and still executes the move. X/Y keep honouring S.
MARLIN_TEST(g0g1_minmove, R_on_untrusted_z_overrides_safe_mode) {
  motion_setup(0, 0, 5);
  set_axis_untrusted(Z_AXIS);
  set_axis_untrusted(X_AXIS);
  run_gcode("G1 S X10 Z60 R0");
  TEST_ASSERT_EQUAL_FLOAT(60.0f, current_position.z);  // R overrides S on Z
  TEST_ASSERT_EQUAL_FLOAT(0.0f, current_position.x);   // S still blocks X
  run_gcode("G1 S R0");                                 // dest = max(cur, min(cur, 0)) = cur
  TEST_ASSERT_EQUAL_FLOAT(60.0f, current_position.z);
  run_gcode("G1 S Z2 R0");                              // allowed to go down to 2
  TEST_ASSERT_EQUAL_FLOAT(2.0f, current_position.z);
  set_axis_trusted(Z_AXIS);
  set_axis_trusted(X_AXIS);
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
MARLIN_TEST(g0g1_minmove, S0_does_not_enable_safe_mode) {
  motion_setup(0, 0, 0);
  set_axis_untrusted(X_AXIS);
  run_gcode("G1 S0 X10");
  TEST_ASSERT_EQUAL_FLOAT(10.0f, current_position.x);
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

    set_axis_untrusted(Z_AXIS);               // untrusted Z: floor = min(cur, R) in native
    run_gcode("G1 R5");                       // logical 5 = native 0 = cur → no move
    TEST_ASSERT_EQUAL_FLOAT(0.0f, current_position.z);
    run_gcode("G1 Z20 R5");                   // Z20 logical = native 15
    TEST_ASSERT_EQUAL_FLOAT(15.0f, current_position.z);
    set_axis_trusted(Z_AXIS);
    run_gcode("G1 Z0 R10");                   // trusted: floor logical 10 = native 5
    TEST_ASSERT_EQUAL_FLOAT(5.0f, current_position.z);

    workspace_offset.reset();
  }

#endif
