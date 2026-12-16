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
 * Tests for G60/G61 (saved positions) slot handling.
 */

#include "../test/unit_tests.h"
#include <src/MarlinCore.h>
#include <src/gcode/gcode.h>
#include <src/gcode/parser.h>
#include <src/module/motion.h>
#include <src/module/planner.h>

#include <cstring>
#include <string>

#if SAVED_POSITIONS

namespace {

  void run_gcode(const char *line) {
    char buf[128];
    strncpy(buf, line, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    parser.parse(buf);
    gcode.process_parsed_command(true);
  }

  // Run a command with the (otherwise muted) HAL serial connected and return
  // what it wrote. Only for commands that print < 128 bytes: the LINUX
  // HalSerial::write() spins when its TX ring is full and nothing drains it.
  std::string serial_output_of(const char *line) {
    std::string out;
    #ifdef __PLAT_LINUX__
      MYSERIAL1.transmit_buffer.clear();
      MYSERIAL1.host_connected = true;
      run_gcode(line);
      MYSERIAL1.host_connected = false;
      while (MYSERIAL1.transmit_buffer.available())
        out += char(MYSERIAL1.transmit_buffer.read());
    #else
      run_gcode(line);
    #endif
    return out;
  }

  void motion_setup(const float x, const float y, const float z) {
    #ifdef __PLAT_LINUX__
      MYSERIAL1.host_connected = false;
    #endif
    marlin_state = MarlinState::MF_RUNNING;
    set_all_homed();
    planner.clear_block_buffer();
    gcode.set_relative_mode(false);
    current_position.set(x, y, z);
    TERN_(HAS_EXTRUDERS, current_position.e = 0);
    sync_plan_position();
    TERN_(HAS_EXTRUDERS, sync_plan_position_e());
    destination = current_position;
    feedrate_mm_s = 10;
  }

} // namespace

// G61 took its slot as int8_t, so S128..S255 (and G60 Q128..Q255) wrapped to
// a negative number, passed the 'slot >= SAVED_POSITIONS' check and indexed
// did_save_position[] / stored_*[] out of bounds. They must be rejected with
// the "Invalid slot" error like any other out-of-range slot.
MARLIN_TEST(g60_g61, slot_above_127_is_rejected) {
  motion_setup(5, 5, 5);
  run_gcode("G60 S0");
  TEST_ASSERT_TRUE(did_save_position[0]);

  motion_setup(0, 0, 0);
  std::string out = serial_output_of("G61 S200 X0");
  TEST_ASSERT_NOT_NULL(strstr(out.c_str(), "Invalid slot"));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, current_position.x);

  out = serial_output_of("G60 Q200");
  TEST_ASSERT_NOT_NULL(strstr(out.c_str(), "Invalid slot"));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, current_position.x);

  out = serial_output_of("G61 S2 X0");                 // == SAVED_POSITIONS: also invalid
  TEST_ASSERT_NOT_NULL(strstr(out.c_str(), "Invalid slot"));

  run_gcode("G61 S0 X0");                              // valid slot still restores
  TEST_ASSERT_EQUAL_FLOAT(5.0f, current_position.x);
  did_save_position.reset();
}

#endif // SAVED_POSITIONS
