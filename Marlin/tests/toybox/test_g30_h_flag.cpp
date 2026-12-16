/**
 * Native tests for the Toybox G30 "H" (homing hack) flag parsing:
 *   homing_hack = parser.seenval('H') ? parser.boolval('H') : parser.seen('H');
 *
 * Run:  make unit-test-single-local-docker UNIT_TEST_CONFIG=default
 */

#include "../test/unit_tests.h"
#include <src/inc/MarlinConfig.h>
#include <src/gcode/parser.h>

// The LINUX HAL HalSerial::write() busy-spins once its 128-byte TX ring is
// full and the unit-test main() never drains it; drop output instead.
static void discard_serial_output() { MYSERIAL1.host_connected = false; }

static bool parse_g30_h(const char *cmd) {
  char buf[32];
  strncpy(buf, cmd, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';
  parser.command_letter = -128;
  parser.codenum = -1;
  parser.parse(buf);
  return parser.seenval('H') ? parser.boolval('H') : parser.seen('H');
}

MARLIN_TEST(toybox_g30, h_flag_parsing) {
  discard_serial_output();
  TEST_ASSERT_FALSE(parse_g30_h("G30"));
  TEST_ASSERT_TRUE (parse_g30_h("G30 H"));
  TEST_ASSERT_TRUE (parse_g30_h("G30 H1"));
  TEST_ASSERT_FALSE(parse_g30_h("G30 H0"));
  TEST_ASSERT_TRUE (parse_g30_h("G30 X10 Y20 H"));
  TEST_ASSERT_FALSE(parse_g30_h("G30 X10 Y20 E0"));
}
