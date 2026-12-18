/**
 * Native tests for the axis-trust semantics the Toybox G30 (ENV_ALPHA4) failure
 * path relies on.
 *
 * Run:  make unit-test-single-local-docker UNIT_TEST_CONFIG=default
 */

#include "../test/unit_tests.h"
#include <src/inc/MarlinConfig.h>
#include <src/module/motion.h>

// The LINUX HAL HalSerial::write() busy-spins once its 128-byte TX ring is
// full and the unit-test main() never drains it; drop output instead.
static void discard_serial_output() { MYSERIAL1.host_connected = false; }

// G30.cpp (ENV_ALPHA4) marks Z when the probe did not trigger so the next move /
// G28 O re-homes it. With HOME_AFTER_DEACTIVATE (Toybox Configuration.h)
// axis_should_home() tests the *trusted* bit, so set_axis_unhomed() (HEAD) has
// no effect on G28 O / homing_needed_error(); set_axis_untrusted() does.
MARLIN_TEST(toybox_axis_trust, g30_failure_marks_z_for_rehome) {
  discard_serial_output();
  set_axis_homed(Z_AXIS);
  set_axis_trusted(Z_AXIS);
  TEST_ASSERT_FALSE(axis_should_home(Z_AXIS));

  set_axis_unhomed(Z_AXIS);                     // what HEAD G30 did on NAN
  TEST_ASSERT_FALSE(axis_was_homed(Z_AXIS));
  #if ENABLED(HOME_AFTER_DEACTIVATE)
    TEST_ASSERT_FALSE(axis_should_home(Z_AXIS)); // ...but Z is still trusted -> no re-home
  #endif
  set_axis_homed(Z_AXIS);

  set_axis_untrusted(Z_AXIS);                   // what G30 does now
  TEST_ASSERT_TRUE(axis_was_homed(Z_AXIS));     // "homed (ever)" is kept
  TEST_ASSERT_FALSE(axis_is_trusted(Z_AXIS));
  TEST_ASSERT_TRUE(axis_should_home(Z_AXIS));
  TEST_ASSERT_TRUE(homing_needed_error(_BV(Z_AXIS)));

  set_axis_homed(Z_AXIS); set_axis_trusted(Z_AXIS);
}
