/**
 * Shared serial capture for the native (LINUX HAL) unit-test binary.
 *
 * The simulated serial port has a 128-byte TX ring and HalSerial::write() spins while it is full.
 * Nothing drains it in the unit-test binary (HAL/LINUX/main.cpp's loop is not running), so a single
 * background thread drains it here and records the bytes so tests can inspect what a command printed.
 *
 * There must be exactly ONE drainer in the whole binary: two threads reading the same ring race each
 * other and a test that captures output sees only a random subset. Every test file that needs the
 * drain or the captured text must use this helper instead of starting its own thread.
 */
#pragma once

#include <string>

namespace test_serial {

  // Start the drainer (idempotent). Safe to call from every test's setup.
  void start();

  // Wait (bounded) until the TX ring has been drained into the capture buffer.
  void flush();

  // Discard everything captured so far (flushes first).
  void clear();

  // Everything captured since the last clear() (flushes first).
  std::string text();

  // Convenience: text().find(s) != npos
  bool contains(const char *s);

}
