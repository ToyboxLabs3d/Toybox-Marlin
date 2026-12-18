/**
 * Toybox fast-cancel / fast-pause lifecycle tests (native, BOARD_SIMULATED).
 *
 * There is no stepper ISR in the unit-test binary, so a helper thread stands in for it and
 * "executes" planner blocks instantly (get_current_block / release_current_block) without
 * moving the stepper counters. That makes "the true stop position" == the stepper counters
 * (0 unless set), which is exactly what fast_cancel() is supposed to adopt.
 */

#include "../test/unit_tests.h"

#if ENABLED(TOYBOX_FAST_CMDS)

#include <src/MarlinCore.h>
#include <src/gcode/gcode.h>
#include <src/gcode/parser.h>
#include <src/gcode/queue.h>
#include <src/module/planner.h>
#include <src/module/motion.h>
#include <src/module/stepper.h>
#include <src/module/settings.h>
#include <src/module/temperature.h>
#include <src/feature/e_parser.h>
#include <src/feature/toybox/fast_commands.h>
#if ENABLED(FWRETRACT)
  #include <src/feature/fwretract.h>
#endif

#include "test_serial.h"
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

extern void loop();

// loop() leaves a raised stop reason set for one full iteration and finishes it at the end of
// the next one (advance() is held meanwhile). Run both.
static void loop_until_stop_finished() { loop(); loop(); }

namespace {

  // Serial capture is shared across all test files (one drainer per binary): see test_serial.h.
  struct SerialCapture {
    void clear() { test_serial::clear(); }
    std::string text() { return test_serial::text(); }
    bool contains(const char *str) { return test_serial::contains(str); }
  };

  // Stand-in for the stepper + temperature ISRs: when armed, consume planner blocks (holding
  // each one briefly like a real move would) and tick Planner::isr() so cleaning_buffer_counter
  // can run down. Never advances the stepper counters. With arm_on_stop it arms itself once a
  // cancel/pause is in progress, after decelerate_and_flush() has certainly finished re-planning
  // (a real ISR holds the busy block for milliseconds; this one can't).
  struct FakeStepperIsr {
    std::atomic<bool> stop { false }, armed { false }, arm_on_stop { false };
    std::atomic<int> block_hold_us { 500 };     // how long each block stays "busy"
    std::thread th;
    FakeStepperIsr() : th([this] {
      uint32_t waiting = 0;
      while (!stop) {
        Planner::isr();
        if (arm_on_stop && !armed) {
          // Safety valve: if no cancel ever shows up, drain anyway after ~5 s so the test fails
          // instead of the main thread spinning in get_next_free_block() forever.
          if (get_move_stop_reason() != MoveStopReason::None || ++waiting > 50000) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            armed = true;
          }
        }
        else waiting = 0;
        if (armed && planner.get_current_block()) {
          std::this_thread::sleep_for(std::chrono::microseconds(block_hold_us.load()));
          planner.release_current_block();
        }
        std::this_thread::sleep_for(std::chrono::microseconds(100));
      }
    }) {}
    ~FakeStepperIsr() { stop = true; th.join(); }
  };

  SerialCapture& cap() { static SerialCapture c; test_serial::start(); return c; }
  FakeStepperIsr& isr() { static FakeStepperIsr i; return i; }

  [[maybe_unused]] void host_write(const char *s) { while (*s) usb_serial.receive_buffer.write((uint8_t)*s++); }

  // "N<n> <cmd>*<checksum>\n" as the host would send it (N requires a checksum).
  [[maybe_unused]] void host_write_numbered(const long n, const char *cmd) {
    char line[96];
    const int len = snprintf(line, sizeof(line), "N%ld %s", n, cmd);
    uint8_t cs = 0;
    for (int i = 0; i < len; i++) cs ^= (uint8_t)line[i];
    snprintf(line + len, sizeof(line) - len, "*%u\n", cs);
    host_write(line);
  }

  // parser.line_number (what planner blocks are tagged with) is private; parse() sets it from an N prefix.
  void set_parser_line(const int32_t n) {
    char b[24];
    if (n == NO_LINE_NUMBER) strcpy(b, "G4"); else snprintf(b, sizeof(b), "N%ld G4", (long)n);
    parser.parse(b);
  }

  void reset_machine() {
    isr().armed = false;
    isr().arm_on_stop = false;
    isr().block_hold_us = 500;
    cap();
    #ifdef __PLAT_LINUX__
      MYSERIAL1.host_connected = true;    // other test files mute the port; these tests inspect what gets printed
    #endif
    static bool settings_loaded = false;
    if (!settings_loaded) { settings.reset(); settings_loaded = true; }
    marlin_state = MarlinState::MF_RUNNING;
    #if HAS_KILL
      WRITE(KILL_PIN, !KILL_PIN_STATE);   // simulated pins read 0 by default == "kill button held" -> idle() would kill()
    #endif
    set_move_stop_reason(MoveStopReason::None);
    planner.clear_block_buffer();
    planner.cleaning_buffer_counter = 0;
    planner.release_line_boundary_hold();
    planner.clear_cleared_lines();
    queue.clear();
    while (usb_serial.receive_buffer.read() != -1) {}
    usb_serial.emergency_state.fast_cancel_line_number = EP_NO_CMD;
    usb_serial.emergency_state.fast_pause_line_number = EP_NO_CMD;
    usb_serial.emergency_state.handling_emergency_events = false;
    usb_serial.emergency_state.state_machine_state = EmergencyParser::EP_RESET;
    queue.set_current_line_number(0);
    relative_mode = false;
    feedrate_mm_s = 50;
    #if HAS_WORKSPACE_OFFSET
      // Other test files (G0/G1 offsets, G60/G61) may leave a G92 shift behind; these tests reason in native mm.
      workspace_offset.reset();
      TERN_(HAS_HOME_OFFSET, home_offset.reset());
    #endif
    current_position.reset();
    destination.reset();
    sync_plan_position();
    set_parser_line(NO_LINE_NUMBER);
    gcode.reset_stepper_timeout();
    cap().clear();
  }

  // Queue BLOCK_BUFFER_SIZE-1-leave_free short X moves (one line number per block, or all on
  // first_line); with leave_free == 0 the next buffer_line() has to idle() for a slot.
  [[maybe_unused]] void fill_planner(const int32_t first_line, const float dx=1.0f, const uint8_t leave_free=0, const bool same_line=false) {
    xyze_pos_t p = current_position;
    for (uint8_t i = 0; i < BLOCK_BUFFER_SIZE - 1 - leave_free; i++) {
      p.x += dx;
      set_parser_line(same_line ? first_line : first_line + i);
      TEST_ASSERT_TRUE_MESSAGE(planner.buffer_line(p, 50.0f), "fill: buffer_line rejected");
    }
    set_parser_line(NO_LINE_NUMBER);
    TEST_ASSERT_EQUAL(leave_free, planner.moves_free());
    current_position = p;
  }

  [[maybe_unused]] void run_gcode(const char *g) {
    char buf[64];
    strncpy(buf, g, sizeof(buf) - 1); buf[sizeof(buf) - 1] = '\0';
    parser.parse(buf);
    gcode.process_parsed_command();
  }

} // namespace

//
// Emergency parser recognises the fast-cancel line and keeps its N (pre-existing behaviour).
//
MARLIN_TEST(fastcmd, eparser_detects_fast_cancel_with_line_number) {
  EmergencyParser::State st;
  for (const char *p = "N102 M10004*57\n"; *p; p++) emergency_parser.update(st, (uint8_t)*p);
  TEST_ASSERT_EQUAL(102, st.fast_cancel_line_number.load());
  TEST_ASSERT_EQUAL(EP_NO_CMD, st.fast_pause_line_number.load());

  EmergencyParser::State st2;
  for (const char *p = "M10005\n"; *p; p++) emergency_parser.update(st2, (uint8_t)*p);
  TEST_ASSERT_EQUAL(EP_CMD_WITHOUT_LINE_NUMBER, st2.fast_pause_line_number.load());
}

//
// F1: fast_cancel() nested inside G1's buffer_line() (the normal "planner full while printing"
// case). After the cancel the dropped move's destination must NOT become current_position;
// current_position has to stay on the resynced (true) stop position, consistent with the planner.
//
MARLIN_TEST(fastcmd, g1_cancelled_inside_buffer_line_keeps_position_consistent) {
  reset_machine();
  fill_planner(100);
  isr().arm_on_stop = true;              // drains only once the cancel is in progress

  usb_serial.emergency_state.fast_cancel_line_number = EP_CMD_WITHOUT_LINE_NUMBER;   // host sent M10004
  run_gcode("G1 X60 Y40 F3000");         // planner is full -> idle() -> fast_cancel() runs in here

  TEST_ASSERT_TRUE_MESSAGE(moves_should_stop(), "stop reason should still be set until loop() clears it");
  TEST_ASSERT_FALSE_MESSAGE(planner.has_blocks_queued(), "planner should have been flushed");
  TEST_ASSERT_EQUAL(static_cast<uint8_t>(MoveStopReason::FastCancel), static_cast<uint8_t>(get_move_stop_reason()));

  // The true stop position is the stepper position (0 here: the fake ISR doesn't count steps).
  const float stepper_x = planner.get_axis_position_mm(X_AXIS), stepper_y = planner.get_axis_position_mm(Y_AXIS);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, stepper_x, current_position.x);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, stepper_y, current_position.y);
  TEST_ASSERT_EQUAL_INT32(LROUND(current_position.x * planner.settings.axis_steps_per_mm[X_AXIS]), planner.position.x);
  TEST_ASSERT_EQUAL_INT32(LROUND(current_position.y * planner.settings.axis_steps_per_mm[Y_AXIS]), planner.position.y);

  set_move_stop_reason(MoveStopReason::None);
}

//
// F1 (arc variant): a single-segment G2 only calls buffer_line() once, after plan_arc's
// moves_should_stop() guard. A cancel nested in that call must not leave current_position
// on the arc end point.
//
MARLIN_TEST(fastcmd, single_segment_arc_cancelled_inside_buffer_line_keeps_position_consistent) {
  reset_machine();
  fill_planner(300);
  isr().arm_on_stop = true;

  usb_serial.emergency_state.fast_cancel_line_number = EP_CMD_WITHOUT_LINE_NUMBER;
  run_gcode("G2 X15.0244 Y0.6976 I10 F3000");   // 4 deg / 0.7 mm arc from X15 (< 1/72 circle) -> exactly one segment

  TEST_ASSERT_TRUE(moves_should_stop());
  TEST_ASSERT_FALSE(planner.has_blocks_queued());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, planner.get_axis_position_mm(X_AXIS), current_position.x);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, planner.get_axis_position_mm(Y_AXIS), current_position.y);

  set_move_stop_reason(MoveStopReason::None);
}

//
// F2: fast_pause() drops the rest of the buffer at a line boundary. The planner's own position
// is then the end of the dropped blocks while the steppers stopped earlier. The next move after
// "synced-after-stop" must be planned from where the steppers really are.
//
MARLIN_TEST(fastcmd, fast_pause_resyncs_planner_position_after_isr_clear) {
  reset_machine();
  isr().block_hold_us = 50000;
  isr().armed = true;
  fill_planner(200);                               // 15 x 1 mm moves, line numbers 200..214
  for (int i = 0; i < 2000 && planner.block_buffer_nonbusy == planner.block_buffer_tail; i++)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  TEST_ASSERT_EQUAL(200, planner.last_line_number_processed());   // line 200 executing; 201..214 will be dropped

  fast_pause();
  TEST_ASSERT_FALSE(planner.has_blocks_queued());
  loop_until_stop_finished();                      // finish_move_stop(): synchronize, report, synced-after-stop
  TEST_ASSERT_TRUE_MESSAGE(cap().contains("first_line_cleared: 201"), "resume = executed line + 1");
  TEST_ASSERT_TRUE(cap().contains("synced-after-stop"));

  // Steppers never moved (fake ISR), so the true position is 0. Planner and current_position must agree.
  TEST_ASSERT_FLOAT_WITHIN(0.01f, planner.get_axis_position_mm(X_AXIS), current_position.x);
  TEST_ASSERT_EQUAL_INT32_MESSAGE(LROUND(planner.get_axis_position_mm(X_AXIS) * planner.settings.axis_steps_per_mm[X_AXIS]),
                                  planner.position.x, "planner.position is stale after the ISR cleared the buffer");

  // Resume: host re-sends from first_line_cleared. A move back to X=15 must be a real 15 mm move.
  set_move_stop_reason(MoveStopReason::None);
  isr().armed = false;
  xyze_pos_t p = current_position; p.x = 15;
  const bool queued = planner.buffer_line(p, 50.0f);
  TEST_ASSERT_TRUE_MESSAGE(queued, "a 15 mm move from the true position was treated as a zero-length move");
  TEST_ASSERT_EQUAL_INT32(LROUND(15 * planner.settings.axis_steps_per_mm[X_AXIS]), planner.block_buffer[planner.block_buffer_tail].steps.x);
  planner.clear_block_buffer();
}

//
// F3: the stop reason used to be cleared by loop() one full iteration after the cancel. A
// command that reached the queue in that iteration (host reacted to the cancel's "ok" before
// "fast-cancel-done") was executed with moves_should_stop() still true: its motion dropped and
// its "ok" suppressed, so the host waited forever.
//
MARLIN_TEST(fastcmd, command_arriving_before_fast_cancel_done_is_still_acknowledged) {
  reset_machine();

  usb_serial.emergency_state.fast_cancel_line_number = EP_CMD_WITHOUT_LINE_NUMBER;
  loop();                                            // idle() handles the cancel (planner empty -> instant)
  TEST_ASSERT_EQUAL(EP_NO_CMD, usb_serial.emergency_state.fast_cancel_line_number.load());   // it was handled

  host_write("G92 X7\n");                            // arrives before the host could see fast-cancel-done
  loop();                                            // advance() is held; end of this iteration prints done
  TEST_ASSERT_TRUE(cap().contains("fast-cancel-done"));
  TEST_ASSERT_FALSE(moves_should_stop());

  loop();                                            // now advance() runs the G92
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 7.0f, NATIVE_TO_LOGICAL(current_position.x, X_AXIS));  // G92 itself ran
  TEST_ASSERT_TRUE_MESSAGE(cap().contains("ok P"), "the G92 was executed but never acknowledged (ADVANCED_OK 'ok P.. B..' missing)");

  reset_machine();
}

//
// F3 (nesting property kept): when the cancel runs inside a handler, the reason must stay set
// until that handler has unwound (so nested moves/subcommands are still refused) and only then
// be finished by loop(). Passes on HEAD too; pins the property the fix must keep.
//
MARLIN_TEST(fastcmd, stop_reason_stays_set_until_interrupted_handler_unwinds) {
  reset_machine();
  fill_planner(400);
  isr().arm_on_stop = true;

  host_write("G1 X60 F3000\n");
  queue.get_available_commands();
  usb_serial.emergency_state.fast_cancel_line_number = EP_CMD_WITHOUT_LINE_NUMBER;   // host sent M10004
  queue.advance();                                   // G1 -> buffer_line() -> idle() -> fast_cancel(), nested

  TEST_ASSERT_EQUAL(EP_NO_CMD, usb_serial.emergency_state.fast_cancel_line_number.load());   // it was handled
  TEST_ASSERT_TRUE_MESSAGE(moves_should_stop(), "reason must survive the unwinding of the interrupted handler");
  TEST_ASSERT_FALSE_MESSAGE(cap().contains("fast-cancel-done"), "done must not be printed from inside the handler");
  TEST_ASSERT_FLOAT_WITHIN(0.01f, planner.get_axis_position_mm(X_AXIS), current_position.x);

  loop();                                            // reason stays set for this whole iteration
  TEST_ASSERT_TRUE(moves_should_stop());
  TEST_ASSERT_FALSE(cap().contains("fast-cancel-done"));
  loop();
  TEST_ASSERT_TRUE(cap().contains("fast-cancel-done"));
  TEST_ASSERT_FALSE(moves_should_stop());

  reset_machine();
}

//
// F4: GCodeQueue::clear() reset the partial-line length but not the parser state. If the
// cancel landed while the queue was skipping an end-of-line comment, the first line the host
// sent after "fast-cancel-done" was swallowed.
//
MARLIN_TEST(fastcmd, queue_clear_resets_partial_line_parser_state) {
  reset_machine();

  host_write("G92 X1 ;layer 3");                     // partial line, parser now in "drop until EOL"
  queue.get_available_commands();
  TEST_ASSERT_FALSE(queue.has_commands_queued());

  clear_queue_and_serial();                          // what fast_cancel()/fast_pause() do

  host_write("G92 X2\n");                            // first command after the cancel
  queue.get_available_commands();
  TEST_ASSERT_TRUE_MESSAGE(queue.has_commands_queued(), "first command after clear was dropped as comment tail");
  queue.clear();
}

//
// F4b: an injected command pending at cancel time is part of the cancelled job and must not
// survive clear() (has_commands_queued() would otherwise keep clear_queue_and_serial() spinning).
//
MARLIN_TEST(fastcmd, queue_clear_drops_injected_commands) {
  reset_machine();
  queue.inject(F("M114"));
  TEST_ASSERT_TRUE(queue.has_commands_queued());
  queue.clear();
  TEST_ASSERT_FALSE_MESSAGE(queue.has_commands_queued(), "injected command survived clear()");
}

//
// R1-04: fast_cancel() turns the heaters off but left wait_for_heatup set, so an M190 R / M109
// interrupted by the cancel kept waiting (bed cooling slope: minutes) and "fast-cancel-done"
// was deferred until it gave up.
//
MARLIN_TEST(fastcmd, fast_cancel_clears_wait_for_heatup) {
  reset_machine();
  isr().armed = true;

  wait_for_heatup = true;
  #if HAS_RESUME_CONTINUE
    wait_for_user = true;
  #endif
  fast_cancel();

  TEST_ASSERT_EQUAL(static_cast<uint8_t>(MoveStopReason::FastCancel), static_cast<uint8_t>(get_move_stop_reason()));
  TEST_ASSERT_FALSE_MESSAGE(wait_for_heatup, "fast_cancel() must release M109/M190 waits");
  #if HAS_RESUME_CONTINUE
    TEST_ASSERT_FALSE_MESSAGE(wait_for_user, "fast_cancel() must release M0/M1 waits");
  #endif

  reset_machine();
}

//
// Axis trust after an interrupted G28 (characterisation of the primitives the cleanup paths
// use). With HOME_AFTER_DEACTIVATE, axes_should_home()/G28 O/G29/G30/"G1 S" key off
// axes_trusted while the soft endstops key off axes_homed. set_axis_unhomed() (what HEAD's G28
// cancel cleanup called) leaves the axis trusted: G28 O would skip it although its soft
// endstops are already off. set_axis_untrusted() (what the cleanup now calls) forces the
// re-home and keeps "homed at least once" -- and the soft endstops -- intact.
//
MARLIN_TEST(fastcmd, interrupted_homing_marks_axis_untrusted_but_still_homed) {
  #if HAS_ENDSTOPS
    const main_axes_bits_t old_homed = axes_homed, old_trusted = axes_trusted;

    set_axis_homed(Z_AXIS);
    set_axis_trusted(Z_AXIS);
    set_axis_untrusted(Z_AXIS);                   // what the G28 / homeaxis() abort paths call
    TEST_ASSERT_TRUE(axis_should_home(Z_AXIS));   // G28 O re-homes it, G29/G30 refuse, "G1 S" skips it
    TEST_ASSERT_TRUE(axis_was_homed(Z_AXIS));     // still "homed at least once": soft endstops stay on
    TEST_ASSERT_FALSE(axis_is_trusted(Z_AXIS));

    set_axis_homed(Z_AXIS);
    set_axis_trusted(Z_AXIS);
    set_axis_unhomed(Z_AXIS);                     // what HEAD's G28 cleanup called
    TEST_ASSERT_FALSE(axis_was_homed(Z_AXIS));    // soft endstops off ...
    TEST_ASSERT_TRUE(axis_is_trusted(Z_AXIS));    // ... yet still "trusted":
    TEST_ASSERT_FALSE(axis_should_home(Z_AXIS));  // G28 O would not re-home it

    axes_homed = old_homed; axes_trusted = old_trusted;
  #endif
}

//
// Overlapping events: a pause arriving while a cancel is in progress (or vice versa) is the
// host's fault and is not handled; the error must say which two events overlapped.
//
MARLIN_TEST(fastcmd, overlapping_cancel_and_pause_report_both_events) {
  reset_machine();

  set_move_stop_reason(MoveStopReason::FastCancel);
  set_move_stop_reason(MoveStopReason::FastPause);
  TEST_ASSERT_TRUE_MESSAGE(cap().contains("Error: fast-pause during fast-cancel is not currently handled"),
                           "overlap error must name both events");
  TEST_ASSERT_EQUAL(static_cast<uint8_t>(MoveStopReason::FastPause), static_cast<uint8_t>(get_move_stop_reason()));

  cap().clear();
  set_move_stop_reason(MoveStopReason::None);       // finishing a stop is never an overlap
  set_move_stop_reason(MoveStopReason::FastCancel);
  TEST_ASSERT_FALSE(cap().contains("Error:"));

  reset_machine();
}

#if ENABLED(FWRETRACT)
//
// fwretract state after a cancel: G10 books current_retract/retracted before its E move is even
// planned. If that block is among the ones the cancel drops, the firmware keeps claiming a
// retract that never physically happened: resync_position_from_steppers() re-applies the offset
// to the logical E and the next G11 over-recovers it. A cancel aborts the print, so forget it.
//
MARLIN_TEST(fastcmd, fast_cancel_forgets_unexecuted_retract) {
  reset_machine();
  fwretract.reset_retract_state();
  #ifdef TBOX_ADV_AUTORETRACT
    fwretract.track_change(TBOX_ADV_AUTORETRACT_MAX_AMNT_CONSIDERED_RETRACTED);   // reset assumes fully retracted; G10 would be a no-op
  #endif
  TERN_(PREVENT_COLD_EXTRUSION, thermalManager.allow_cold_extrude = true);   // cold hotend here; M302 P1
  fill_planner(500, 1.0f, 1);                       // leave one slot for the retract block itself
  const float rl = fwretract.settings.retract_length;
  fwretract.retract(true);                          // books current_retract = retract_length and queues the E-only move
  TEST_ASSERT_FLOAT_WITHIN(0.001f, rl, fwretract.current_retract[active_extruder]);
  TEST_ASSERT_EQUAL_MESSAGE(0, planner.moves_free(), "retract block was not queued");
  isr().arm_on_stop = true;

  usb_serial.emergency_state.fast_cancel_line_number = EP_CMD_WITHOUT_LINE_NUMBER;
  run_gcode("G1 X80 F3000");                        // planner full -> nested fast_cancel(); the retract block is flushed
  TEST_ASSERT_TRUE(moves_should_stop());
  TEST_ASSERT_FALSE(planner.has_blocks_queued());

  // Steppers never moved (fake ISR): no retract happened. Nothing may claim otherwise.
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, fwretract.current_retract[active_extruder]);
  #ifdef TBOX_ADV_AUTORETRACT
    // ...except the physical tracker, which deliberately assumes "as retracted as we ever get" so
    // the cool-down/cancel retracts that follow can't stack up and lose the filament.
    TEST_ASSERT_TRUE(fwretract.retracted[active_extruder]);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, TBOX_ADV_AUTORETRACT_MAX_AMNT_CONSIDERED_RETRACTED, fwretract.get_retracted_amnt());
  #else
    TEST_ASSERT_FALSE(fwretract.retracted[active_extruder]);
  #endif
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, fwretract.current_hop);
  TEST_ASSERT_EQUAL_INT32_MESSAGE(stepper.position(E_AXIS), planner.position.e, "planner E must equal stepper E");
  TEST_ASSERT_FLOAT_WITHIN(0.001f, planner.get_axis_position_mm(E_AXIS), current_position.e);

  TERN_(PREVENT_COLD_EXTRUSION, thermalManager.allow_cold_extrude = false);
  reset_machine();
}
#endif // FWRETRACT

//
// Line-boundary hold mechanism: the ISR must only PARK at the boundary (keep returning nullptr,
// leave the ring alone) and main context drops the held blocks under stepper.suspend().
// Clearing from the ISR raced _buffer_steps(): a block being appended re-exposed already
// executed blocks with its stale head index.
//
MARLIN_TEST(fastcmd, isr_parks_at_line_boundary_and_main_context_clears) {
  reset_machine();
  fill_planner(600);                               // lines 600..614
  planner.hold_at_line_boundary();
  isr().armed = true;

  // Wait for the fake ISR to reach the first block (first-block delay) and park on it.
  for (int i = 0; i < 2000 && !planner.parked_at_line_boundary; i++) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  TEST_ASSERT_TRUE_MESSAGE(planner.parked_at_line_boundary, "ISR did not park at the line boundary");
  TEST_ASSERT_TRUE_MESSAGE(planner.has_blocks_queued(), "ISR must not clear the ring itself");
  TEST_ASSERT_EQUAL(BLOCK_BUFFER_SIZE - 1, planner.movesplanned());
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  TEST_ASSERT_EQUAL_MESSAGE(BLOCK_BUFFER_SIZE - 1, planner.movesplanned(), "parked ISR must not consume blocks");

  TEST_ASSERT_TRUE(planner.clear_held_blocks());
  TEST_ASSERT_FALSE(planner.has_blocks_queued());
  TEST_ASSERT_FALSE(planner.need_to_clear);
  TEST_ASSERT_FALSE(planner.parked_at_line_boundary);
  TEST_ASSERT_EQUAL_MESSAGE(600, planner.take_first_line_cleared(), "ISR must record the line it parked on");

  // Hold released: the next line is delivered again.
  xyze_pos_t p = current_position; p.x += 1;
  set_parser_line(700);
  TEST_ASSERT_TRUE(planner.buffer_line(p, 50.0f));
  set_parser_line(NO_LINE_NUMBER);
  for (int i = 0; i < 2000 && planner.has_blocks_queued(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  TEST_ASSERT_FALSE_MESSAGE(planner.has_blocks_queued(), "block after the released hold was never delivered");
  TEST_ASSERT_FALSE(planner.parked_at_line_boundary);

  reset_machine();
}

//
// Fast-pause rule 2: the steppers' line m finishes, the ISR parks at the next line, main drops
// everything behind m. The interrupted handler (line n > m) had its motion dropped before it ran,
// so its remaining motion is refused, its ok suppressed, and the host resumes at m+1.
//
MARLIN_TEST(fastcmd, fast_pause_with_lines_dropped_refuses_the_handler_and_resumes_after_executed_line) {
  reset_machine();
  isr().block_hold_us = 50000;                     // 50 ms per block: plenty of time to pause inside line 200
  isr().armed = true;
  fill_planner(200);                               // lines 200..214, planner full
  for (int i = 0; i < 2000 && planner.block_buffer_nonbusy == planner.block_buffer_tail; i++)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  TEST_ASSERT_EQUAL_MESSAGE(200, planner.last_line_number_processed(), "line 200 should be executing");

  host_write_numbered(1, "G1 X60 F3000");
  queue.get_available_commands();
  usb_serial.emergency_state.fast_pause_line_number = EP_CMD_WITHOUT_LINE_NUMBER;   // host sent M10005
  queue.advance();                                 // N1 G1 -> buffer_line() -> idle() -> fast_pause(), nested

  TEST_ASSERT_EQUAL(static_cast<uint8_t>(MoveStopReason::FastPause), static_cast<uint8_t>(get_move_stop_reason()));
  TEST_ASSERT_EQUAL_MESSAGE(200, planner.last_line_number_processed(), "m: the executing line finished, nothing else ran");
  TEST_ASSERT_TRUE_MESSAGE(fast_pause_refuses_motion(), "lines were dropped: the handler's motion must be refused");
  TEST_ASSERT_TRUE(moves_should_stop());
  TEST_ASSERT_FALSE_MESSAGE(cap().contains("ok N1"), "the refused line must not be acked");
  TEST_ASSERT_FALSE(planner.has_blocks_queued());
  // Position = true stop (fake steppers never move: 0), not the refused G1's X60.
  TEST_ASSERT_FLOAT_WITHIN(0.01f, planner.get_axis_position_mm(X_AXIS), current_position.x);
  TEST_ASSERT_EQUAL_INT32(0, planner.position.x);
  TEST_ASSERT_EQUAL(201, fast_pause_resume_line());

  loop_until_stop_finished();                      // handler unwound: synchronize, report, synced-after-stop
  TEST_ASSERT_TRUE_MESSAGE(cap().contains("first_line_cleared: 201"), "resume = executed line m + 1");
  TEST_ASSERT_TRUE(cap().contains("synced-after-stop"));
  TEST_ASSERT_EQUAL(static_cast<uint8_t>(MoveStopReason::None), static_cast<uint8_t>(get_move_stop_reason()));
  TEST_ASSERT_FALSE(moves_should_stop());

  reset_machine();
}

//
// Fast-pause rule 3 (nested): the planner only holds blocks of the handler's own line n (== m).
// The buffer runs dry without a boundary, nothing is dropped, so the handler finishes line n
// from the true position and acks it; the host resumes at n+1.
//
MARLIN_TEST(fastcmd, fast_pause_with_nothing_dropped_lets_the_handler_finish_its_line) {
  reset_machine();
  isr().block_hold_us = 50000;
  isr().armed = true;
  fill_planner(1, 1.0f, 0, true);                  // 15 blocks, all line 1 (earlier segments of N1), planner full
  for (int i = 0; i < 2000 && planner.block_buffer_nonbusy == planner.block_buffer_tail; i++)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  TEST_ASSERT_EQUAL(1, planner.last_line_number_processed());     // line 1 (== n) is executing

  host_write_numbered(1, "G1 X60 F3000");
  queue.get_available_commands();
  usb_serial.emergency_state.fast_pause_line_number = EP_CMD_WITHOUT_LINE_NUMBER;
  queue.advance();                                 // nested pause; ISR runs all of line 1, buffer dry, no clear

  TEST_ASSERT_EQUAL(static_cast<uint8_t>(MoveStopReason::FastPause), static_cast<uint8_t>(get_move_stop_reason()));
  TEST_ASSERT_FALSE_MESSAGE(fast_pause_refuses_motion(), "nothing was dropped: the handler must not be refused");
  TEST_ASSERT_FALSE(moves_should_stop());
  TEST_ASSERT_TRUE_MESSAGE(cap().contains("ok N1"), "the completed line must be acked by its own number");
  TEST_ASSERT_FALSE_MESSAGE(cap().contains("synced-after-stop"), "synced-after-stop must wait for the handler to unwind");
  TEST_ASSERT_EQUAL_INT32_MESSAGE(LROUND(60 * planner.settings.axis_steps_per_mm[X_AXIS]), planner.position.x,
                                  "the remaining segment must be planned from the true position");
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 60.0f, current_position.x);

  loop_until_stop_finished();
  TEST_ASSERT_TRUE_MESSAGE(cap().contains("first_line_cleared: 2"), "resume = n + 1");
  TEST_ASSERT_TRUE(cap().contains("synced-after-stop"));
  TEST_ASSERT_EQUAL(static_cast<uint8_t>(MoveStopReason::None), static_cast<uint8_t>(get_move_stop_reason()));
  TEST_ASSERT_FALSE(planner.has_blocks_queued());

  reset_machine();
}

//
// Fast-pause rule 3 (top level): pause arrives while idle after line 1 finished -> nothing to
// drop, no handler: resume = last processed line + 1.
//
MARLIN_TEST(fastcmd, fast_pause_while_idle_reports_the_next_line) {
  reset_machine();
  isr().armed = true;                              // everything queued is executed immediately

  host_write_numbered(1, "G1 X5 F3000");
  queue.get_available_commands();
  loop();                                          // N1 runs and is acked
  TEST_ASSERT_TRUE(cap().contains("ok N1"));
  for (int i = 0; i < 2000 && planner.has_blocks_queued(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  TEST_ASSERT_FALSE(planner.has_blocks_queued());  // the steppers finished line 1 before the pause arrives
  cap().clear();

  usb_serial.emergency_state.fast_pause_line_number = EP_CMD_WITHOUT_LINE_NUMBER;
  loop_until_stop_finished();                      // idle(): fast_pause() at top level; nothing to drop; finish
  TEST_ASSERT_TRUE_MESSAGE(cap().contains("first_line_cleared: 2"), "with nothing dropped, report last line + 1");
  TEST_ASSERT_TRUE(cap().contains("synced-after-stop"));
  TEST_ASSERT_EQUAL(static_cast<uint8_t>(MoveStopReason::None), static_cast<uint8_t>(get_move_stop_reason()));

  reset_machine();
}

//
// Fast-pause rule 4: a blocking wait (G4 dwell) aborts at once; the line did not complete, so
// its ok is suppressed and the host replays it: resume = n.
//
MARLIN_TEST(fastcmd, fast_pause_during_dwell_aborts_it_and_replays_the_line) {
  reset_machine();
  isr().armed = true;

  host_write_numbered(1, "G4 P2000");
  queue.get_available_commands();
  usb_serial.emergency_state.fast_pause_line_number = EP_CMD_WITHOUT_LINE_NUMBER;
  const millis_t t0 = millis();
  queue.advance();                                 // G4 -> dwell() -> idle() -> fast_pause() -> dwell aborts
  TEST_ASSERT_TRUE_MESSAGE(millis() - t0 < 1500, "dwell must abort immediately on pause");

  TEST_ASSERT_EQUAL(static_cast<uint8_t>(MoveStopReason::FastPause), static_cast<uint8_t>(get_move_stop_reason()));
  TEST_ASSERT_TRUE_MESSAGE(fast_pause_handler_interrupted(), "an aborted wait interrupts the handler");
  TEST_ASSERT_FALSE(fast_pause_refuses_motion());
  TEST_ASSERT_FALSE_MESSAGE(cap().contains("ok N1"), "a cut-short line must not be acked");
  TEST_ASSERT_EQUAL(1, fast_pause_resume_line());

  loop_until_stop_finished();
  TEST_ASSERT_TRUE_MESSAGE(cap().contains("first_line_cleared: 1"), "resume = the aborted line itself");
  TEST_ASSERT_TRUE(cap().contains("synced-after-stop"));
  TEST_ASSERT_EQUAL(static_cast<uint8_t>(MoveStopReason::None), static_cast<uint8_t>(get_move_stop_reason()));

  reset_machine();
}

//
// Fast-pause rule 4 (heat waits): fast_pause() releases wait_for_heatup like M108 and counts
// the M109/M190 line as interrupted (resume = n, ok suppressed).
//
MARLIN_TEST(fastcmd, fast_pause_releases_wait_for_heatup_and_replays_the_line) {
  reset_machine();
  set_parser_line(9);                              // the M109 "in flight"
  wait_for_heatup = true;

  fast_pause();
  TEST_ASSERT_FALSE_MESSAGE(wait_for_heatup, "fast_pause() must release M109/M190 waits");
  TEST_ASSERT_TRUE(fast_pause_handler_interrupted());
  TEST_ASSERT_EQUAL(9, fast_pause_resume_line());

  loop_until_stop_finished();
  TEST_ASSERT_TRUE(cap().contains("first_line_cleared: 9"));
  TEST_ASSERT_TRUE(cap().contains("synced-after-stop"));

  set_parser_line(NO_LINE_NUMBER);
  reset_machine();
}

#endif // TOYBOX_FAST_CMDS
