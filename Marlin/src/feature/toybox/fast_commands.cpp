
#include "fast_commands.h"
#include "../../gcode/queue.h"
#include "../../MarlinCore.h"
#include "../../module/temperature.h"
#include "../../module/planner.h"
#include "../../module/motion.h"
#include "../../module/stepper.h"
#include "../../gcode/parser.h"
#if ENABLED(FWRETRACT)
  #include "../fwretract.h"
#endif

#if ENABLED(TOYBOX_FAST_CMDS) || HAS_FILAMENT_SENSOR
void clear_queue_and_serial(){
    do{
        SERIAL_IMPL.flush();
        for(auto i = 0; i < NUM_SERIAL; i++){
            while (SERIAL_IMPL.read(i) != -1) {
                // Just ignore
            }
        }
        queue.clear(); // empty the queue
        queue.get_available_commands(); // refill the queue from serial
    } while (queue.has_commands_queued());
}
#endif

#if HAS_FILAMENT_SENSOR
// on_filament_runout() spends ~1 s in idle() before it clears anything, so a fast-cancel/pause
// can arrive in the middle of it (and vice versa). Neither combination is handled; report it.
static bool runout_handling_in_progress = false;

static void report_overlap_with_runout(FSTR_P const event) {
  if (runout_handling_in_progress)
    SERIAL_ECHOLN(F("Error: "), event, F(" during filament runout is not currently handled"));
}
#endif

#if ENABLED(TOYBOX_FAST_CMDS) || HAS_FILAMENT_SENSOR
/**
 * Wait for the line-boundary hold (planner.hold_at_line_boundary(), set by the caller) to take
 * effect, then drop everything queued behind the line the steppers were executing.
 *
 * The ISR finishes the current line and parks at the first block of the next one
 * (Planner::get_current_block); the ring is then cleared here, in main context, under
 * stepper.suspend(). Bounded: the executing line may legitimately take seconds, so progress is
 * "tail moved or tail busy"; a full second without progress while not parked means the ISR is
 * dead and we force-stop like fast_cancel() does (position untrusted, host gets an error).
 * On return the planner is empty and current_position == planner.position == stepper counts.
 * Returns true if queued blocks were dropped (parked at a boundary, or force-stopped).
 */
static bool wait_for_line_boundary_and_clear() {
  constexpr millis_t STALL_TIMEOUT_MS = 1000UL;

  uint8_t last_tail = planner.block_buffer_tail;
  millis_t last_progress_ms = millis();
  bool forced = false;

  while (planner.has_blocks_queued() && !planner.parked_at_line_boundary) {
    idle();
    const uint8_t tail = planner.block_buffer_tail;
    const bool tail_busy = stepper.is_block_busy(&planner.block_buffer[tail]);
    if (tail != last_tail || tail_busy) {
      last_tail = tail;
      last_progress_ms = millis();
      continue;
    }
    if (ELAPSED(millis(), last_progress_ms + STALL_TIMEOUT_MS)) {
      SERIAL_ERROR_MSG("fast-cmd: planner-stalled-force-stop");
      planner.quick_stop();
      set_all_untrusted();
      while (planner.cleaning_buffer_counter) idle();
      forced = true;
      break;
    }
  }

  bool dropped = forced;
  if (!forced) dropped = planner.clear_held_blocks();   // parked at the boundary, or nothing left to drop
  else planner.release_line_boundary_hold();
  // Planner::position / current_position were planned ahead of the dropped blocks; the steppers
  // stopped at the end of the last executed line. Adopt that.
  resync_position_from_steppers();
  return dropped;
}

// Line to rewind to after a hold that dropped blocks: the executed line m + 1 (modulo the host's
// line-number modulus); if m is unnumbered, the line the ISR parked on.
static long resume_line_after_drop() {
  const long parked_on = planner.take_first_line_cleared();
  const long m = planner.last_line_number_processed();
  if (m == NO_LINE_NUMBER) return parked_on;
  return long((uint32_t(m) + 1) % queue.get_line_number_modulus());
}
#endif

#if ENABLED(TOYBOX_FAST_CMDS)

/**
 * planner.synchronize() with a stall guard.
 *
 * synchronize() spins until the block buffer is empty and trusts the stepper ISR to get it
 * there. If the ISR stops taking blocks, the spin never ends and the machine is stuck
 * mid-cancel with the host waiting on "fast-cancel-done". This version watches for progress
 * and, if there is none, force-stops so the host gets an error and a recoverable machine.
 */
static void synchronize_or_force_stop() {
  // A sync block at the tail is consumed within one ISR tick and the first-block delay is
  // ~100 ms, so a tail that is neither busy nor advancing for a full second is stuck for good.
  constexpr millis_t STALL_TIMEOUT_MS = 1000UL;

  uint8_t last_tail = planner.block_buffer_tail;
  millis_t last_progress_ms = millis();

  while (planner.busy()) {
    idle();

    // Progress = the tail index moved, or the ISR currently owns the tail block (a long move
    // legitimately sits at the same index for many seconds while it executes).
    // busy() is also true while cleaning_buffer_counter runs down after a quick_stop with
    // nothing queued; that resolves on its own and must not count as a stall.
    const uint8_t tail = planner.block_buffer_tail;
    const bool tail_busy = stepper.is_block_busy(&planner.block_buffer[tail]);
    if (!planner.has_blocks_queued() || tail != last_tail || tail_busy) {
      last_tail = tail;
      last_progress_ms = millis();
      continue;
    }

    if (ELAPSED(millis(), last_progress_ms + STALL_TIMEOUT_MS)) {
      SERIAL_ERROR_MSG("fast-cmd: planner-stalled-force-stop");
      // quick_stop() drops the buffer and halts the ISR with no deceleration ramp, so steps can
      // be lost and the stepper counts can no longer be believed. Marking the axes untrusted
      // forces a G28 before the host can move again, instead of printing from a wrong position.
      planner.quick_stop();
      set_all_untrusted();
      // quick_stop() also makes the planner silently drop every new move for ~1 s
      // (cleaning_buffer_counter). Wait that out so "fast-cancel-done" isn't sent while the
      // host's first move after the error would be lost.
      while (planner.cleaning_buffer_counter) {
        idle();
      }
      break;
    }
  }
}

/**
 * Finish the current *block* then decelerate as fast as possible. Position continues to
 * be known, but we may be stopping mid-command.
 *
 * Clear all previously queued commands.
 *
 * If we're here, the ESP32 shouldn't be sending any further commands until it receives
 * the message "fast-cancel-done"
 */
void fast_cancel(){
    TERN_(TOYBOX_DEBUG_FAST_CMDS, SERIAL_ECHOLNPGM(">> Fast Cancel"));
    TERN_(HAS_FILAMENT_SENSOR, report_overlap_with_runout(F("fast-cancel")));
    set_move_stop_reason(MoveStopReason::FastCancel);
    planner.release_line_boundary_hold();   // a pause's hold in progress would keep the ISR parked below
    planner.clear_cleared_lines();
    // Release any blocking wait (M109/M190 R, M0/M1, M226 ...) so the interrupted command unwinds
    // and loop() can print "fast-cancel-done" promptly, the same way M108 does. M190 R with
    // the heaters just turned off would otherwise wait for the bed's cooling slope (minutes).
    wait_for_heatup = false;
    #if HAS_RESUME_CONTINUE
      wait_for_user = false;
    #endif
    planner.decelerate_and_flush();
    clear_queue_and_serial();
    synchronize_or_force_stop();
    planner.clear_cleared_lines();
    // The print is aborted and the retract/hop blocks that fwretract already booked may have been
    // among the dropped ones; a stale current_retract/current_hop would be re-applied by the
    // resync below (phantom logical E / Z) and over-recovered by the next G11. Forget them, but
    // keep treating the filament as (fully) retracted: whatever did execute is still physical.
    TERN_(FWRETRACT, fwretract.reset_retract_state());
    resync_position_from_steppers();   // current_position was planned ahead of the flushed buffer; adopt the true stop
    thermalManager.disable_all_heaters();
}

/**
 * Fast-pause state machine ("stop as soon as possible, but never part-way through a line; the
 * host must know exactly where to resume").
 *
 *   m = the line the steppers were executing when the pause arrived (planner.last_line_number_processed())
 *   n = the line of the G-code handler the pause ran nested in (parser.get_line_number(); at top
 *       level: the last processed command), n >= m
 *
 *   1. fast_pause(): reason = FastPause, release any heat wait (wait_for_heatup = false), hold
 *      at the line boundary, clear queue + serial, wait: the ISR finishes m and parks at the
 *      first block of a different line (commit 13), main drops the held blocks and resyncs.
 *        clear_happened = blocks were dropped (lines m+1.. incl. any of n already queued)
 *      Then control returns into the interrupted handler.
 *   2. clear_happened  -> n > m and n's motion was (partly) dropped before it ran: every further
 *      buffer_line()/plan_arc()/G0_G1 of the handler is refused (moves_should_stop() ==
 *      fast_pause_refuses_motion()), position stays the true stop (prepare_line_to_destination
 *      re-adopts it), the handler's ok is suppressed.          resume = m + 1
 *   3. !clear_happened -> the buffer ran dry: n == m, or n is the only line being buffered. The
 *      handler finishes line n completely from the true position and acks it ("ok N<n>").
 *                                                                resume = n + 1
 *   4. A blocking wait of the handler (dwell(), M109/M190, softWaitForTemp) aborts at once
 *      (wait_aborted). The line did not complete: ok suppressed.  resume = n
 *      "handler interrupted" = clear_happened || wait_aborted.
 *   5. loop() -> finish_move_stop() -> fast_pause_finish(), once the handler unwound:
 *      planner.synchronize(), "first_line_cleared: <resume>", "synced-after-stop", reason = None.
 *      The host sends M110 and resumes from <resume>.
 */
struct FastPauseState {
  long handler_line = NO_LINE_NUMBER;   // n
  bool clear_happened = false;          // rule 2
  bool wait_aborted = false;            // rule 4
  void reset() { handler_line = NO_LINE_NUMBER; clear_happened = wait_aborted = false; }
};
static FastPauseState pause_state;

static bool fast_pause_pending() {
  return get_move_stop_reason() == MoveStopReason::FastPause;
}

bool fast_pause_refuses_motion()      {
  return fast_pause_pending() && pause_state.clear_happened;
}

bool fast_pause_handler_interrupted() {
  return fast_pause_pending() && (pause_state.clear_happened || pause_state.wait_aborted);
}

bool fast_cmd_abort_wait() {
  if (moves_should_stop()) return true;         // cancel, or pause after a clear
  if (fast_pause_pending()) {                   // rule 4: the wait is cut short, the line did not complete
    pause_state.wait_aborted = true;
    return true;
  }
  return false;
}

long fast_pause_resume_line() {
  if (pause_state.clear_happened) return resume_line_after_drop();                       // m + 1
  const long n = pause_state.handler_line;
  if (n == NO_LINE_NUMBER) return NO_LINE_NUMBER;                                         // host not using line numbers
  if (pause_state.wait_aborted) return n;                                                  // replay the cut-short line
  return long((uint32_t(n) + 1) % queue.get_line_number_modulus());                        // n finished and was acked
}

void fast_pause(){
    TERN_(HAS_FILAMENT_SENSOR, report_overlap_with_runout(F("fast-pause")));
    set_move_stop_reason(MoveStopReason::FastPause);
    TERN_(TOYBOX_DEBUG_FAST_CMDS, SERIAL_ECHOLNPGM(">> Fast Pause"));
    pause_state.reset();
    pause_state.handler_line = parser.get_line_number();
    if (wait_for_heatup) {                 // M109/M190 in progress: cut it short (rule 4), like M108
      wait_for_heatup = false;
      pause_state.wait_aborted = true;
    }
    planner.hold_at_line_boundary();       // ISR: finish line m, park before the next one
    clear_queue_and_serial();
    pause_state.clear_happened = wait_for_line_boundary_and_clear();
    // first_line_cleared / synced-after-stop are printed by loop() once the handler unwound.
}

void fast_pause_finish() {
    planner.synchronize();                 // rule 3: let line n run out
    if (!fast_pause_pending()) return;     // a cancel arrived inside synchronize(): it owns the reason now
    planner.report_first_line_cleared(fast_pause_resume_line());
    planner.clear_cleared_lines();
    SERIAL_ECHOLNPGM("synced-after-stop"); // tell ESP32 it's okay to start sending commands again
    pause_state.reset();
    set_move_stop_reason(MoveStopReason::None);
}

#endif // TOYBOX_FAST_CMDS

#if HAS_FILAMENT_SENSOR
void on_filament_runout(){
    SERIAL_ECHO_MSG("filament_runout");
    report_overlap_with_runout(F("filament runout"));
    #if ENABLED(TOYBOX_FAST_CMDS)
      if (moves_should_stop())
        SERIAL_ECHOLN(F("Error: filament runout during "), move_stop_reason_name(get_move_stop_reason()), F(" is not currently handled"));
    #endif
    runout_handling_in_progress = true;
    planner.hold_at_line_boundary();   // ISR: finish this line, park before the next one

    millis_t start = millis();
    // Give ESP32 a chance to stop sending commands.
    while(millis() - start < 1000) {
        idle();
    }
    clear_queue_and_serial();

    if (wait_for_line_boundary_and_clear())   // same mechanism as fast_pause()
      planner.report_first_line_cleared(resume_line_after_drop());
    runout_handling_in_progress = false;
    // SERIAL_ECHO_MSG("synchronized planner after runout event");
}
#endif // HAS_FILAMENT_SENSOR