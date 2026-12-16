
#include "fast_commands.h"
#include "../../gcode/queue.h"
#include "../../MarlinCore.h"
#include "../../module/temperature.h"
#include "../../module/planner.h"
#include "../../module/motion.h"
#include "../../module/stepper.h"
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
 */
static void wait_for_line_boundary_and_clear() {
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

  if (!forced) planner.clear_held_blocks();   // parked at the boundary, or nothing left to drop
  else planner.release_line_boundary_hold();
  // Planner::position / current_position were planned ahead of the dropped blocks; the steppers
  // stopped at the end of the last executed line. Adopt that.
  resync_position_from_steppers();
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
 * INCOMPLETE
 *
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
    // resync below (phantom logical E / Z) and over-recovered by the next G11. Forget them first.
    TERN_(FWRETRACT, fwretract.reset_retract_state());
    resync_position_from_steppers();   // current_position was planned ahead of the flushed buffer; adopt the true stop
    thermalManager.disable_all_heaters();
}

/**
 * NOT WORKING
 *
 * Finish the current *line* then decelerate as fast as possible. Position continues to
 * be known, and the last completed line will be reported to the ESP32.
 *
 * Clear all previously queued commands.
 *
 * If we're here, the ESP32 shouldn't be sending any further commands until it receives
 * the message "synced-after-stop"
 */
void fast_pause(){
    TERN_(HAS_FILAMENT_SENSOR, report_overlap_with_runout(F("fast-pause")));
    set_move_stop_reason(MoveStopReason::FastPause);
    TERN_(TOYBOX_DEBUG_FAST_CMDS, SERIAL_ECHOLNPGM(">> Fast Pause"));
    planner.hold_at_line_boundary();   // ISR: finish this line, park before the next one
    clear_queue_and_serial();
    wait_for_line_boundary_and_clear();
    planner.process_cleared_lines();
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

    wait_for_line_boundary_and_clear();   // same mechanism as fast_pause()
    planner.process_cleared_lines();
    runout_handling_in_progress = false;
    // SERIAL_ECHO_MSG("synchronized planner after runout event");
}
#endif // HAS_FILAMENT_SENSOR