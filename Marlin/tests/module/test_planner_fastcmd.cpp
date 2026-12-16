/**
 * Unit tests for Planner::decelerate_and_flush() (TOYBOX_FAST_CMDS).
 *
 * The native build has no running stepper ISR, so the tests drive the planner directly:
 *  - planner.buffer_segment() builds a realistic block buffer (trapezoids, junction speeds)
 *  - stepper.block_phase_isr() emulates the ISR fetching the tail block (makes it "busy")
 *  - stepper.quick_stop() + pulse_phase_isr() releases it again
 */

#include "../test/unit_tests.h"

#if ENABLED(TOYBOX_FAST_CMDS)

#include <src/module/planner.h>
#include <src/module/stepper.h>
#include <src/module/motion.h>
#include <src/module/settings.h>
#include <src/MarlinCore.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>
#include <chrono>
#include <unistd.h>

namespace {

  // The LINUX HAL serial write() spins while its 128-byte TX ring is full and nothing drains it
  // in the test binary (no HAL main loop), so anything chatty (settings.reset()) would hang.
  // Drain and discard in a background thread, like HAL/LINUX/main.cpp does.
  void fc_start_serial_drain() {
    static bool started = false;
    if (started) return;
    started = true;
    setvbuf(stdout, nullptr, _IONBF, 0);
    std::thread([]{
      for (;;) {
        while (usb_serial.transmit_buffer.available()) (void)usb_serial.transmit_buffer.read();
        std::this_thread::sleep_for(std::chrono::microseconds(200));
      }
    }).detach();
    // A blocking wait on the (non-existent) stepper ISR would otherwise hang the run forever.
    std::thread([]{
      std::this_thread::sleep_for(std::chrono::seconds(60));
      printf("test_planner_fastcmd: watchdog expired, aborting hung test binary\n"); fflush(stdout);
      _exit(3);
    }).detach();
  }

  uint8_t fc_next(const uint8_t i) { return BLOCK_MOD(i + 1); }

  // Snapshot of a block for "untouched" comparisons (block_t is not copyable).
  struct fc_block_copy { uint8_t raw[sizeof(block_t)]; };
  fc_block_copy fc_snapshot(const block_t * const b) { fc_block_copy c; memcpy(c.raw, b, sizeof(block_t)); return c; }

  // Release whatever block the emulated ISR holds and wipe the planner back to a known state.
  void fc_reset() {
    fc_start_serial_drain();
    MYSERIAL1.host_connected = false;   // drop serial output instead of spinning on a full TX ring
    stepper.quick_stop();
    stepper.pulse_phase_isr();          // handles abort_current_block -> discard_current_block()
    planner.clear_block_buffer();       // nothing may be queued: no ISR drains it, and anything that synchronize()s would hang
    planner.cleaning_buffer_counter = 0;
    settings.reset();                   // default steps/mm, feedrates, accelerations
    planner.init();                     // clear buffer, position 0, previous speeds 0
    planner.cleaning_buffer_counter = 0;
    planner.delay_before_delivering = 0;
    xyze_pos_t origin; origin.reset();
    planner.set_position_mm(origin);
    planner.clear_block_buffer();       // set_position_mm with empty buffer doesn't queue a sync block
  }

  // Queue an X move of `mm` at `fr` mm/s. Returns true if a block was added.
  bool fc_move_x(const float mm, const feedRate_t fr, const PlannerHints &hints = PlannerHints()) {
    static float x = 0;
    if (planner.block_buffer_head == planner.block_buffer_tail && !stepper.is_block_busy(&planner.block_buffer[planner.block_buffer_tail]))
      x = planner.position.x * planner.mm_per_step[X_AXIS];
    x += mm;
    abce_pos_t target; target.reset(); target.x = x;
    const uint8_t head_before = planner.block_buffer_head;
    planner.buffer_segment(target, fr, 0, hints);
    return planner.block_buffer_head != head_before;
  }

  // Emulate the stepper ISR taking the tail block.
  block_t* fc_isr_take_block() {
    planner.delay_before_delivering = 0;
    stepper.block_phase_isr();
    block_t * const tail = &planner.block_buffer[planner.block_buffer_tail];
    return stepper.is_block_busy(tail) ? tail : nullptr;
  }

  float fc_total_kept_mm(const uint8_t from) {
    float mm = 0;
    for (uint8_t i = from; i != planner.block_buffer_head; i = fc_next(i))
      if (planner.block_buffer[i].is_move()) mm += planner.block_buffer[i].millimeters;
    return mm;
  }

  // Step rate (steps/s) a block physically ends at if the ISR follows its trapezoid.
  float fc_achievable_final_rate(block_t &b) {
    const float v0 = b.initial_rate;
    const float v_sq = v0 * v0 - 2.0f * float(b.acceleration_steps_per_s2) * float(b.step_event_count);
    return v_sq > 0 ? sqrtf(v_sq) : 0.0f;
  }

  // Verify the kept tail (from index `from`, excluding busy) is a consistent stop plan.
  void fc_assert_stop_plan(const uint8_t from) {
    block_t *prev_move = nullptr;
    for (uint8_t i = from; i != planner.block_buffer_head; i = fc_next(i)) {
      block_t &b = planner.block_buffer[i];
      TEST_ASSERT_FALSE_MESSAGE(b.flag.recalculate, "block left flagged recalculate");
      if (!b.is_move()) continue;
      if (prev_move) {
        // prev may enter no faster than it can slow down to this block's entry over its own length
        const float max_entry_sqr = b.entry_speed_sqr + 2.0f * prev_move->acceleration * prev_move->millimeters;
        TEST_ASSERT_TRUE_MESSAGE(prev_move->entry_speed_sqr <= max_entry_sqr * 1.001f + 1.0f, "entry speed not decelerable to next entry");
        // Trapezoid exit of prev must match this block's entry (rates)
        TEST_ASSERT_UINT32_WITHIN_MESSAGE(2, b.initial_rate, prev_move->final_rate, "junction rate step between kept blocks");
      }
      prev_move = &b;
    }
    TEST_ASSERT_NOT_NULL_MESSAGE(prev_move, "no kept move");
    // Last kept move must end at (near) standstill
    TEST_ASSERT_UINT32_WITHIN_MESSAGE(2, stepper.minimal_step_rate, prev_move->final_rate, "last kept block final_rate not minimal");
    TEST_ASSERT_TRUE_MESSAGE(prev_move->entry_speed_sqr <= 2.0f * prev_move->acceleration * prev_move->millimeters * 1.001f + 1.0f, "last kept block cannot stop within its length");
  }

} // namespace

MARLIN_TEST(planner_fastcmd, harness_sanity) {
  fc_reset();
  TEST_ASSERT_EQUAL(0, planner.movesplanned());
  for (int i = 0; i < 6; i++) TEST_ASSERT_TRUE(fc_move_x(2.0f, 200.0f));
  TEST_ASSERT_EQUAL(6, planner.movesplanned());
  block_t * const busy = fc_isr_take_block();
  TEST_ASSERT_NOT_NULL(busy);
  TEST_ASSERT_EQUAL(fc_next(planner.block_buffer_tail), planner.block_buffer_nonbusy);
  printf("busy: steps=%u init=%u nom=%u final=%u acc=%u mm=%.3f accel=%.1f entry2=%.1f\n",
    (unsigned)busy->step_event_count, (unsigned)busy->initial_rate, (unsigned)busy->nominal_rate, (unsigned)busy->final_rate,
    (unsigned)busy->acceleration_steps_per_s2, (double)busy->millimeters, (double)busy->acceleration, (double)busy->entry_speed_sqr);
  for (uint8_t i = planner.block_buffer_nonbusy; i != planner.block_buffer_head; i = fc_next(i)) {
    block_t &b = planner.block_buffer[i];
    printf("  blk[%u]: entry2=%.1f min2=%.1f max2=%.1f init=%u final=%u nom=%u steps=%u recalc=%d\n", i,
      (double)b.entry_speed_sqr, (double)b.min_entry_speed_sqr, (double)b.max_entry_speed_sqr,
      (unsigned)b.initial_rate, (unsigned)b.final_rate, (unsigned)b.nominal_rate, (unsigned)b.step_event_count, (int)b.flag.recalculate);
  }
  fc_reset();
}

// Busy tail cruising; the kept tail must bleed its speed to zero within accel limits.
MARLIN_TEST(planner_fastcmd, flush_with_busy_tail_plans_full_stop) {
  fc_reset();
  for (int i = 0; i < 10; i++) TEST_ASSERT_TRUE(fc_move_x(2.0f, 200.0f));
  block_t * const busy = fc_isr_take_block();
  TEST_ASSERT_NOT_NULL(busy);
  const fc_block_copy busy_before = fc_snapshot(busy);
  const uint8_t first_nonbusy = planner.block_buffer_nonbusy;
  const float carried_sqr = planner.block_buffer[first_nonbusy].entry_speed_sqr;

  planner.decelerate_and_flush();

  // Busy block untouched
  TEST_ASSERT_EQUAL_MEMORY(busy_before.raw, busy, sizeof(block_t));
  TEST_ASSERT_TRUE(planner.movesplanned() < 10);
  fc_assert_stop_plan(first_nonbusy);
  // First kept move still enters at the busy block's exit speed
  TEST_ASSERT_EQUAL_FLOAT(carried_sqr, planner.block_buffer[first_nonbusy].entry_speed_sqr);
  TEST_ASSERT_UINT32_WITHIN(2, busy->final_rate, planner.block_buffer[first_nonbusy].initial_rate);
  // Kept distance covers the stopping distance from the carried speed
  const float a = planner.block_buffer[first_nonbusy].acceleration;
  TEST_ASSERT_TRUE(fc_total_kept_mm(first_nonbusy) * 2.0f * a >= carried_sqr);
  printf("kept %u blocks, %.3f mm, carried %.1f mm/s\n", planner.movesplanned() - 1, (double)fc_total_kept_mm(first_nonbusy), (double)sqrtf(carried_sqr));
  fc_reset();
}

// Nothing busy (ISR between blocks / in first-block delay): the tail block is the first kept move.
MARLIN_TEST(planner_fastcmd, flush_with_nothing_busy) {
  fc_reset();
  for (int i = 0; i < 10; i++) TEST_ASSERT_TRUE(fc_move_x(2.0f, 200.0f));
  const uint8_t tail = planner.block_buffer_tail;
  planner.decelerate_and_flush();
  TEST_ASSERT_EQUAL(tail, planner.block_buffer_tail);
  TEST_ASSERT_TRUE(planner.movesplanned() >= 1);
  fc_assert_stop_plan(tail);
  fc_reset();
}

// Only the busy block exists: nothing to re-plan, nothing dropped, no flags.
MARLIN_TEST(planner_fastcmd, flush_with_only_busy_block) {
  fc_reset();
  TEST_ASSERT_TRUE(fc_move_x(20.0f, 200.0f));
  block_t * const busy = fc_isr_take_block();
  TEST_ASSERT_NOT_NULL(busy);
  const fc_block_copy before = fc_snapshot(busy);
  planner.decelerate_and_flush();
  TEST_ASSERT_EQUAL(1, planner.movesplanned());
  TEST_ASSERT_EQUAL_MEMORY(before.raw, busy, sizeof(block_t));
  fc_reset();
}

// A sync block right after the busy block, then moves: sync must be kept, never flagged.
MARLIN_TEST(planner_fastcmd, flush_with_sync_block_after_busy) {
  fc_reset();
  for (int i = 0; i < 3; i++) TEST_ASSERT_TRUE(fc_move_x(2.0f, 200.0f));
  block_t * const busy = fc_isr_take_block();
  TEST_ASSERT_NOT_NULL(busy);
  planner.buffer_sync_block(BLOCK_BIT_SYNC_POSITION);
  for (int i = 0; i < 8; i++) TEST_ASSERT_TRUE(fc_move_x(2.0f, 200.0f));
  // Re-order: we want busy, sync, moves... but the sync was queued after 2 moves; so instead
  // verify generic property: every kept sync block is unflagged and plan is consistent.
  const uint8_t first_nonbusy = planner.block_buffer_nonbusy;
  planner.decelerate_and_flush();
  for (uint8_t i = first_nonbusy; i != planner.block_buffer_head; i = fc_next(i))
    if (!planner.block_buffer[i].is_move()) TEST_ASSERT_FALSE(planner.block_buffer[i].flag.recalculate);
  fc_assert_stop_plan(first_nonbusy);
  fc_reset();
}

// Only sync blocks after the busy block: keep one, drop the rest, no recalculation.
MARLIN_TEST(planner_fastcmd, flush_with_only_sync_blocks_after_busy) {
  fc_reset();
  TEST_ASSERT_TRUE(fc_move_x(2.0f, 200.0f));
  block_t * const busy = fc_isr_take_block();
  TEST_ASSERT_NOT_NULL(busy);
  planner.buffer_sync_block(BLOCK_BIT_SYNC_POSITION);
  planner.buffer_sync_block(BLOCK_BIT_SYNC_POSITION);
  planner.buffer_sync_block(BLOCK_BIT_SYNC_POSITION);
  TEST_ASSERT_EQUAL(4, planner.movesplanned());
  planner.decelerate_and_flush();
  TEST_ASSERT_EQUAL(2, planner.movesplanned());
  TEST_ASSERT_FALSE(planner.block_buffer[planner.block_buffer_nonbusy].flag.recalculate);
  fc_reset();
}

// Sync block as the ISR's next block (tail, nothing busy) followed by moves.
MARLIN_TEST(planner_fastcmd, flush_with_sync_block_at_tail) {
  fc_reset();
  planner.position.x = 100;  // make the sync block carry a position
  planner.buffer_sync_block(BLOCK_BIT_SYNC_POSITION);
  for (int i = 0; i < 10; i++) TEST_ASSERT_TRUE(fc_move_x(2.0f, 200.0f));
  const uint8_t tail = planner.block_buffer_tail;
  TEST_ASSERT_FALSE(planner.block_buffer[tail].is_move());
  planner.decelerate_and_flush();
  TEST_ASSERT_EQUAL(tail, planner.block_buffer_tail);
  TEST_ASSERT_FALSE(planner.block_buffer[tail].flag.recalculate);
  fc_assert_stop_plan(tail);
  fc_reset();
}

// Calling it twice (second fast-cancel while the first stop is still executing) must stay consistent.
MARLIN_TEST(planner_fastcmd, flush_twice) {
  fc_reset();
  for (int i = 0; i < 12; i++) TEST_ASSERT_TRUE(fc_move_x(1.0f, 250.0f));
  TEST_ASSERT_NOT_NULL(fc_isr_take_block());
  const uint8_t first_nonbusy = planner.block_buffer_nonbusy;
  planner.decelerate_and_flush();
  const uint8_t head1 = planner.block_buffer_head;
  fc_assert_stop_plan(first_nonbusy);
  planner.decelerate_and_flush();
  TEST_ASSERT_EQUAL(head1, planner.block_buffer_head);
  fc_assert_stop_plan(first_nonbusy);
  fc_reset();
}

/**
 * The carried speed is NOT always entry_speed_sqr of the first kept move.
 *
 * When a block is added after its predecessor already became busy, recalculate_trapezoids()
 * takes the "planner fell behind" branch: the new block keeps entry_speed_sqr == min_entry_speed_sqr
 * (its minimum) but gets initial_rate = busy->final_rate so the ISR runs it continuously. If the
 * busy block was planned with a high exit (HINTS_SAFE_EXIT_SPEED from G2/G3 arcs), the first kept
 * move really starts at that high rate while entry_speed_sqr says "minimum".
 *
 * decelerate_and_flush() sizes the kept tail from entry_speed_sqr -> keeps far too little distance
 * -> the last kept block cannot reach zero -> abrupt stop (the skip this feature exists to prevent).
 */
MARLIN_TEST(planner_fastcmd, flush_uses_real_start_rate_when_planner_fell_behind) {
  fc_reset();
  const float arc_speed = 100.0f;
  PlannerHints hints;
  hints.safe_exit_speed_sqr = sq(arc_speed);   // "the arc continues at full speed"
  TEST_ASSERT_TRUE(fc_move_x(10.0f, arc_speed, hints));
  block_t * const busy = fc_isr_take_block();  // ISR starts the arc segment before the next one arrives
  TEST_ASSERT_NOT_NULL(busy);
  const float spmm = busy->steps_per_mm;
  TEST_ASSERT_FLOAT_WITHIN(spmm * 2, arc_speed * spmm, busy->final_rate);  // busy block really exits at arc speed

  for (int i = 0; i < 8; i++) TEST_ASSERT_TRUE(fc_move_x(0.5f, arc_speed, hints));
  const uint8_t first = planner.block_buffer_nonbusy;
  block_t &m1 = planner.block_buffer[first];
  // The "fell behind" state: initial_rate inherited from busy, entry_speed_sqr at the minimum.
  TEST_ASSERT_UINT32_WITHIN(2, busy->final_rate, m1.initial_rate);
  TEST_ASSERT_TRUE(m1.entry_speed_sqr < sq(arc_speed) * 0.1f);

  planner.decelerate_and_flush();

  const float real_start_sqr = sq(float(m1.initial_rate) / spmm);
  const float stop_mm = real_start_sqr / (2.0f * m1.acceleration);
  const float kept_mm = fc_total_kept_mm(first);
  printf("fell-behind: start %.1f mm/s, needs %.2f mm, kept %.2f mm\n", (double)sqrtf(real_start_sqr), (double)stop_mm, (double)kept_mm);
  TEST_ASSERT_TRUE_MESSAGE(kept_mm >= stop_mm * 0.99f, "kept tail shorter than the stopping distance from the real start rate");

  // And the last kept block must physically end near standstill
  block_t *last = nullptr;
  for (uint8_t i = first; i != planner.block_buffer_head; i = fc_next(i))
    if (planner.block_buffer[i].is_move()) last = &planner.block_buffer[i];
  TEST_ASSERT_NOT_NULL(last);
  const float end_rate = fc_achievable_final_rate(*last);
  printf("fell-behind: last kept block ends at %.0f steps/s (%.1f mm/s)\n", (double)end_rate, (double)(end_rate / spmm));
  TEST_ASSERT_TRUE_MESSAGE(end_rate <= 5.0f * spmm, "last kept block ends above 5 mm/s: abrupt stop");
  fc_reset();
}

/**
 * The kept tail is sized in whole blocks and the last kept block still runs its full length:
 * calculate_trapezoid_for_block() accelerates to nominal, cruises, and only pins the exit to
 * zero. A long travel kept as the last block therefore executes entirely (here 100 mm at full
 * speed) before the "fast" cancel completes, although the stopping distance is a few mm.
 * The last kept move must be shortened to the distance needed to stop from its entry speed.
 */
MARLIN_TEST(planner_fastcmd, flush_truncates_last_kept_block_to_stopping_distance) {
  fc_reset();
  TEST_ASSERT_TRUE(fc_move_x(2.0f, 200.0f));     // becomes busy
  TEST_ASSERT_TRUE(fc_move_x(1.0f, 200.0f));     // M1: too short to stop within
  TEST_ASSERT_TRUE(fc_move_x(100.0f, 200.0f));   // M2: long travel
  TEST_ASSERT_NOT_NULL(fc_isr_take_block());
  const uint8_t first = planner.block_buffer_nonbusy;
  const uint8_t head_before = planner.block_buffer_head;

  planner.decelerate_and_flush();

  TEST_ASSERT_EQUAL(head_before, planner.block_buffer_head);   // both M1 and M2 are needed
  fc_assert_stop_plan(first);
  block_t *last = nullptr;
  for (uint8_t i = first; i != planner.block_buffer_head; i = fc_next(i))
    if (planner.block_buffer[i].is_move()) last = &planner.block_buffer[i];
  TEST_ASSERT_NOT_NULL(last);
  const float stop_mm = last->entry_speed_sqr / (2.0f * last->acceleration);
  printf("truncate: last kept block %.2f mm, needs %.2f mm to stop from %.1f mm/s\n",
    (double)last->millimeters, (double)stop_mm, (double)sqrtf(last->entry_speed_sqr));
  TEST_ASSERT_TRUE_MESSAGE(last->millimeters <= stop_mm + 0.05f, "last kept block runs far beyond the stopping distance");
  // Shortened block must still be self-consistent for the ISR
  TEST_ASSERT_EQUAL_UINT32(last->step_event_count, last->steps.x);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, last->steps_per_mm, float(last->step_event_count) / last->millimeters);
  TEST_ASSERT_TRUE_MESSAGE(last->accelerate_before <= 1, "truncated block should not accelerate");
  TEST_ASSERT_TRUE_MESSAGE(fc_achievable_final_rate(*last) <= 10.0f * last->steps_per_mm, "truncated block does not end near standstill");
  fc_reset();
}

#endif // TOYBOX_FAST_CMDS
