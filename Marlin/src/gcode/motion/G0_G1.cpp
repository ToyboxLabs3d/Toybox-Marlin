/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2020 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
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

#include "../gcode.h"
#include "../../module/motion.h"

#include "../../MarlinCore.h"

#if ALL(FWRETRACT, FWRETRACT_AUTORETRACT)
  #include "../../feature/fwretract.h"
#endif

#include "../../sd/cardreader.h"

#if ENABLED(NANODLP_Z_SYNC)
  #include "../../module/planner.h"
#endif

#if ENABLED(SOVOL_SV06_RTS)
  #include "../../lcd/sovol_rts/sovol_rts.h"
#endif

extern xyze_pos_t destination;

#if ENABLED(VARIABLE_G0_FEEDRATE)
  feedRate_t fast_move_feedrate = MMM_TO_MMS(G0_FEEDRATE);
#endif

/**
 * G0, G1: Coordinated movement of X Y Z E axes
 *
 * Toybox Alex: Additional params:
 * L min desired X move amount (a minimum delta in a direction dictated by the sign. overrides normal X move calculation)
 * M min desired Y move amount (a minimum delta in a direction dictated by the sign. overrides normal Y move calculation)
 * N min desired Z move amount (a minimum delta in a direction dictated by the sign. overrides normal Z move calculation)

 * P min desired X abs position (overrides normal X move calculation if necessary)
 * Q min desired Y abs position (overrides normal Y move calculation if necessary)
 * R min desired Z abs position (overrides normal Z move calculation if necessary)
 */
void GcodeSuite::G0_G1(TERN_(HAS_FAST_MOVES, const bool fast_move/*=false*/)) {
  #if ENABLED(NO_MOTION_BEFORE_HOMING)
    // Toybox Alex: only require homing for the axes this move actually touches. Stock
    // MOTION_CONDITIONS checks every axis, which also refuses E-only moves (filament
    // load/unload, retracts) whenever XYZ were disabled and are untrusted.
    if (!IsRunning()) return;
    main_axes_bits_t moved_axes = 0;
    if (parser.seen_test('X') || parser.seenval('L') || parser.seenval('P')) SBI(moved_axes, X_AXIS);
    if (parser.seen_test('Y') || parser.seenval('M') || parser.seenval('Q')) SBI(moved_axes, Y_AXIS);
    if (parser.seen_test('Z') || parser.seenval('N') || parser.seenval('R')) SBI(moved_axes, Z_AXIS);
    // S (safe mode) already skips untrusted axes on its own, so a safe move with a mix of
    // trusted/untrusted axes must still move the trusted ones instead of being refused whole.
    if (moved_axes && !parser.boolval('S') && homing_needed_error(moved_axes)) return;
  #else
    if (!MOTION_CONDITIONS) return;
  #endif

  #if ENABLED(TOYBOX_FAST_CMDS)
    // A fast-cancel is in progress; return before mutating any retract/hop state for a move we won't run.
    if(moves_should_stop()){
      return;
    }
  #endif

  TERN_(FULL_REPORT_TO_HOST_FEATURE, set_and_report_grblstate(M_RUNNING));

  #ifdef G0_FEEDRATE
    feedRate_t old_feedrate;
    #if ENABLED(VARIABLE_G0_FEEDRATE)
      if (fast_move) {
        old_feedrate = feedrate_mm_s;             // Back up the (old) motion mode feedrate
        feedrate_mm_s = fast_move_feedrate;       // Get G0 feedrate from last usage
      }
    #endif
  #endif

  get_destination_from_command();                 // Get X Y [Z[I[J[K]]]] [E] F (and set cutter power)

  #ifdef G0_FEEDRATE
    if (fast_move) {
      #if ENABLED(VARIABLE_G0_FEEDRATE)
        fast_move_feedrate = feedrate_mm_s;       // Save feedrate for the next G0
      #else
        old_feedrate = feedrate_mm_s;             // Back up the (new) motion mode feedrate
        feedrate_mm_s = MMM_TO_MMS(G0_FEEDRATE);  // Get the fixed G0 feedrate
      #endif
    }
  #endif


  #if ALL(FWRETRACT, FWRETRACT_AUTORETRACT)

    const float echange = destination.e - current_position.e;
    const bool is_retract = echange < 0.0f;
    const bool is_emove = echange != 0.0f;
    // Toybox Alex: L M N / P Q R also command X/Y/Z motion, so a move carrying any of
    // them is NOT an E-only move (otherwise autoretract converts it to G10/G11 and
    // returns before the min-move block, silently dropping the XYZ part).
    const bool is_only_emove = is_emove && !parser.seen(STR_AXES_MAIN) && !parser.seen("LMNPQR");

    #ifdef TBOX_ADV_AUTORETRACT
    bool need_to_track = is_emove;
    #endif

    if (MIN_AUTORETRACT <= MAX_AUTORETRACT) {
      // When M209 Autoretract is enabled, convert E-only moves to firmware retract/recover moves
      if (fwretract.autoretract_enabled && is_only_emove) {
        // Handle E-only moves

        if ( WITHIN(ABS(echange), MIN_AUTORETRACT, MAX_AUTORETRACT)) {
          // E-only move, handled by (advanced) autoretract.

          #ifdef TBOX_ADV_AUTORETRACT
          if(fwretract.in_advanced_autoretract_mode()){
            #if ENABLED(TOYBOX_DEBUG_FWRETRACT)
              SERIAL_ECHOLNPGM("G0_G1() e_only move. clamping");
            #endif
            fwretract.clamp_move();
            need_to_track = false;
          } else
          #endif
          {
            current_position.e = destination.e;       // Hide a G1-based retract/recover from calculations
            sync_plan_position_e();                   // AND from the planner
            // SERIAL_ECHOLNPGM("G0_G1() converting to G10/G11. is_retract: ", AS_DIGIT(is_retract), " echange: ", echange);
            fwretract.retract(is_retract); // convert to G10/G11
            return;
          }


        }
      }
      #ifdef TBOX_ADV_AUTORETRACT
      else if (fwretract.in_advanced_autoretract_mode() && is_emove && is_retract && WITHIN(ABS(echange), MIN_AUTORETRACT, MAX_AUTORETRACT)){
        // SERIAL_ECHOLNPGM("G0_G1() e_move but not e_only_move retract move. clamping");
        fwretract.clamp_move();
        need_to_track = false;
      }
      #endif
    }

    #ifdef TBOX_ADV_AUTORETRACT
      if(need_to_track){
        fwretract.track_change(echange);
      }
    #endif

  #endif // FWRETRACT

  // -- Toybox Alex: min move and safe move feature

  const bool safe_mode = parser.boolval('S'); // don't move if not homed, clamp to safe range (no grinding). S / S1 = on, S0 = off
  const char axes[] = { 'X', 'Y', 'Z'}; // indecies have to match the rest of this program
  const char min_delta_flags[] = { 'L', 'M', 'N'}; // minimum move deltas (can be positive or negative), will override the X,Y,Z flags if needed.
  const char min_pos_flags[] = { 'P', 'Q', 'R'}; // minimum absolute positions, will override the X,Y,Z flags if needed.

  for (uint8_t i = 0; i < COUNT(axes); i++) {
    const bool seen_min_delta_pos = parser.seenval(min_delta_flags[i]);
    const bool seen_min_abs_pos = parser.seenval(min_pos_flags[i]);
    if(!seen_min_delta_pos && !seen_min_abs_pos && !parser.seen(axes[i])) {
      continue;
    }
    if(seen_min_delta_pos + seen_min_abs_pos > 1) {
      SERIAL_ECHOLNPGM("Error: G0/G1 min move and min pos cannot be used together. Axis: ", C(axes[i]));
      destination[i] = current_position[i]; // ambiguous request: don't move this axis at all
      continue;
    }
    if (seen_min_delta_pos){
      const float min_move = parser.linearval(min_delta_flags[i]); // min move value ie: L, M, or N (relative)

      // destination previously intted according to X/Y/Z values and current abs/rel positioning mode
      if ((min_move > 0.0f && (destination[i] - current_position[i]) < min_move)
          || (min_move < 0.0f && (destination[i] - current_position[i]) > min_move)) {
        destination[i] = current_position[i] + min_move;
      }
    }else if (seen_min_abs_pos) {
      // P/Q/R are absolute positions in logical (workspace) coordinates, like X/Y/Z.
      // destination[] is in native space (see get_destination_from_command()), so convert first.
      const float min_pos = LOGICAL_TO_NATIVE(parser.linearval(min_pos_flags[i]), i); // min abs pos value ie: P, Q, or R
      if(axis_is_trusted((AxisEnum)i)){
        destination[i] = _MAX(destination[i], min_pos);
      }else{
        // Position is unknown, so an absolute minimum can only be applied conservatively:
        // never raise the floor above the (believed) current position. Same rule for X, Y and Z.
        // The safe-mode (S) check below still applies: with S an untrusted axis does not move.
        destination[i] = _MAX(destination[i], _MIN(current_position[i], min_pos) );
      }
    }
    if (safe_mode){
      #if !ENABLED(MAX_SOFTWARE_ENDSTOPS) || !ENABLED(MIN_SOFTWARE_ENDSTOPS)
        SERIAL_ECHOLNPGM("Error: G0/G1 safe move feature requires software endstops to be enabled. Ignoring safe move for axis ", C(axes[i]));
        destination[i] = current_position[i];
      #else
        // Move should be clamped by software endstops elsewhere. We just need to make sure the axis is homed.
        // Toybox Alex: hmmm what made me think this ^^^^?
        if (!axis_is_trusted((AxisEnum)i)) {
          SERIAL_ECHOLNPGM("Warning: G0/G1 safe mode feature requires axis ", C(axes[i]), " to be homed and trusted. Skipping.");
          destination[i] = current_position[i];
        }
      #endif
    }
  }

  #if ANY(IS_SCARA, POLAR)
    fast_move ? prepare_fast_move_to_destination() : prepare_line_to_destination();
  #else
    prepare_line_to_destination();
  #endif

  #ifdef G0_FEEDRATE
    // Restore the motion mode feedrate
    if (fast_move) feedrate_mm_s = old_feedrate;
  #endif

  #if ENABLED(NANODLP_Z_SYNC)
    #if ENABLED(NANODLP_ALL_AXIS)
      #define _MOVE_SYNC parser.seenval('X') || parser.seenval('Y') || parser.seenval('Z')  // For any move wait and output sync message
    #else
      #define _MOVE_SYNC parser.seenval('Z')  // Only for Z move
    #endif
    if (_MOVE_SYNC) {
      planner.synchronize();
      SERIAL_ECHOLNPGM(STR_Z_MOVE_COMP);
    }
    TERN_(FULL_REPORT_TO_HOST_FEATURE, set_and_report_grblstate(M_IDLE));
  #else
    TERN_(FULL_REPORT_TO_HOST_FEATURE, report_current_grblstate_moving());
  #endif

  TERN_(SOVOL_SV06_RTS, RTS_PauseMoveAxisPage());
}
