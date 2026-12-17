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

#include "../../../inc/MarlinConfig.h"

#if SAVED_POSITIONS

#include "../../gcode.h"
#include "../../../module/motion.h"
#include "../../../module/temperature.h"
#include "../../../module/planner.h"

#define DEBUG_OUT ENABLED(SAVED_POSITIONS_DEBUG)
#include "../../../core/debug_out.h"

bool report_stored_position(const uint8_t slot) {
  if (!did_save_position[slot]) return false;
  const xyze_pos_t &pos = stored_position[slot];
  SERIAL_ECHO(STR_SAVED_POSITION, slot, C(':'));
  #if NUM_AXES
    SERIAL_ECHOPGM_P(
      LIST_N(DOUBLE(NUM_AXES),
        SP_X_LBL, pos.x, SP_Y_LBL, pos.y, SP_Z_LBL, pos.z,
        SP_I_LBL, pos.i, SP_J_LBL, pos.j, SP_K_LBL, pos.k,
        SP_U_LBL, pos.u, SP_V_LBL, pos.v, SP_W_LBL, pos.w
      )
    );
  #endif
  #if HAS_EXTRUDERS
    SERIAL_ECHOPGM_P(SP_E_LBL, pos.e);
  #endif
  SERIAL_EOL();
  return true;
}

/**
 * G60: Saved Positions
 *
 *   S<slot> - Save to a memory slot. (default 0)
 *   Q<slot> - Restore from a memory slot. (default 0)
 *   D<slot> - Delete a memory slot. With no number, delete all.
 */
void GcodeSuite::G60() {
  // With no parameters report any saved positions
  if (!parser.seen_any()) {
    uint8_t count = 0;
    for (uint8_t s = 0; s < SAVED_POSITIONS; ++s)
      if (report_stored_position(s)) ++count;
    if (!count) SERIAL_ECHOLNPGM("No Saved Positions");
    return;
  }

  // Only one of these parameters is permitted
  const uint8_t seenD = parser.seen_test('D'),
                seenQ = parser.seen_test('Q'),
                seenS = parser.seen_test('S');
  if (seenD + seenQ + seenS > 1) return;

  // G60 D : Delete all saved positions
  if (seenD && !parser.seenval('D')) {
    did_save_position.reset();
    return;
  }

  // G60 Dn / Q / S : Get the slot value
  const uint8_t slot = parser.byteval(seenD ? 'D' : seenQ ? 'Q' : 'S');

  // G60 Q : Redirect to G61(slot)
  if (seenQ) return G61(slot);

  // Valid slot number?
  if (SAVED_POSITIONS < 256 && slot >= SAVED_POSITIONS) {
    SERIAL_ERROR_MSG(STR_INVALID_POS_SLOT STRINGIFY(SAVED_POSITIONS));
    return;
  }

  // G60 Dn
  if (seenD) {
    SERIAL_ECHOLNPGM(STR_SAVED_POSITION, slot, ": DELETED");
    did_save_position.clear(slot);
    return;
  }

  // G60 S
  stored_position[slot] = current_position;


  // Toybox Alex: The original code didn't handle the case where the current retract was non-zero correctly.
  // We're saving the current planner E position. We have to unapply the modifiers since they will
  // be automatically reapplied when restored later.
  // get_axis_position_mm() is the *live stepper* position. It is only the position the planner will
  // end at once the buffer has drained (e.g. after a fast-pause dropped the remaining blocks). While
  // moves are still queued it is a mid-move value, so use the planner's end position instead.
  // Never use current_position.e here: a clamped G1 retract (clamp_move()) hides the clamped-off
  // amount in current_position.e, so it is not a planner coordinate. Restoring it via G61 made the
  // next file move extrude that whole offset at once (e.g. ~17mm after a "G1 E-3" at E14).
  xyze_pos_t planner_pos;
  planner_pos.reset();
  planner_pos.e = planner.has_blocks_queued()
    ? planner.position.e * planner.mm_per_step[E_AXIS_N(active_extruder)]
    : planner.get_axis_position_mm(E_AXIS);
  planner.unapply_modifiers(planner_pos);
  stored_planner_e_position_mm[slot] = planner_pos.e;
  stored_axis_relative[slot] = gcode.axis_relative;
  stored_feedrate[slot] = feedrate_mm_s;
  stored_hot_end_temperature[slot] = thermalManager.degTargetHotend(0);
  memcpy(stored_fanspeed[slot], thermalManager.fan_speed, sizeof(thermalManager.fan_speed));
  #if HAS_HEATED_BED
  stored_bed_temperature[slot] = thermalManager.degTargetBed();
  #endif

  did_save_position.set(slot);
  #if ENABLED(TOYBOX_DEBUG_G60_G61)
    SERIAL_ECHOLNPGM("Save E position: current_position.e ", current_position.e, " planner e pos: ", planner.get_axis_position_mm(E_AXIS));
    SERIAL_ECHOLNPGM("planner positions: ", planner.get_axis_position_mm(X_AXIS), ", ",
      planner.get_axis_position_mm(Y_AXIS), ", ", planner.get_axis_position_mm(Z_AXIS),
      ", ", planner.get_axis_position_mm(E_AXIS));
    SERIAL_ECHOLNPGM("Stored planner e pos: ", stored_planner_e_position_mm[slot]);
  #endif
  report_stored_position(slot);
  // GcodeSuite::M209_report();
}

#endif // SAVED_POSITIONS
