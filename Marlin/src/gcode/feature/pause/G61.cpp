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

#include "../../../module/planner.h"
#include "../../gcode.h"
#include "../../../module/motion.h"
#include "../../../module/planner.h"
#include "../../../module/temperature.h"

#define DEBUG_OUT ENABLED(SAVED_POSITIONS_DEBUG)
#include "../../../core/debug_out.h"

/**
 * G61: Return to saved position
 *
 *   F<rate>   - Feedrate (optional) for the move back.
 *   S<slot>   - Slot # (0-based) to restore from (default 0).
 *   X<offset> - Restore X axis, applying the given offset (default 0)
 *   Y<offset> - Restore Y axis, applying the given offset (default 0)
 *   Z<offset> - Restore Z axis, applying the given offset (default 0)
 *
 * If there is an Extruder:
 *   E<offset> - Restore E axis, applying the given offset (default 0)
 *
 * With extra axes using default names:
 *   A<offset> - Restore 4th axis, applying the given offset (default 0)
 *   B<offset> - Restore 5th axis, applying the given offset (default 0)
 *   C<offset> - Restore 6th axis, applying the given offset (default 0)
 *   U<offset> - Restore 7th axis, applying the given offset (default 0)
 *   V<offset> - Restore 8th axis, applying the given offset (default 0)
 *   W<offset> - Restore 9th axis, applying the given offset (default 0)
 *
 *   If no axes are specified then all axes are restored.
 * 
 *  Toybox Alex: Additional params:
 *  Q - Restore feedrate
 *  R - Restore axis relative mode
 *  T - Restore hot end temperature
 *  U - Restore fan speed. Note: If if the fan auto-off temperature was set, this will not restore it.
 *  V - Restore bed temperature
 */
void GcodeSuite::G61(int16_t slot/*=-1*/) {

  if (slot < 0) slot = parser.byteval('S'); // int16_t: a slot >= 128 must stay positive so the range check below rejects it

  #if ENABLED(TOYBOX_DEBUG_G60_G61)
    #define SYNC_E_DEBUG(...) SERIAL_ECHOLNPGM(__VA_ARGS__)
  #else
    #define SYNC_E_DEBUG(...) NOOP
  #endif
  #define SYNC_E(motion_e, planner_e) do { \
    SYNC_E_DEBUG("Restoring motion E to ", (motion_e), " from current_position.e ", \
        current_position.e, " new planner e pos (modifiers unapplied): ", (planner_e), \
        " current value (modifiers applied): ", planner.get_axis_position_mm(E_AXIS)); \
    current_position.e = (motion_e); \
    planner.set_e_position_mm(planner_e); \
    SYNC_E_DEBUG("Restored motion E to current_position.e ", \
        current_position.e, " planner e pos to ", planner.get_axis_position_mm(E_AXIS)); \
  } while(0)

  if (SAVED_POSITIONS < 256 && slot >= SAVED_POSITIONS) {
    SERIAL_ERROR_MSG(STR_INVALID_POS_SLOT STRINGIFY(SAVED_POSITIONS));
    return;
  }

  // No saved position? No axes being restored?
  if (!did_save_position[slot]) return;

  SERIAL_ECHOLNPGM(STR_RESTORING_POSITION, slot);
  // GcodeSuite::M209_report();


  const bool restore_feedrate = parser.boolval('Q');
  const bool restore_axis_relative = parser.boolval('R');
  const bool restore_hot_end_temperature = parser.boolval('T');
  const bool restore_fanspeed = parser.boolval('U');
  #if HAS_HEATED_BED
  const bool restore_bed_temperature = parser.boolval('V');
  #endif
  // process_subcommands_now
  if(restore_feedrate){
    feedrate_mm_s = stored_feedrate[slot];
  }
  if(restore_axis_relative){
    axis_relative = stored_axis_relative[slot];
  }
  if(restore_fanspeed){
    for(uint8_t i=0; i<FAN_COUNT; i++){
      thermalManager.set_fan_speed(i, stored_fanspeed[slot][i]);
    }
  }
  if(restore_hot_end_temperature) {
    char buff[13];
    snprintf(buff, sizeof(buff), "M104 S%d", (int) stored_hot_end_temperature[slot]);
    gcode.process_subcommands_now(buff);
  }
  #if HAS_HEATED_BED
  if(restore_bed_temperature) {
    char buff[13];
    snprintf(buff, sizeof(buff), "M140 S%d", (int) stored_bed_temperature[slot]);
    gcode.process_subcommands_now(buff);
  }
  #endif

  // Apply any given feedrate over 0.0
  REMEMBER(saved, feedrate_mm_s);
  const float fr = parser.linearval('F');
  if (fr > 0.0) feedrate_mm_s = MMM_TO_MMS(fr);

  // No XYZ...E parameters, move to stored position

  #if HAS_EXTRUDERS
    float epos = stored_position[slot].e;
  #endif
  if (!parser.seen_axis()) {
    DEBUG_ECHOLNPGM(STR_RESTORING_POSITION, slot, " (all axes)");
    // Move to the saved position, all axes except E
    do_blocking_move_to(stored_position[slot], feedrate_mm_s);
    // Just set E to the saved position without moving it
    TERN_(HAS_EXTRUDERS, SYNC_E(stored_position[slot].e, stored_planner_e_position_mm[slot]));
    report_current_position();
    // GcodeSuite::M209_report();
    return;
  }

  // With XYZ...E return specified axes + optional offset

  DEBUG_ECHOPGM(STR_RESTORING_POSITION " S", slot);

  if (parser.seen(STR_AXES_MAIN)) {
    destination = current_position;
    LOOP_NUM_AXES(i) {
      if (parser.seen(AXIS_CHAR(i))) {
        destination[i] = stored_position[slot][i] + parser.value_axis_units((AxisEnum)i);
        DEBUG_ECHO(C(' '), C(AXIS_CHAR(i)), p_float_t(destination[i], 2));
      }
    }
    prepare_line_to_destination();
  }

  #if HAS_EXTRUDERS
    if (parser.seen('E')) {
      const float e_offset = parser.value_axis_units(E_AXIS);
      epos += e_offset;
      DEBUG_ECHOPGM(" E", epos);
      // The offset shifts the E coordinate without moving: planner and motion must shift together,
      // otherwise the next E move physically extrudes the offset on top of what the G-code asks for.
      SYNC_E(epos, stored_planner_e_position_mm[slot] + e_offset);
    }
  #endif

  DEBUG_EOL();

  report_current_position();
  // GcodeSuite::M209_report();
}

#endif // SAVED_POSITIONS
