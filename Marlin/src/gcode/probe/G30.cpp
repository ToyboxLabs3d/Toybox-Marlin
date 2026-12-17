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

#include "../../inc/MarlinConfig.h"

#if HAS_BED_PROBE

#include "../gcode.h"
#include "../../module/motion.h"
#include "../../module/probe.h"
#include "../../feature/bedlevel/bedlevel.h"
#include "../../lcd/marlinui.h"

#include "../../module/planner.h"   // planner.leveling_active (every HAS_LEVELING board, not only A4)
#ifdef ENV_ALPHA4
#include "../../module/endstops.h"
#endif

#if HAS_PTC
  #include "../../feature/probe_temp_comp.h"
#endif

#if ANY(DWIN_CREALITY_LCD_JYERSUI, EXTENSIBLE_UI)
  #define VERBOSE_SINGLE_PROBE
#endif

#ifdef ENV_ALPHA4
// 添加 CS1237 头文件（与 G29 一致）(Add CS1237 header, consistent with G29)
#include "../../HAL/HC32/cs1237.h"
#endif
/**
 * G30: Do a single Z probe at the given XY (default: current)
 *
 * Parameters:
 *
 *   X   Probe X position (default current X)
 *   Y   Probe Y position (default current Y)
 *   E   Engage the probe for each probe (default 1)
 *   C   Enable probe temperature compensation (0 or 1, default 1)
 */
void GcodeSuite::G30() {

  xy_pos_t probepos = current_position;

  const bool seenX = parser.seenval('X');
  if (seenX) probepos.x = RAW_X_POSITION(parser.value_linear_units());
  const bool seenY = parser.seenval('Y');
  if (seenY) probepos.y = RAW_Y_POSITION(parser.value_linear_units());

  probe.use_probing_tool();

  if (probe.can_reach(probepos)) {
#ifdef ENV_ALPHA4
    // ========== 加入 CS1237 初始化 ========== (Add CS1237 initialization)
    CS1237PollingEnabler polling_enabler(&cs1237);   // tare happens after deploy() has raised Z, see below
    // =======================================
    // don't do this state modifying stuff unless we've seen the H flag, permitting it
    const bool homing_hack = parser.seenval('H') ? parser.boolval('H') : parser.seen('H');
#else
    constexpr bool homing_hack = false;
#endif
    // Disable leveling so the planner won't mess with us
#if HAS_LEVELING
    const bool leveling_was_enabled = planner.leveling_active;
    TERN_(HAS_LEVELING, set_bed_leveling_enabled(false));
#endif

    // Disable feedrate scaling so movement speeds are correct
    remember_feedrate_scaling_off();

    // With VERBOSE_SINGLE_PROBE home only if needed
    TERN_(VERBOSE_SINGLE_PROBE, process_subcommands_now(F("G28O")));

    // Raise after based on the 'E' parameter
    const ProbePtRaise raise_after = parser.boolval('E', true) ? PROBE_PT_STOW : PROBE_PT_NONE;

    // Use 'C' to set Probe Temperature Compensation ON/OFF (on by default)
    TERN_(HAS_PTC, ptc.set_enabled(parser.boolval('C', true)));

    // Probe the bed, optionally raise, and return the measured height
    //const float measured_z = probe.probe_at_point(probepos, raise_after);
    #ifdef ENV_ALPHA4
    float measured_z;

    // 1. 部署探针（启用限位信号）(Deploy the probe, enabling the endstop signal)
    if (probe.deploy()) {
      measured_z = NAN;
    }
    // Tare only now, after deploy() raised Z off the bed. If the nozzle started pressed into
    // the bed the zero would otherwise be captured loaded: every sample after the raise then
    // reads below zero ("Negative spike" spam) and the trigger threshold sits on top of the
    // preload, so the probe only trips once it pushes harder than it did at tare.
    else if (!cs1237.set_zero()) {
      SERIAL_ECHOLNPGM("Error: G30 aborted, CS1237 load cell not responding");
      measured_z = NAN;   // stow / Z untrusted / feedrate restore happen below
    }
    else {
      // 2. 临时关闭软限位，让 Z 轴可以移动到触发点（往往在 Z=0 以下）(Temporarily disable soft endstops so Z can move to the trigger point, often below Z=0)
      // Toybox Alex: Do we even need this? It doesn't seem like it does anything
      TemporaryGlobalEndstopsState unlock(false);   

      // 3. 计算目标 Z 坐标（与原生 run_z_probe 一致）(Compute target Z coordinate, consistent with native run_z_probe)
      float zoffs = -probe.offset.z;
      #if HAS_HOTEND_OFFSET
        zoffs += hotend_offset[active_extruder].z;
      #endif
      float targetZ = zoffs + Z_PROBE_LOW_POINT; // FIXME(Toybox Alex): Make Z_PROBE_LOW_POINT lower
      if (!axis_is_trusted(Z_AXIS)) {
        // Z is only a guess here (Z_CAN_FALL_DOWN boot value / after M84): the believed position is
        // Z_MIN_POS, deploy() just raised it to Z_CLEARANCE_DEPLOY_PROBE, so an absolute low point of
        // -7.5 is a mere 2.5 mm below where the nozzle physically started -- nothing can trigger.
        // Search the whole travel instead, like a homing move; the probe hit (latched below) or
        // the sensor-fault check ends it.
        NOMORE(targetZ, current_position.z - (Z_MAX_POS - Z_MIN_POS));
        SERIAL_ECHOLNPGM("G30: Z not trusted, searching down to Z", targetZ);
      }

      // 4. 执行单次慢速下探 (Perform a single slow probe move downward)
      endstops.hit_on_purpose();   // no stale hit bits from an earlier move
      do_blocking_move_to_z(targetZ, MMM_TO_MMS(Z_PROBE_FEEDRATE_SLOW));

      // Did the probe actually stop the move? Use the hit latched by the endstop ISR
      // (as Probe::probe_down_to_z does), not the live pin: the median can already have
      // relaxed below the threshold / been cleared by a "negative spike" by the time we
      // look (-> spurious NAN), or -- if the move ran all the way to Z_PROBE_LOW_POINT
      // without stopping -- the pin can read TRIGGERED only after the fact (-> the low
      // point reported as the bed, and with H the Z zero set up to 7.5 mm too low).
      const bool probe_stopped_move = TEST(endstops.trigger_state(), Z_MIN_PROBE);

      // 5. 根据触发状态计算实际高度 (Compute actual height based on trigger state) -- measured_z is an absolute z position
      const xyze_pos_t real_pos = get_current_position_from_steppers();
      // SERIAL_ECHOPGM("G30 Real position: ");
      // SERIAL_ECHOPGM("X:", real_pos.x); 
      // SERIAL_ECHOPGM(" Y:", real_pos.y); 
      // SERIAL_ECHOPGM(" Z:", real_pos.z);
      // SERIAL_ECHOPGM(" E:", real_pos.e);
      // SERIAL_ECHOLNPGM("");
      // SERIAL_ECHOPGM("G30 current position: ");
      // SERIAL_ECHOPGM("X:", current_position.x); 
      // SERIAL_ECHOPGM(" Y:", current_position.y); 
      // SERIAL_ECHOPGM(" Z:", current_position.z);
      // SERIAL_ECHOPGM(" E:", current_position.e);
      // SERIAL_ECHOLNPGM("");
      
      measured_z = probe_stopped_move ? real_pos.z + probe.offset.z : NAN;
      if (!probe_stopped_move)
        SERIAL_ECHOLNPGM("Error: G30: no probe trigger down to Z", targetZ, " (live pin ", PROBE_TRIGGERED() ? "TRIGGERED" : "open", ")");
      if(homing_hack && !isnan(measured_z)){
        // #define FAKE_TEST_Z_OFFSET
        #ifdef FAKE_TEST_Z_OFFSET
        #warning "Including test code"
        constexpr float z_offset = -4.25;
        #else
        constexpr float z_offset = 0.0;
        #endif
        current_position.z = -probe.offset.z + z_offset;
        sync_plan_position();
      }
    }
    const bool stow_error = probe.stow();
    if (stow_error) {
      SERIAL_ECHOLNPGM("Error: Probe stow failed");
      measured_z = NAN;
    }
    // Clear endstop flags
    endstops.hit_on_purpose();

    if(!homing_hack){
      // Get Z where the steppers were interrupted
      set_current_from_steppers_for_axis(Z_AXIS);
      // Tell the planner where we actually are
      sync_plan_position();
    }
    if(isnan(measured_z)){
      // "homed" means homed at least once ever and should rarely become false again.
      // With HOME_AFTER_DEACTIVATE, G28 O / homing_needed_error() look at the *trusted*
      // bit, so set_axis_unhomed() did not actually force a re-home.
      set_axis_untrusted(Z_AXIS);
    }
    #else // ENV_ALPHA4 not defined -- normal G30 impl
    const float measured_z = probe.probe_at_point(probepos, raise_after);
    #endif

    // After probing always re-enable Probe Temperature Compensation
    TERN_(HAS_PTC, ptc.set_enabled(true));

    // Report a good probe result to the host and LCD
    if (!isnan(measured_z)) {
      const xy_pos_t lpos = probepos.asLogical();
      SString<30> msg(
        F("Bed X:"), p_float_t(lpos.x, 2),
        F(  " Y:"), p_float_t(lpos.y, 2),
        F(  " Z:"), p_float_t(measured_z, 3)
      );
      msg.echoln();
      TERN_(VERBOSE_SINGLE_PROBE, ui.set_status(msg));
    }

    // Restore feedrate scaling
    restore_feedrate_and_scaling();
    #if HAS_LEVELING
    set_bed_leveling_enabled(leveling_was_enabled && !homing_hack);
    #endif

    // Move the nozzle to the position of the probe
    do_blocking_move_to(probepos);

    if (raise_after == PROBE_PT_STOW) 
      probe.move_z_after_probing();

    report_current_position();
  }
  else {
    SERIAL_ECHOLN(GET_EN_TEXT_F(MSG_ZPROBE_OUT));
    LCD_MESSAGE(MSG_ZPROBE_OUT);
  }

  probe.use_probing_tool(false);
}

#endif // HAS_BED_PROBE
