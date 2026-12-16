/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2023 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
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
#pragma once

/**
 * Fast I/O interfaces for HC32F460
 * These use GPIO functions instead of Direct Port Manipulation.
 */
#include <wiring_digital.h>
#include <wiring_analog.h>
#include <drivers/gpio/gpio.h>

// Toybox dummy (non-GPIO) pins: the CS1237 load-cell "probe pin" on A4 and the
// hall-sensor "runout pin" on Charlie are software states, not GPIOs.
#if defined(HAS_FAKE_RUNOUT_PIN) || defined(Z_PROBE_CS1237)
  #include "../../feature/toybox/dummy_pins.h"
  #define TB_HAS_DUMMY_PINS 1
#endif

#if defined(HAS_FAKE_RUNOUT_PIN)
  extern uint32_t raw_HALL_ADC_value;
  extern bool simulate_filament_runout;
  extern bool fake_filament_pin_state;
  #define _FIL_RUNOUT_FAKE_READ() ((simulate_filament_runout || fake_filament_pin_state) ? HIGH : LOW)
#endif

#if TB_HAS_DUMMY_PINS
  // One switch handles every enabled dummy pin, so no combination of options can
  // make a dummy pin fall through to GPIO_GetBit() (PIN_MAP[] out of bounds).
  #define READ(IO) ({                                                   \
    unsigned int result;                                                \
    const gpio_pin_t pin = (IO);                                        \
    switch(pin) {                                                       \
      TERN_(HAS_FAKE_RUNOUT_PIN, case TB_FAKE_FIL_RUNOUT_PIN: result = _FIL_RUNOUT_FAKE_READ(); break;) \
      TERN_(Z_PROBE_CS1237, case TB_FAKE_PROBE_PIN: result = cs1237.get_fake_probe_pin_state() ? HIGH : LOW; break;) \
      default:                                                          \
        result = GPIO_GetBit(pin) ? HIGH : LOW;                         \
        break;                                                          \
    }                                                                   \
    result;                                                             \
  })
  // pinMode() on a dummy pin is a silent no-op in the core (pin >= BOARD_NR_GPIO_PINS)
  // unless __CORE_DEBUG (MARLIN_DEV_MODE) is on, in which case it panics. Skip it.
  FORCE_INLINE void tb_pin_mode(const gpio_pin_t pin, const uint32_t mode) {
    if (pin < TB_DUMMY_PIN_START) pinMode(pin, mode);
  }
  #define _SET_MODE(IO, M) tb_pin_mode(IO, M)
#else
  #define READ(IO) (GPIO_GetBit(IO) ? HIGH : LOW)
  #define _SET_MODE(IO, M) pinMode(IO, M)
#endif

#define WRITE(IO, V) (((V) > 0) ? GPIO_SetBits(IO) : GPIO_ResetBits(IO))
#define TOGGLE(IO) (GPIO_Toggle(IO))

#define _GET_MODE(IO) getPinMode(IO)
#define _SET_OUTPUT(IO) _SET_MODE(IO, OUTPUT)

#define OUT_WRITE(IO, V) \
  do {                   \
    _SET_OUTPUT(IO);     \
    WRITE(IO, V);        \
  } while (0)

#define SET_INPUT(IO) _SET_MODE(IO, INPUT_FLOATING)
#define SET_INPUT_PULLUP(IO) _SET_MODE(IO, INPUT_PULLUP)
#define SET_INPUT_PULLDOWN(IO) _SET_MODE(IO, INPUT_PULLDOWN)
#define SET_OUTPUT(IO) OUT_WRITE(IO, LOW)
#define SET_PWM(IO) _SET_MODE(IO, OUTPUT_PWM)

#define IS_INPUT(IO) (               \
  _GET_MODE(IO) == INPUT ||          \
  _GET_MODE(IO) == INPUT_FLOATING || \
  _GET_MODE(IO) == INPUT_ANALOG ||   \
  _GET_MODE(IO) == INPUT_PULLUP ||   \
  _GET_MODE(IO) == INPUT_PULLDOWN)

#define IS_OUTPUT(IO) (          \
  _GET_MODE(IO) == OUTPUT ||     \
  _GET_MODE(IO) == OUTPUT_PWM || \
  _GET_MODE(IO) == OUTPUT_OPEN_DRAIN)

#define PWM_PIN(IO) isAnalogWritePin(IO)

#define extDigitalRead(IO) digitalRead(IO)
#define extDigitalWrite(IO, V) digitalWrite(IO, V)

#define NO_COMPILE_TIME_PWM   // Can't check for PWM at compile time
