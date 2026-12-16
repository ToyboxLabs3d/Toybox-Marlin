/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2024 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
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

#include "../../feature/toybox/dummy_pins.h"


//
// ASD ESP32-HC V4.1 (HC32f460kcta)
// Derived from XXXXX
//
#include "env_validate.h"




#if HAS_MULTI_HOTEND || E_STEPPERS > 1
  #error "ASD ESP32-HC V4.0 only supports one hotend and three E-stepper"
#endif

#ifndef BOARD_INFO_NAME
  #define BOARD_INFO_NAME "ESP32-HC V4.1"
#endif
#ifndef DEFAULT_MACHINE_NAME
  #define DEFAULT_MACHINE_NAME "ASD multi_color"
#endif

//
// Onboard crystal oscillator
//
#ifndef BOARD_XTAL_FREQUENCY
  #define BOARD_XTAL_FREQUENCY           8000000  // 8 MHz XTAL
#endif

//
// Release JTAG pins but keep SWD enabled
// - PA15 (JTDI / E0_DIR_PIN)
// - PB3 (JTDO / E0_STEP_PIN)
// - PB4 (NJTRST / E0_ENABLE_PIN)
//
//#define DISABLE_DEBUG
#define DISABLE_JTAG

//
// EEPROM
//
// Use one of these or SDCard-based Emulation will be used
//#define SRAM_EEPROM_EMULATION                   // Use BackSRAM-based EEPROM emulation
// #define FLASH_EEPROM_EMULATION                  // Use Flash-based EEPROM emulation
// #if ANY(NO_EEPROM_SELECTED, I2C_EEPROM)
//   #define I2C_EEPROM
//   #define MARLIN_EEPROM_SIZE              0x1000  // 4K
//   #define I2C_SCL_PIN                       PB6
//   #define I2C_SDA_PIN                       PB7
// #endif
//
// EEPROM
//
#if NO_EEPROM_SELECTED
  #define IIC_BL24CXX_EEPROM
  //#define SDCARD_EEPROM_EMULATION
  #undef NO_EEPROM_SELECTED
#endif

#if ENABLED(IIC_BL24CXX_EEPROM)
  #define IIC_EEPROM_SDA                    PA12
  #define IIC_EEPROM_SCL                    PA11
  #define MARLIN_EEPROM_SIZE               0x800 // 2K (24C16)
#elif ENABLED(SDCARD_EEPROM_EMULATION)
  #define MARLIN_EEPROM_SIZE               0x800 // 2K
#endif

//
// Servos
//
#ifndef SERVO0_PIN
  #define SERVO0_PIN                        -1 
#endif

//
// Limit Switches
//
#define X_STOP_PIN                          PB4
#define Y_STOP_PIN                          PC2
#ifdef ENV_CHARLIE
#define Z_STOP_PIN                          PB12

#else
#define Z_STOP_PIN                          PC6
#endif
//
// Filament Runout Sensor
//
#if HAS_FILAMENT_SENSOR
#define FIL_RUNOUT_PIN TB_FAKE_FIL_RUNOUT_PIN // Dummy pin
#endif
#ifndef FIL_RUNOUT_PIN
  #define FIL_RUNOUT_PIN                    -1   // "Pulled-high" *
#endif

#if HAS_FILAMENT_SENSOR
  #ifndef HAS_FAKE_RUNOUT_PIN
    #error "This board requires HAS_FAKE_RUNOUT_PIN to have a runnout sensor"
  #endif
  #define FIL_RUNOUT_PIN TB_FAKE_FIL_RUNOUT_PIN 
  // The fake runout pin is driven from the hall sensor ADC (temperature.cpp Prepare_HALL_ADC /
  // MarlinHAL::idletask()). Without FIL_HALL_PIN, HAS_HALL_SENSOR is undefined, the ADC is never
  // sampled and the sensor can never report a runout. (Dropped in e54a6182; as at tag 214.)
  #ifdef ENV_CHARLIE
    #define FIL_HALL_PIN                    PA5   // HALL
  #endif
#endif
#ifdef FIL_HALL_PIN
  #define HAS_HALL_SENSOR                   1
#endif
//
// Steppers
//
#define X_ENABLE_PIN                        PA0
#define X_STEP_PIN                          PA10
#define X_DIR_PIN                           PB5

#define Y_ENABLE_PIN                        PC9
#define Y_STEP_PIN                          PC0
#define Y_DIR_PIN                           PC1

#define Z_ENABLE_PIN                        PB10
#define Z_STEP_PIN                          PC7
#define Z_DIR_PIN                           PC8
//A
#define E0_ENABLE_PIN                       PC5
#define E0_STEP_PIN                         PB1
#define E0_DIR_PIN                          PB2

#if HAS_TMC_UART
  //
  // Software serial
  // No Hardware serial for steppers
  //
  #define X_SERIAL_TX_PIN                   PC3
  #define Y_SERIAL_TX_PIN                   PA8
  #define Z_SERIAL_TX_PIN                   PB13
  #define E0_SERIAL_TX_PIN                  PB0

  // Reduce baud rate to improve software serial reliability
  #ifndef TMC_BAUD_RATE
    #define TMC_BAUD_RATE                  19200
  #endif

#endif // HAS_TMC_UART
//
// Temperature Sensors
//
#define TEMP_0_PIN                          PA4   // HEATER1 ADC1_IN0
#define TEMP_BED_PIN                        PA3   // HOT BED ADC1_IN14


//
// Heaters / Fans
//
#define HEATER_0_PIN                        PA9   // HEATER1
#define HEATER_BED_PIN                      PB15   // HOT BED


#define FAN0_PIN                            PA7//PC4   // FAN0
//#define FAN1_PIN                            PB3//PA7   // FAN1
//#define FAN2_PIN                            PD2   // FAN1
#define CONTROLLER_FAN_PIN                   PB3



//
// USART Pins
//

// Display
#define BOARD_USART1_TX_PIN                 PC12//PA9   // LCD
#define BOARD_USART1_RX_PIN                 PC11//PA10

// Host
#define BOARD_USART2_TX_PIN                  -1  // USB
#define BOARD_USART2_RX_PIN                  -1

// Onboard LED (HIGH = off, LOW = on)
#ifndef LED_BUILTIN
  #define LED_BUILTIN                       PA12
#endif

//
// SD Card
//
//#define SD_DETECT_PIN                       PC10
//#define ONBOARD_SPI_DEVICE                  1
//#define ONBOARD_SD_CS_PIN                   PC3   // SDSS

//#define SDCARD_CONNECTION            ONBOARD

#if SD_CONNECTION_IS(ONBOARD)
#define ENABLE_SPI3
#define SD_SS_PIN                         -1
#define SDSS                              PA15   // SPI3_NSS
#define SD_SCK_PIN                        PB14   // SPI3_CLK
#define SD_MISO_PIN                       PB13   // SPI3_MISO
#define SD_MOSI_PIN                       PB12   // SPI3_MOSI
#define SD_DETECT_PIN                     PC10   // SD_DETECT_PIN doesn't work with NO_SD_HOST_DRIVE disabled
#endif

#define CAN1_RX     PB8
#define CAN1_TX     PB9

#define BEEPER_PIN                 PC10