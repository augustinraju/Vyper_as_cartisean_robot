/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2020 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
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
 * Encoder bridge: motor-shaft encoders (AS5600) read by a Raspberry Pi Pico on the
 * LCD connector (USART3: PB10 = TX to the Pico, PB11 = RX from the Pico).
 * Pico firmware and wiring: RoboCup/EncoderBridge/.
 *
 * To switch it on (Configuration.h / Configuration_adv.h):
 *   - comment out ANYCUBIC_LCD_DGUS (it owns the same USART)
 *   - #define ENCODER_BRIDGE
 * Every other setting below has a default and can be overridden there.
 *
 * Split of work:
 *   Pico   : counts turns, sends each motor's position in motor steps since its own
 *            boot, plus a per-channel "tracking epoch" that changes whenever the count
 *            can no longer be trusted (missed read, magnet fault).
 *   Marlin : references each channel when its axis is homed (offset = step count -
 *            encoder count), keeps the offset through G92 / mode switches, compares
 *            the encoder with its own step count after every move, steps a motor
 *            back when it lost steps, and asks for homing when that is not possible.
 */

#include "../inc/MarlinConfigPre.h"
#include "../core/millis_t.h"

#ifndef ENCODER_BRIDGE_SERIAL_PORT
  #define ENCODER_BRIDGE_SERIAL_PORT 3        // USART3 = LCD connector
#endif
#ifndef ENCODER_BRIDGE_BAUDRATE
  #define ENCODER_BRIDGE_BAUDRATE 115200      // Must match BRIDGE_BAUD in the Pico sketch
#endif
#ifndef ENCODER_BRIDGE_TIMEOUT_MS
  #define ENCODER_BRIDGE_TIMEOUT_MS 500       // No valid frame for this long = link lost
#endif
#ifndef ENCODER_BRIDGE_SETTLE_MS
  #define ENCODER_BRIDGE_SETTLE_MS 80         // Motion stopped this long before comparing
#endif
// Per channel X1, X2, Y, Z1, Z2, E (mm, E in degrees of the base)
#ifndef ENCODER_BRIDGE_TOLERANCE
  #define ENCODER_BRIDGE_TOLERANCE { 0.05f, 0.05f, 0.2f, 0.05f, 0.05f, 0.3f }   // ~1 full step: no action below
#endif
#ifndef ENCODER_BRIDGE_CORRECT_MAX
  #define ENCODER_BRIDGE_CORRECT_MAX { 2.0f, 2.0f, 5.0f, 2.0f, 2.0f, 10.0f }  // Larger error: ask to home
#endif
#ifndef ENCODER_BRIDGE_CORRECT
  #define ENCODER_BRIDGE_CORRECT true         // Step lost steps back after each move (M608 C0/C1)
#endif
#ifndef ENCODER_BRIDGE_CORRECT_RATE
  #define ENCODER_BRIDGE_CORRECT_RATE 2000    // Correction speed (steps/s)
#endif
#ifndef ENCODER_BRIDGE_CORRECT_TRIES
  #define ENCODER_BRIDGE_CORRECT_TRIES 3      // Corrections in a row before giving up
#endif

enum EncoderChannel : uint8_t { EB_X1, EB_X2, EB_Y, EB_Z1, EB_Z2, EB_E, EB_COUNT };

class EncoderBridge {
public:
  typedef int32_t counts_t[EB_COUNT];

  static void init();
  static void idle();                 // Read the link, auto-report. From idle().
  static void loop_task();            // Compare and correct. From loop() only (between commands).

  // Marlin's step count for each channel (Z1/Z2 share the Z driver)
  static void step_counts(counts_t &c);
  // Stepper position resets (G92, M606 mode switch, homing) call this with the
  // counts from before the reset, so the encoder offsets follow the new numbers.
  static void counts_reset(const counts_t &before);

  // An axis was homed: reference its channel(s) at the next settled reading
  static void homed(const EncoderChannel ch);
  static void homed_z() { homed(EB_Z1); homed(EB_Z2); }

  // M608
  static void report();
  static void report_raw();
  static void reference_all();
  static void set_autoreport(const millis_t interval_ms);
  static void set_correct(const bool on) { correct_enabled = on; }
  static bool correct_on() { return correct_enabled; }

private:
  static millis_t report_interval_ms, next_report_ms;
  static bool correct_enabled;
};

extern EncoderBridge encoder_bridge;
