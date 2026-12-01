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
#include "../../inc/MarlinConfig.h"

#if ENABLED(ENCODER_BRIDGE)

#include "../gcode.h"
#include "../../feature/encoder_bridge.h"

/**
 * M608: Motor encoders (feature/encoder_bridge.h)
 *
 *   M608        : Report once:  ENC X1:<pos>:<error>:OK X2:... Y:... Z1:... Z2:... E:...
 *                 (mm, E in degrees; error = encoder - commanded, valid while stopped).
 *                 A channel that cannot be used reads X1:-:-:<state>, state one of
 *                 HOME (needs homing), WAIT (homed, referencing), MAG (no magnet),
 *                 NORESP (sensor not answering), OFF (not fitted), NOLINK (no Pico data).
 *   M608 S<sec> : Auto-report every <sec> seconds (0 = off). Fractions allowed (S0.5).
 *   M608 C<0|1> : Lost-step correction off / on. Off: any lost step is a fault.
 *   M608 R      : Raw readings for setup: status, epoch, encoder steps, Marlin steps.
 *   M608 A      : Accept the current position as correct for every working encoder
 *                 (instead of homing). Use only when the axes are where Marlin thinks.
 *
 * A fault prints "Encoder fault <channel>: <reason> - home this axis".
 */
void GcodeSuite::M608() {
  bool done = false;
  if (parser.seenval('S')) {
    encoder_bridge.set_autoreport(millis_t(parser.value_float() * 1000.0f));
    done = true;
  }
  if (parser.seenval('C')) {
    encoder_bridge.set_correct(parser.value_bool());
    SERIAL_ECHO_START();
    SERIAL_ECHOPGM("Encoder correction ");
    serialprintPGM(encoder_bridge.correct_on() ? PSTR("on") : PSTR("off"));
    SERIAL_EOL();
    done = true;
  }
  if (parser.seen('A')) {
    encoder_bridge.reference_all();
    SERIAL_ECHO_MSG("Encoders: referencing at the current position");
    done = true;
  }
  if (parser.seen('R')) {
    encoder_bridge.report_raw();
    done = true;
  }
  if (!done) encoder_bridge.report();
}

#endif // ENCODER_BRIDGE
