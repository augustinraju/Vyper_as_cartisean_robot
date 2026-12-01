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

#if ENABLED(ROTARY_BASE_HOMING)

#if !PIN_EXISTS(ROTARY_HOME)
  #error "ROTARY_BASE_HOMING requires ROTARY_HOME_PIN."
#endif

#include "../gcode.h"
#include "../../MarlinCore.h"
#include "../../module/planner.h"
#include "../../module/motion.h"

#if ENABLED(ENCODER_BRIDGE)
  #include "../../feature/encoder_bridge.h"
#endif

/**
 * Rotary base (Marlin's E0) homing on a KY-024 Hall sensor.
 *
 * Marlin's endstop logic only covers X/Y/Z, so the sensor is polled here while an
 * E move runs; on a hit the move is cut with planner.quick_stop() and the E position
 * is re-read from the stepper counts. Only E moves are in the planner at that point
 * (the queue is synchronized first), so X/Y/Z are not affected.
 */

static void rotary_home_pin_init() {
  #if ENABLED(ROTARY_HOME_PULLUP)
    SET_INPUT_PULLUP(ROTARY_HOME_PIN);
  #else
    SET_INPUT(ROTARY_HOME_PIN);
  #endif
}

static bool rotary_home_triggered() {
  return READ(ROTARY_HOME_PIN) == (ROTARY_HOME_TRIGGER_STATE);
}

// Plain relative E move, waits until done
static void rotary_move(const float distance, const feedRate_t fr_mm_s) {
  current_position.e += distance;
  line_to_current_position(fr_mm_s);
  planner.synchronize();
}

// Relative E move that stops as soon as the sensor triggers. Returns true on a hit.
static bool rotary_seek(const float distance, const feedRate_t fr_mm_s) {
  planner.synchronize();
  current_position.e += distance;
  line_to_current_position(fr_mm_s);

  bool hit = false;
  while (planner.has_blocks_queued()) {   // The running block stays queued until it ends
    if (rotary_home_triggered()) { hit = true; break; }
    idle();
  }
  if (!hit) hit = rotary_home_triggered();  // Stopped right on the edge

  planner.quick_stop();     // Drop the rest of the seek move
  planner.synchronize();
  set_current_from_steppers_for_axis(E_AXIS);
  sync_plan_position_e();
  return hit;
}

static bool rotary_home() {
  const float dir  = (ROTARY_HOME_DIR) < 0 ? -1.0f : 1.0f,
              bump = ROTARY_HOME_BUMP;

  planner.synchronize();

  // Starting on the magnet: move off it first, so the seek finds its leading edge
  if (rotary_home_triggered()) {
    rotary_move(-dir * bump, ROTARY_HOME_FEEDRATE);
    if (rotary_home_triggered()) {
      SERIAL_ERROR_MSG("Rotary home: sensor still triggered after back-off (check M607, ROTARY_HOME_TRIGGER_STATE)");
      return false;
    }
  }

  // Fast seek
  if (!rotary_seek(dir * (ROTARY_HOME_MAX_TRAVEL), ROTARY_HOME_FEEDRATE)) {
    SERIAL_ERROR_MSG("Rotary home: sensor not triggered within ROTARY_HOME_MAX_TRAVEL");
    return false;
  }

  // Back off and approach again slowly from the same side
  rotary_move(-dir * bump, ROTARY_HOME_FEEDRATE);
  if (rotary_home_triggered()) {
    SERIAL_ERROR_MSG("Rotary home: back-off did not clear the sensor (increase ROTARY_HOME_BUMP)");
    return false;
  }
  if (!rotary_seek(dir * 2 * bump, ROTARY_HOME_SLOW_FEEDRATE)) {
    SERIAL_ERROR_MSG("Rotary home: sensor not triggered on the slow approach");
    return false;
  }

  current_position.e = ROTARY_HOME_OFFSET;
  sync_plan_position_e();
  TERN_(ENCODER_BRIDGE, encoder_bridge.homed(EB_E));
  SERIAL_ECHO_MSG("Rotary base homed");
  return true;
}

/**
 * M607: Rotary base home sensor
 *
 *   M607   : Report the sensor state ("TRIGGERED" or "open") and the raw pin level.
 *   M607 H : Home the base: seek in ROTARY_HOME_DIR, back off, approach slowly,
 *            then set E to ROTARY_HOME_OFFSET. Reports "Error:" on failure.
 */
void GcodeSuite::M607() {
  rotary_home_pin_init();

  if (parser.seen('H')) {
    rotary_home();
    return;
  }

  const bool level = READ(ROTARY_HOME_PIN);
  SERIAL_ECHO_START();
  SERIAL_ECHOPGM("Rotary home: ");
  if (level == (ROTARY_HOME_TRIGGER_STATE)) SERIAL_ECHOPGM("TRIGGERED"); else SERIAL_ECHOPGM("open");
  SERIAL_ECHOPGM(" (pin ");
  if (level) SERIAL_ECHOPGM("HIGH"); else SERIAL_ECHOPGM("LOW");
  SERIAL_ECHOLNPGM(")");
}

#endif // ROTARY_BASE_HOMING
