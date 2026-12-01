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
#include "../inc/MarlinConfig.h"

#if ENABLED(ENCODER_BRIDGE)

#include "encoder_bridge.h"
#include "../module/planner.h"
#include "../module/stepper.h"
#include "../HAL/shared/Delay.h"

#include <stdlib.h>
#include <string.h>

#if defined(LCD_SERIAL_PORT) && LCD_SERIAL_PORT == ENCODER_BRIDGE_SERIAL_PORT
  #error "ENCODER_BRIDGE uses the LCD serial port. Disable the LCD (ANYCUBIC_LCD_DGUS) first."
#endif
#if SERIAL_PORT == ENCODER_BRIDGE_SERIAL_PORT || (defined(SERIAL_PORT_2) && SERIAL_PORT_2 == ENCODER_BRIDGE_SERIAL_PORT)
  #error "ENCODER_BRIDGE_SERIAL_PORT is already used as a host serial port."
#endif

#define BRIDGE_SERIAL MSERIAL(ENCODER_BRIDGE_SERIAL_PORT)

EncoderBridge encoder_bridge;

millis_t EncoderBridge::report_interval_ms = 0,
         EncoderBridge::next_report_ms = 0;
bool EncoderBridge::correct_enabled = ENCODER_BRIDGE_CORRECT;

namespace {

  const char * const names[EB_COUNT] = { "X1", "X2", "Y", "Z1", "Z2", "E" };
  const float tolerance[] = ENCODER_BRIDGE_TOLERANCE,
              correct_max[] = ENCODER_BRIDGE_CORRECT_MAX;
  static_assert(COUNT(tolerance) == EB_COUNT, "ENCODER_BRIDGE_TOLERANCE needs 6 values (X1, X2, Y, Z1, Z2, E).");
  static_assert(COUNT(correct_max) == EB_COUNT, "ENCODER_BRIDGE_CORRECT_MAX needs 6 values (X1, X2, Y, Z1, Z2, E).");

  // Latest frame from the Pico:  ENC <boot hex> <status x6> <epoch>:<steps> x6*<xor>
  //   status per channel: O ok, M magnet not detected, N sensor not answering, - not fitted
  //   epoch: changes whenever that channel's turn count broke (never trust across a change)
  //   steps: motor position in Marlin step units since the Pico booted
  struct Frame {
    uint16_t boot;
    char status[EB_COUNT];
    uint8_t epoch[EB_COUNT];
    int32_t raw[EB_COUNT];
  };
  Frame frame;
  bool have_frame = false, link_up = false;
  millis_t frame_ms = 0;          // When the latest frame arrived

  struct Channel {
    bool ref;                     // Referenced: raw + offset = position in Marlin steps
    bool pending;                 // Axis homed: reference at the next settled reading
    uint8_t epoch;                // Pico epoch at referencing
    uint8_t tries;                // Corrections in a row
    int32_t offset;
  };
  Channel chan[EB_COUNT];

  millis_t last_motion_ms = 0;    // Last time the planner had moves (or a correction ran)
  bool checked = true;            // Already compared since the last motion

  char line[128];
  uint8_t line_len = 0;
  bool line_overflow = false;

  // Motors that can be stepped on their own. Z1/Z2 share the Z driver: one group.
  struct Group { EncoderChannel a, b; };   // b == EB_COUNT: single channel
  const Group groups[] = {
    #if ENABLED(X_DUAL_STEPPER_DRIVERS)
      { EB_X1, EB_COUNT }, { EB_X2, EB_COUNT },
    #else
      { EB_X1, EB_X2 },
    #endif
    { EB_Y, EB_COUNT }, { EB_Z1, EB_Z2 }, { EB_E, EB_COUNT }
  };

  AxisEnum axis_of(const uint8_t ch) {
    switch (ch) {
      case EB_X1: case EB_X2: return X_AXIS;
      case EB_Y:              return Y_AXIS;
      case EB_Z1: case EB_Z2: return Z_AXIS;
      default:                return E_AXIS;
    }
  }

  float steps_per_unit(const uint8_t ch) { return planner.settings.axis_steps_per_mm[axis_of(ch)]; }

  bool usable(const uint8_t ch) { return chan[ch].ref && link_up && frame.status[ch] == 'O'; }

  // An encoder can no longer be trusted: drop its reference and ask for homing.
  // Silent for channels that were not in use (never homed, already faulted).
  void fault(const uint8_t ch, PGM_P const why, const bool has_off=false, const float off=0) {
    Channel &c = chan[ch];
    if (!c.ref && !c.pending) return;
    c.ref = c.pending = false;
    c.tries = 0;
    SERIAL_ECHO_START();
    SERIAL_ECHOPGM("Encoder fault ");
    SERIAL_ECHO(names[ch]);
    SERIAL_ECHOPGM(": ");
    serialprintPGM(why);
    if (has_off) { SERIAL_ECHOPGM(", off by "); SERIAL_ECHO_F(off, 3); }
    SERIAL_ECHOLNPGM(" - home this axis");
  }

  void fault_all(PGM_P const why) { LOOP_L_N(i, EB_COUNT) fault(i, why); }

  bool motor_enabled(const uint8_t ch) {
    switch (ch) {
      case EB_X1: return X_ENABLE_READ() == bool(X_ENABLE_ON);
      #if ENABLED(X_DUAL_STEPPER_DRIVERS)
        case EB_X2: return X2_ENABLE_READ() == bool(X_ENABLE_ON);
      #endif
      case EB_Y:  return Y_ENABLE_READ() == bool(Y_ENABLE_ON);
      case EB_Z1: return Z_ENABLE_READ() == bool(Z_ENABLE_ON);
      case EB_E:  return E0_ENABLE_READ() == bool(E_ENABLE_ON);
      default:    return false;
    }
  }

  // Step one motor directly, past the planner, so Marlin's step count stays at the
  // commanded position while the motor catches up with it. Only called with the
  // planner empty. The DIR pin is restored, since the stepper ISR only rewrites it
  // when a block changes direction.
  constexpr uint32_t PULSE_US = 5,  // A4988 needs >= 1 us
                     PERIOD_US = _MAX(1000000UL / (ENCODER_BRIDGE_CORRECT_RATE), PULSE_US + 5);

  #define EB_STEP_MOTOR(DIR_READ, DIR_WRITE, STEP_WRITE, INV_STEP, FWD_LEVEL) do{ \
    const bool old_dir = DIR_READ();                                              \
    DIR_WRITE(fwd ? (FWD_LEVEL) : !(FWD_LEVEL));                                  \
    DELAY_US(2);                                                                  \
    for (uint32_t i = 0; i < n; ++i) {                                            \
      STEP_WRITE(!(INV_STEP));                                                    \
      DELAY_US(PULSE_US);                                                         \
      STEP_WRITE(INV_STEP);                                                       \
      DELAY_US(PERIOD_US - PULSE_US);                                             \
      if (!(i & 0xFF)) TERN_(USE_WATCHDOG, HAL_watchdog_refresh());               \
    }                                                                             \
    DELAY_US(2);                                                                  \
    DIR_WRITE(old_dir);                                                           \
  }while(0)

  // steps > 0 moves the motor towards a higher Marlin step count
  void step_motor(const uint8_t ch, const int32_t steps) {
    const bool fwd = steps > 0;
    const uint32_t n = ABS(steps);
    switch (ch) {
      // X1's count follows the motor (mirror mode flips the DIR pin and the count together)
      case EB_X1: EB_STEP_MOTOR(X_DIR_READ, X_DIR_WRITE, X_STEP_WRITE, INVERT_X_STEP_PIN, !INVERT_X_DIR); break;
      #if ENABLED(X_DUAL_STEPPER_DRIVERS)
        case EB_X2: EB_STEP_MOTOR(X2_DIR_READ, X2_DIR_WRITE, X2_STEP_WRITE, INVERT_X_STEP_PIN, (!INVERT_X_DIR) ^ ENABLED(INVERT_X2_VS_X_DIR)); break;
      #endif
      case EB_Y:  EB_STEP_MOTOR(Y_DIR_READ, Y_DIR_WRITE, Y_STEP_WRITE, INVERT_Y_STEP_PIN, !INVERT_Y_DIR); break;
      case EB_Z1: EB_STEP_MOTOR(Z_DIR_READ, Z_DIR_WRITE, Z_STEP_WRITE, INVERT_Z_STEP_PIN, !INVERT_Z_DIR); break;
      case EB_E:  EB_STEP_MOTOR(E0_DIR_READ, E0_DIR_WRITE, E0_STEP_WRITE, INVERT_E_STEP_PIN, !INVERT_E0_DIR); break;
      default: break;
    }
  }

  bool parse_frame(char * const s, Frame &f) {
    char * const star = strrchr(s, '*');
    if (!star) return false;
    uint8_t cs = 0;
    for (const char *p = s; p < star; ++p) cs ^= uint8_t(*p);
    char *end;
    if (cs != uint8_t(strtoul(star + 1, &end, 10)) || end == star + 1) return false;
    *star = '\0';

    if (strncmp(s, "ENC ", 4)) return false;
    char *p = s + 4;
    f.boot = uint16_t(strtoul(p, &end, 16));
    if (end == p || *end != ' ') return false;
    p = end + 1;
    LOOP_L_N(i, EB_COUNT) {
      const char st = p[i];
      if (st != 'O' && st != 'M' && st != 'N' && st != '-') return false;
      f.status[i] = st;
    }
    p += EB_COUNT;
    LOOP_L_N(i, EB_COUNT) {
      if (*p != ' ') return false;
      ++p;
      f.epoch[i] = uint8_t(strtoul(p, &end, 10));
      if (end == p || *end != ':') return false;
      p = end + 1;
      f.raw[i] = int32_t(strtol(p, &end, 10));
      if (end == p) return false;
      p = end;
    }
    return *p == '\0';
  }

  void on_frame(const Frame &f) {
    const millis_t now = millis();
    if (have_frame && f.boot != frame.boot) fault_all(PSTR("encoder board restarted"));
    frame = f;
    have_frame = link_up = true;
    frame_ms = now;

    const bool settled = !planner.has_blocks_queued() && ELAPSED(now, last_motion_ms + (ENCODER_BRIDGE_SETTLE_MS));
    EncoderBridge::counts_t cnt;
    bool have_cnt = false;

    LOOP_L_N(i, EB_COUNT) {
      Channel &c = chan[i];
      if (!c.ref && !c.pending) continue;
      const char st = frame.status[i];
      if (st != 'O') {
        fault(i, st == 'M' ? PSTR("magnet not detected") : st == 'N' ? PSTR("sensor not answering") : PSTR("not fitted"));
        continue;
      }
      if (c.ref && frame.epoch[i] != c.epoch) { fault(i, PSTR("turn count lost")); continue; }
      if (c.pending && settled) {
        if (!have_cnt) { EncoderBridge::step_counts(cnt); have_cnt = true; }
        c.offset = cnt[i] - frame.raw[i];
        c.epoch = frame.epoch[i];
        c.tries = 0;
        c.ref = true;
        c.pending = false;
      }
    }
  }

  PGM_P state_name(const uint8_t ch) {
    if (!link_up) return PSTR("NOLINK");
    switch (frame.status[ch]) {
      case '-': return PSTR("OFF");
      case 'M': return PSTR("MAG");
      case 'N': return PSTR("NORESP");
      default:  break;
    }
    if (chan[ch].ref) return PSTR("OK");
    return chan[ch].pending ? PSTR("WAIT") : PSTR("HOME");
  }

} // namespace

void EncoderBridge::init() {
  BRIDGE_SERIAL.begin(ENCODER_BRIDGE_BAUDRATE);
}

void EncoderBridge::step_counts(counts_t &c) {
  #if ENABLED(X_DUAL_STEPPER_DRIVERS)
    c[EB_X1] = stepper.x1_steps();
    c[EB_X2] = stepper.x2_steps();
  #else
    c[EB_X1] = c[EB_X2] = stepper.position(X_AXIS);
  #endif
  c[EB_Y] = stepper.position(Y_AXIS);
  c[EB_Z1] = c[EB_Z2] = stepper.position(Z_AXIS);
  c[EB_E] = stepper.position(E_AXIS);
}

void EncoderBridge::counts_reset(const counts_t &before) {
  counts_t now;
  step_counts(now);
  LOOP_L_N(i, EB_COUNT) chan[i].offset += now[i] - before[i];
}

void EncoderBridge::homed(const EncoderChannel ch) {
  chan[ch].ref = false;
  chan[ch].pending = true;
}

void EncoderBridge::idle() {
  const millis_t now = millis();

  if (planner.has_blocks_queued()) {   // The running block stays queued until it ends
    last_motion_ms = now;
    checked = false;
  }

  while (BRIDGE_SERIAL.available() > 0) {
    const int c = BRIDGE_SERIAL.read();
    if (c < 0) break;
    if (c == '\n' || c == '\r') {
      if (line_len && !line_overflow) {
        line[line_len] = '\0';
        Frame f;
        if (parse_frame(line, f)) on_frame(f);
      }
      line_len = 0;
      line_overflow = false;
    }
    else if (line_len < sizeof(line) - 1)
      line[line_len++] = char(c);
    else
      line_overflow = true;
  }

  if (link_up && ELAPSED(now, frame_ms + (ENCODER_BRIDGE_TIMEOUT_MS))) {
    link_up = false;
    fault_all(PSTR("no data from the encoder board"));
  }

  if (report_interval_ms && ELAPSED(now, next_report_ms)) {
    next_report_ms = now + report_interval_ms;
    report();
  }
}

void EncoderBridge::loop_task() {
  if (checked || !link_up || planner.has_blocks_queued()) return;
  const millis_t now = millis();
  if (PENDING(now, last_motion_ms + (ENCODER_BRIDGE_SETTLE_MS))) return;
  // Only a reading taken after the axes stopped
  if (int32_t(frame_ms - last_motion_ms) < int32_t(ENCODER_BRIDGE_SETTLE_MS)) return;
  checked = true;

  counts_t cnt;
  step_counts(cnt);
  bool moved = false;

  for (const Group &g : groups) {
    const bool single = g.b == EB_COUNT,
               ha = usable(g.a), hb = !single && usable(g.b);
    if (!ha && !hb) continue;

    const float spmm = steps_per_unit(g.a);
    const int32_t tol = int32_t(tolerance[g.a] * spmm + 0.5f),
                  max = int32_t(correct_max[g.a] * spmm + 0.5f),
                  ea = ha ? frame.raw[g.a] + chan[g.a].offset - cnt[g.a] : 0,
                  eb = hb ? frame.raw[g.b] + chan[g.b].offset - cnt[g.b] : 0;

    if (ha && hb && ABS(ea - eb) > tol) {   // Two encoders on one driver disagree: racked
      fault(g.a, PSTR("motors on one driver out of line"), true, (ea - eb) / spmm);
      fault(g.b, PSTR("motors on one driver out of line"), true, (eb - ea) / spmm);
      continue;
    }

    const int32_t err = (ha && hb) ? (ea + eb) / 2 : (ha ? ea : eb);
    Channel &c = chan[g.a];
    if (ABS(err) <= tol) { c.tries = 0; continue; }

    PGM_P why = nullptr;
    if (!correct_enabled)                              why = PSTR("lost steps");
    else if (ABS(err) > max)                           why = PSTR("lost too many steps to correct");
    else if (c.tries >= ENCODER_BRIDGE_CORRECT_TRIES)  why = PSTR("correction did not hold");
    else if (!motor_enabled(g.a))                      why = PSTR("moved while the motor was off");
    if (why) {
      fault(g.a, why, true, err / spmm);
      if (!single) fault(g.b, why, true, err / spmm);
      continue;
    }

    ++c.tries;
    step_motor(g.a, -err);
    moved = true;
    SERIAL_ECHO_START();
    SERIAL_ECHOPGM("Encoder: corrected ");
    SERIAL_ECHO(names[g.a]);
    if (!single) { SERIAL_CHAR('/'); SERIAL_ECHO(names[g.b]); }
    SERIAL_ECHOPGM(" by ");
    SERIAL_ECHO_F(-err / spmm, 3);
    SERIAL_EOL();
  }

  if (moved) {             // Compare again once the corrected motors have settled
    // Frames that arrived while stepping were lost (no idle() meanwhile): restart the
    // link timeout instead of calling that a lost link. The next comparison still
    // waits for a frame received after this point.
    last_motion_ms = frame_ms = millis();
    checked = false;
  }
}

void EncoderBridge::set_autoreport(const millis_t interval_ms) {
  report_interval_ms = interval_ms;
  next_report_ms = millis();
}

// ENC X1:<pos>:<error>:OK ... (mm, E in degrees). Error = encoder - Marlin's step count;
// only meaningful while the axis stands still. Not usable: X1:-:-:<state>
void EncoderBridge::report() {
  counts_t cnt;
  step_counts(cnt);
  SERIAL_ECHOPGM("ENC");
  LOOP_L_N(i, EB_COUNT) {
    SERIAL_CHAR(' ');
    SERIAL_ECHO(names[i]);
    SERIAL_CHAR(':');
    if (usable(i)) {
      const float spmm = steps_per_unit(i);
      const int32_t pos = frame.raw[i] + chan[i].offset;
      SERIAL_ECHO_F(pos / spmm, 3);
      SERIAL_CHAR(':');
      SERIAL_ECHO_F((pos - cnt[i]) / spmm, 3);
      SERIAL_ECHOPGM(":OK");
    }
    else {
      SERIAL_ECHOPGM("-:-:");
      serialprintPGM(state_name(i));
    }
  }
  SERIAL_EOL();
}

// For setting up the Pico: status, epoch, encoder steps and Marlin steps per channel.
// Jog an axis forward: both step numbers must grow (else flip that channel's DIR on the Pico).
void EncoderBridge::report_raw() {
  counts_t cnt;
  step_counts(cnt);
  SERIAL_ECHOPGM("ENC raw link:");
  SERIAL_ECHO(int(link_up));
  if (have_frame) { SERIAL_ECHOPGM(" boot:"); SERIAL_PRINT(frame.boot, HEX); }
  LOOP_L_N(i, EB_COUNT) {
    SERIAL_CHAR(' ');
    SERIAL_ECHO(names[i]);
    SERIAL_CHAR(':');
    SERIAL_CHAR(have_frame ? frame.status[i] : '?');
    SERIAL_CHAR(',');
    SERIAL_ECHO(have_frame ? int(frame.epoch[i]) : 0);
    SERIAL_CHAR(',');
    SERIAL_ECHO(have_frame ? frame.raw[i] : 0);
    SERIAL_CHAR(',');
    SERIAL_ECHO(cnt[i]);
  }
  SERIAL_EOL();
}

// Take the current position as correct for every working encoder (no homing switch)
void EncoderBridge::reference_all() {
  LOOP_L_N(i, EB_COUNT) if (link_up && frame.status[i] == 'O') homed(EncoderChannel(i));
}

#endif // ENCODER_BRIDGE
