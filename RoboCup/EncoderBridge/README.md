# Encoder bridge (motor encoders on the LCD port)

One AS5600 magnetic encoder per motor, read by a Raspberry Pi Pico through a TCA9548A I2C
multiplexer. The Pico sends the motor positions to the TriGorilla board over the LCD
connector. Marlin compares them with its own step count after every move, steps a motor
back when it lost steps, and asks for homing when that is not possible. The PC sees
everything through the normal USB link (M608).

Status: implemented, **not enabled**. The firmware and the GUI behave as before until the
switches below are flipped.

## Switching it on

Firmware (`Marlin/Configuration.h`, `Marlin/Configuration_adv.h`):

```cpp
//#define ANYCUBIC_LCD_DGUS      // Configuration.h: the screen uses the same USART
#define ENCODER_BRIDGE           // Configuration_adv.h
```

Host (`RoboCup/Controller/vyper_host/config.py`):

```python
ENCODERS_ENABLED = True
```

Optional firmware overrides (defaults in `Marlin/src/feature/encoder_bridge.h`):
`ENCODER_BRIDGE_TOLERANCE`, `ENCODER_BRIDGE_CORRECT_MAX` (per channel X1, X2, Y, Z1, Z2, E,
in mm / degrees), `ENCODER_BRIDGE_CORRECT` (default on), `ENCODER_BRIDGE_CORRECT_RATE`,
`ENCODER_BRIDGE_CORRECT_TRIES`, `ENCODER_BRIDGE_SETTLE_MS`, `ENCODER_BRIDGE_TIMEOUT_MS`,
`ENCODER_BRIDGE_BAUDRATE`, `ENCODER_BRIDGE_SERIAL_PORT`.

## Wiring

```
TriGorilla LCD connector               Pico
  +5V ──────────►|─────────────────── VSYS (pin 39)   Schottky diode (1N5817 / SS14):
                                                       protects the board when the Pico's
                                                       USB is plugged in for flashing
  GND ─────────────────────────────── GND  (pin 38)
  PB10 (USART3 TX) ────────────────── GP1  (UART0 RX)  not used yet
  PB11 (USART3 RX) ────────────────── GP0  (UART0 TX)

Pico                                   TCA9548A (address 0x70, A0..A2 to GND)
  3V3(OUT) (pin 36) ───────────────── VIN, and 2.2-4.7 kΩ pull-ups on SDA/SCL
  GND ─────────────────────────────── GND
  GP4 (I2C0 SDA) ──────────────────── SDA
  GP5 (I2C0 SCL) ──────────────────── SCL

TCA9548A channel → AS5600 (each: VCC to 3V3, GND, SDA/SCL to that channel's SDn/SCn)
  0: X1   1: X2   2: Y   3: Z1 (left)   4: Z2 (right)   5: E (rotary base)
```

- Run the AS5600 at 3.3 V: tie its VDD5V and VDD3V3 together (many breakout boards don't).
- 47-100 µF + 100 nF between VSYS and GND, close to the Pico.
- Keep the I2C wires short and away from the motor wires. The Pico can sit near the
  sensors; the UART cable back to the board tolerates more length.
- Magnet: diametrically magnetised, centred on the motor shaft, 0.5-3 mm from the chip.
  M608 shows `MAG` when the magnet is missing, too weak or too strong.
- Find PB10/PB11 on the LCD connector by continuity to the MCU pins (or the original
  screen cable's TX/RX). TX of one side goes to RX of the other.

## Pico firmware

`encoder_bridge_pico/encoder_bridge_pico.ino`, Arduino IDE with the Arduino-Pico core
(Earle Philhower, board "Raspberry Pi Pico"). Per channel at the top of the sketch:

| Field | Meaning |
|---|---|
| `fitted` | `false`: the channel is reported as not fitted and ignored |
| `mux` | TCA9548A channel |
| `dir` | `+1`/`-1` so that the encoder and Marlin count in the same direction |
| `steps_per_rev` | Marlin steps per motor turn: 200 full steps × 16 microsteps = 3200 |
| `max_rps` | Fastest motor speed (turns/s) with margin. A channel not read within 0.4 turn at this speed has lost its turn count |

Core 1 reads the sensors continuously (about 600 readings/s per channel); core 0 sends a
frame every 20 ms. The USB port prints the same frames, for bench tests without the board.

## Setup on the machine

1. Flash the Pico, wire it up, power the board. `M608 R` must show `link:1` and `O` for
   every fitted channel.
2. Direction: jog each axis forward (e.g. `G91`, `G1 Y10`, `G90`), then `M608 R`. The last two
   numbers of that channel (encoder steps, Marlin steps) must both have grown by about the
   same amount. If the encoder went down, flip `dir` for that channel on the Pico.
3. Home everything (`G28`, `M607 H`). `M608` must now show `OK` with errors near 0.
4. Move around and check the errors stay within a few hundredths of a mm when stopped.

## How it works

- **Pico:** counts turns, sends each motor's position in Marlin steps since its own boot,
  plus a per-channel *epoch*. The epoch changes whenever that channel's count can no longer
  be trusted: a failed read, no magnet, a read later than 0.4 turn, or a jump too large to
  tell the direction. A new boot id after a restart.
- **Referencing:** homing (G28 for X1/X2/Y/Z, M607 H for the base) marks the channel; at the
  first reading after the axes have stopped, Marlin stores `offset = step count - encoder`.
  G92 and M606 mode switches change Marlin's step numbers; the offsets follow, so the
  reference survives them. `M608 A` references at the current position without homing.
- **Check:** after every move, once the axes have stood still for 80 ms and a newer reading
  has arrived, Marlin compares encoder and step count per motor.
  - within `TOLERANCE` (about one full step): nothing to do.
  - up to `CORRECT_MAX`: the motor is stepped back to the commanded position directly,
    without changing Marlin's position, then checked again. At most 3 tries in a row.
  - more, correction off, motor disabled, or the two Z motors disagree (one driver, cannot
    be fixed by stepping): **fault**.
- **Fault:** `echo:Encoder fault <channel>: <reason> - home this axis`. The channel stops
  being used until its axis is homed. The GUI cancels the rest of the running command
  batch and asks whether to home the affected axes now (Z1/Z2 → G28 Z, E → M607 H).
  Also a fault: lost link (no frame for 500 ms), Pico restarted, magnet or sensor lost,
  turn count lost.

Limits:
- Correction happens after a move, not during it. A move that loses steps still ends in the
  wrong place first, then gets pulled back.
- The encoders sit on the motor shafts. A slipping belt or coupler is not seen.
- Corrections bypass the endstops; `CORRECT_MAX` keeps them small.

## M608

| Command | Effect |
|---|---|
| `M608` | `ENC X1:<pos>:<error>:OK ...` (mm, base in degrees; error = encoder - commanded) |
| `M608 S<sec>` | Auto-report interval, `S0` off (the GUI sends `S0.5` on connect) |
| `M608 C0` / `C1` | Correction off / on. Off: any lost step is a fault |
| `M608 R` | Raw readings: status, epoch, encoder steps, Marlin steps |
| `M608 A` | Take the current position as correct for all working encoders |

States in the report: `OK`, `HOME` (needs homing), `WAIT` (homed, referencing), `MAG`,
`NORESP` (sensor not answering), `OFF` (not fitted), `NOLINK` (no data from the Pico).

## Frame format (Pico → Marlin, 115200 baud, 50 frames/s)

```
ENC <boot id, hex> <status x6> <epoch>:<steps> x6*<checksum>
ENC 3F2A OOOOOO 0:12800 0:12795 1:-3200 0:640 0:641 0:0*81
```

Channel order X1, X2, Y, Z1, Z2, E. Status: `O` ok, `M` magnet, `N` no answer, `-` not
fitted. Checksum: XOR of all bytes before `*`, in decimal (as in Marlin's host protocol).
