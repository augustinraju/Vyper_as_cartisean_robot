/**
 * Encoder bridge for the Vyper gantry robot (Raspberry Pi Pico, Arduino-Pico core).
 *
 * Reads one AS5600 magnetic encoder per motor through a TCA9548A I2C multiplexer,
 * counts turns, and sends each motor's position in Marlin step units to the
 * TriGorilla board over its LCD connector. Marlin does the referencing (homing),
 * the comparison with its own step count and the correction (feature/encoder_bridge).
 * Wiring, setup and the frame format: ../README.md
 *
 * Core 1 only samples the sensors; core 0 sends frames. A slow serial write can
 * then never stretch the gap between two readings of a channel.
 */
#include <Wire.h>
#include <pico/mutex.h>

// ---------------- Wiring ----------------
constexpr uint8_t PIN_SDA = 4;   // I2C0 SDA -> TCA9548A SDA
constexpr uint8_t PIN_SCL = 5;   // I2C0 SCL -> TCA9548A SCL
constexpr uint8_t PIN_TX = 0;    // UART0 TX -> TriGorilla PB11 (USART3 RX)
constexpr uint8_t PIN_RX = 1;    // UART0 RX <- TriGorilla PB10 (USART3 TX), unused for now
constexpr uint32_t BRIDGE_BAUD = 115200;   // = ENCODER_BRIDGE_BAUDRATE in Marlin
constexpr uint8_t MUX_ADDR = 0x70;         // TCA9548A with A0..A2 low
constexpr uint8_t AS5600_ADDR = 0x36;      // Fixed address of every AS5600

constexpr uint32_t FRAME_INTERVAL_MS = 20; // 50 frames/s to Marlin
constexpr uint32_t I2C_CLOCK = 400000;

// ---------------- Channels ----------------
// The order is fixed by the frame format: X1, X2, Y, Z1, Z2, E (rotary base).
//   fitted        : false -> reported as '-' and ignored by Marlin
//   mux           : TCA9548A channel (0..7) of this sensor
//   dir           : +1 / -1, so that this count and Marlin's step count grow together.
//                   Check with M608 R after jogging the axis forward.
//   steps_per_rev : Marlin steps per motor turn = 200 full steps x 16 microsteps (A4988)
//   max_rps       : fastest motor speed in turns/s (with margin). A channel not read
//                   within 0.4 turn at this speed has lost its turn count.
//                   X/Z: 40 mm/s / 8 mm = 5, Y: 300 mm/s / 32 mm = 9.4,
//                   base: 120 deg/s / 42.35 deg = 2.8
struct ChannelConfig {
  const char *name;
  bool fitted;
  uint8_t mux;
  int8_t dir;
  float steps_per_rev;
  float max_rps;
};

ChannelConfig CONFIG[] = {
  { "X1", true, 0, +1, 3200, 6 },
  { "X2", true, 1, +1, 3200, 6 },
  { "Y",  true, 2, +1, 3200, 12 },
  { "Z1", true, 3, +1, 3200, 6 },
  { "Z2", true, 4, +1, 3200, 6 },
  { "E",  true, 5, +1, 3200, 4 },
};
constexpr uint8_t NUM_CH = sizeof(CONFIG) / sizeof(CONFIG[0]);
static_assert(NUM_CH == 6, "Marlin expects exactly 6 channels: X1, X2, Y, Z1, Z2, E");

constexpr int32_t TICKS_PER_REV = 4096;    // AS5600 12-bit angle
constexpr int32_t MAX_JUMP = 1500;         // Larger change between reads: aliasing, count lost

// ---------------- Shared state (core 1 writes, core 0 reads) ----------------
struct Snapshot {
  char status[NUM_CH];      // O ok, M magnet not detected, N sensor not answering, - not fitted
  uint8_t epoch[NUM_CH];    // +1 every time this channel's turn count broke
  int64_t ticks[NUM_CH];    // Encoder ticks since boot
};
Snapshot shared;
auto_init_mutex(shared_mutex);
uint16_t boot_id;

// ---------------- Core 1: sampling ----------------
struct Tracker {
  int64_t ticks = 0;
  uint16_t last = 0;
  bool have_last = false;
  bool broken = false;
  uint8_t epoch = 0;
  uint32_t last_ok_us = 0;
  uint32_t max_gap_us = 0;
  char status = 'N';
};
Tracker trackers[NUM_CH];

static bool read_sensor(uint8_t mux, uint16_t &angle, bool &magnet) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(uint8_t(1u << mux));
  if (Wire.endTransmission() != 0) return false;

  // STATUS (0x0B), RAW ANGLE high (0x0C), low (0x0D) in one read
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(uint8_t(0x0B));
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(AS5600_ADDR, uint8_t(3)) != 3) return false;
  const uint8_t st = Wire.read(), hi = Wire.read(), lo = Wire.read();
  magnet = st & 0x20;                       // MD: magnet detected
  angle = (uint16_t(hi & 0x0F) << 8) | lo;
  return true;
}

static void sample(uint8_t i) {
  Tracker &t = trackers[i];
  uint16_t angle;
  bool magnet;
  const bool ok = read_sensor(CONFIG[i].mux, angle, magnet);
  const uint32_t now = micros();

  if (!ok || !magnet) {                     // No usable angle: the turn count is gone
    t.status = ok ? 'M' : 'N';
    t.broken = true;
    return;
  }
  if (t.have_last && now - t.last_ok_us > t.max_gap_us) t.broken = true;   // Read too late

  if (!t.have_last) {                       // First reading since boot: the count starts here
    t.last = angle;
    t.have_last = true;
  }
  else if (t.broken) {                      // Recovered: restart from here in a new epoch
    t.epoch++;
    t.last = angle;
    t.broken = false;
  }
  else {
    int32_t d = int32_t(angle) - int32_t(t.last);   // Shortest way round the circle
    if (d > TICKS_PER_REV / 2) d -= TICKS_PER_REV;
    if (d < -TICKS_PER_REV / 2) d += TICKS_PER_REV;
    if (d > MAX_JUMP || d < -MAX_JUMP) t.epoch++;   // Ambiguous direction: count lost
    else t.ticks += d;
    t.last = angle;
  }
  t.last_ok_us = now;
  t.status = 'O';
}

void setup1() {
  Wire.setSDA(PIN_SDA);
  Wire.setSCL(PIN_SCL);
  Wire.setClock(I2C_CLOCK);
  Wire.setTimeout(3, true);                 // ms; reset the bus after a stuck transfer
  Wire.begin();
  for (uint8_t i = 0; i < NUM_CH; ++i)
    trackers[i].max_gap_us = uint32_t(0.4f / CONFIG[i].max_rps * 1e6f);
}

void loop1() {
  for (uint8_t i = 0; i < NUM_CH; ++i) {
    if (CONFIG[i].fitted) sample(i);
    else trackers[i].status = '-';
  }
  mutex_enter_blocking(&shared_mutex);
  for (uint8_t i = 0; i < NUM_CH; ++i) {
    shared.status[i] = trackers[i].status;
    shared.epoch[i] = trackers[i].epoch;
    shared.ticks[i] = trackers[i].ticks;
  }
  mutex_exit(&shared_mutex);
}

// ---------------- Core 0: frames to Marlin ----------------
// ENC <boot hex> <status x6> <epoch>:<steps> x6*<xor of everything before '*'>
static size_t build_frame(char *buf, size_t size) {
  Snapshot s;
  mutex_enter_blocking(&shared_mutex);
  s = shared;
  mutex_exit(&shared_mutex);

  int n = snprintf(buf, size, "ENC %04X ", boot_id);
  for (uint8_t i = 0; i < NUM_CH; ++i) buf[n++] = s.status[i];
  for (uint8_t i = 0; i < NUM_CH; ++i) {
    const ChannelConfig &c = CONFIG[i];
    const long steps = c.fitted ? long(llround(double(s.ticks[i]) * c.steps_per_rev / TICKS_PER_REV)) * c.dir : 0;
    n += snprintf(buf + n, size - n, " %u:%ld", unsigned(s.epoch[i]), steps);
  }
  uint8_t cs = 0;
  for (int k = 0; k < n; ++k) cs ^= uint8_t(buf[k]);
  n += snprintf(buf + n, size - n, "*%u\n", unsigned(cs));
  return size_t(n);
}

void setup() {
  boot_id = uint16_t(rp2040.hwrand32());    // Marlin sees a restart as a new boot id
  for (uint8_t i = 0; i < NUM_CH; ++i) shared.status[i] = CONFIG[i].fitted ? 'N' : '-';
  Serial1.setTX(PIN_TX);
  Serial1.setRX(PIN_RX);
  Serial1.begin(BRIDGE_BAUD);
  Serial.begin(115200);                     // USB: same frames, for bench tests
}

void loop() {
  static uint32_t next_ms = 0;
  const uint32_t now = millis();
  if (int32_t(now - next_ms) < 0) return;
  next_ms = now + FRAME_INTERVAL_MS;

  char buf[160];
  const size_t n = build_frame(buf, sizeof(buf));
  Serial1.write(buf, n);
  if (Serial) Serial.write(buf, n);
}
