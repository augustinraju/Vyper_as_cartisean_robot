/*
 * AS5600 magnetic encoder test for Arduino Uno (no external library needed).
 *
 * Wiring (Uno):
 *   AS5600 VCC -> 5V   (most breakout boards; use 3.3V if your board is 3.3V-only)
 *   AS5600 GND -> GND
 *   AS5600 SDA -> SDA header pin (next to AREF) — same signal as A4
 *   AS5600 SCL -> SCL header pin (next to AREF) — same signal as A5
 *   AS5600 DIR -> GND  (sets direction: GND = clockwise increases. Do NOT leave floating)
 *
 * Open Serial Monitor at 115200 baud.
 *
 * What the test checks:
 *   1. The chip answers on I2C address 0x36 (runs an I2C bus scan if not).
 *   2. Magnet status: detected / too weak / too strong.
 *   3. AGC and magnitude values (field strength indicators).
 *   4. Live angle (raw + degrees), change per sample, and accumulated turns
 *      so you can rotate the magnet by hand and watch it track.
 */

#include <Wire.h>

const uint8_t AS5600_ADDR   = 0x36;
const uint8_t REG_STATUS    = 0x0B;
const uint8_t REG_RAW_ANGLE = 0x0C;  // 0x0C (hi, 4 bits) + 0x0D (lo)
const uint8_t REG_ANGLE     = 0x0E;  // scaled/filtered angle
const uint8_t REG_AGC       = 0x1A;
const uint8_t REG_MAGNITUDE = 0x1B;  // 0x1B (hi, 4 bits) + 0x1C (lo)

const unsigned long PRINT_INTERVAL_MS = 100;

int16_t lastRaw = -1;
long    totalCounts = 0;   // accumulated counts across wraps (4096 counts per turn)
bool    chipOk = false;

// ---------- low-level I2C helpers ----------
bool readBytes(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;   // repeated start
  if (Wire.requestFrom(AS5600_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool read8(uint8_t reg, uint8_t &val) {
  return readBytes(reg, &val, 1);
}

bool read12(uint8_t reg, uint16_t &val) {
  uint8_t b[2];
  if (!readBytes(reg, b, 2)) return false;
  val = ((uint16_t)(b[0] & 0x0F) << 8) | b[1];
  return true;
}

bool devicePresent() {
  Wire.beginTransmission(AS5600_ADDR);
  return Wire.endTransmission() == 0;
}

void i2cScan() {
  Serial.println(F("Scanning I2C bus..."));
  uint8_t found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("  Device found at 0x"));
      if (addr < 16) Serial.print('0');
      Serial.println(addr, HEX);
      found++;
    }
  }
  if (found == 0) {
    Serial.println(F("  No I2C devices found. Check VCC/GND, SDA->A4, SCL->A5."));
  }
}

// ---------- diagnostics ----------
void printMagnetStatus() {
  uint8_t status, agc;
  uint16_t magnitude;

  if (!read8(REG_STATUS, status) || !read8(REG_AGC, agc) || !read12(REG_MAGNITUDE, magnitude)) {
    Serial.println(F("ERROR: failed to read status registers"));
    return;
  }

  bool md = status & 0x20;  // magnet detected
  bool ml = status & 0x10;  // magnet too weak
  bool mh = status & 0x08;  // magnet too strong

  Serial.print(F("STATUS=0x"));
  Serial.print(status, HEX);
  Serial.print(F("  MD=")); Serial.print(md);
  Serial.print(F(" ML=")); Serial.print(ml);
  Serial.print(F(" MH=")); Serial.print(mh);
  Serial.print(F("  AGC=")); Serial.print(agc);
  Serial.print(F("  MAGNITUDE=")); Serial.println(magnitude);

  if (!md)      Serial.println(F("  -> NO MAGNET detected. Place a diametric magnet ~1-3 mm above the chip."));
  else if (ml)  Serial.println(F("  -> Magnet TOO WEAK / too far. Move it closer."));
  else if (mh)  Serial.println(F("  -> Magnet TOO STRONG / too close. Move it further away."));
  else          Serial.println(F("  -> Magnet OK."));
  // AGC: 5V mode range 0-255, 3.3V mode 0-128. Ideally around the middle.
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  Wire.begin();
  Wire.setClock(400000);

  Serial.println();
  Serial.println(F("=== AS5600 encoder test ==="));

  chipOk = devicePresent();
  if (!chipOk) {
    Serial.println(F("AS5600 NOT found at 0x36."));
    i2cScan();
    Serial.println(F("Will keep retrying every 2 s..."));
    return;
  }

  Serial.println(F("AS5600 found at 0x36."));
  printMagnetStatus();
  Serial.println(F("Rotate the magnet. Columns: raw  deg  delta  turns  status"));
}

void loop() {
  static unsigned long lastPrint = 0;
  static unsigned long lastStatus = 0;
  unsigned long now = millis();

  // Retry detection if the chip was missing at startup or disappears.
  if (!chipOk) {
    if (now - lastStatus >= 2000) {
      lastStatus = now;
      chipOk = devicePresent();
      if (chipOk) {
        Serial.println(F("AS5600 detected now."));
        printMagnetStatus();
        lastRaw = -1;
      } else {
        Serial.println(F("Still no AS5600 at 0x36..."));
      }
    }
    return;
  }

  if (now - lastPrint < PRINT_INTERVAL_MS) return;
  lastPrint = now;

  uint16_t raw;
  uint8_t status;
  if (!read12(REG_RAW_ANGLE, raw) || !read8(REG_STATUS, status)) {
    Serial.println(F("ERROR: I2C read failed - connection lost?"));
    chipOk = false;
    return;
  }

  int16_t delta = 0;
  if (lastRaw >= 0) {
    delta = (int16_t)raw - lastRaw;
    // Handle wrap-around (0 <-> 4095)
    if (delta > 2048)  delta -= 4096;
    if (delta < -2048) delta += 4096;
    totalCounts += delta;
  }
  lastRaw = raw;

  float deg   = raw * 360.0 / 4096.0;
  float turns = totalCounts / 4096.0;

  Serial.print(raw);
  Serial.print('\t');
  Serial.print(deg, 2);
  Serial.print('\t');
  Serial.print(delta);
  Serial.print('\t');
  Serial.print(turns, 3);
  Serial.print('\t');
  if (!(status & 0x20))      Serial.println(F("NO MAGNET"));
  else if (status & 0x10)    Serial.println(F("WEAK"));
  else if (status & 0x08)    Serial.println(F("STRONG"));
  else                       Serial.println(F("OK"));

  // Re-print full magnet diagnostics every 5 s
  if (now - lastStatus >= 5000) {
    lastStatus = now;
    printMagnetStatus();
  }
}
