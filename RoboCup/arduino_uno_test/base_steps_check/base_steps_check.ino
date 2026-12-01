/*
 * Rotary base: check that Marlin's steps/degree (E axis) gives the right angle,
 * using an AS5600 on an Arduino Uno.
 *
 * Wiring: as in as5600_test.ino (VCC 5V, GND, SDA/SCL header pins next to AREF, DIR -> GND).
 *
 * Why not "1 step": one step is 0.0132 deg of plate (0.1125 deg of motor shaft), while the
 * AS5600 resolves 0.088 deg. So command a large move, measure it, and divide by the steps
 * Marlin sent. The bigger the move, the more exact the result (90 deg+ on the plate).
 *
 * Procedure (Serial Monitor, 115200 baud, line ending "Newline"):
 *   1. Type  z   -> zero the measurement.
 *   2. Rotate the base from the GUI / G-code, e.g.  G91 / G1 E90 F600 / G90
 *   3. Wait until it stops, then type the commanded angle:  90   (or -90)
 *      -> the sketch prints measured angle, degrees per step, error, and a corrected M92 value.
 *   Repeat a few times (both directions, several sizes) to separate steps/deg errors
 *   (same % error every time) from lost steps (random error, grows with speed/load).
 *
 * Other commands:  s = magnet status
 */

#include <Wire.h>

// ---------- match these to the machine ----------
const float STEPS_PER_DEG     = 75.556;  // Marlin E steps per plate degree (Configuration.h / M92 E)
const float GEAR_RATIO        = 8.5;     // motor turns per plate turn
const float MOTOR_STEPS_REV   = 200.0 * 16.0;  // full steps x microsteps
const bool  ENCODER_ON_MOTOR  = true;    // true: magnet on motor shaft, false: magnet on the base plate
const int   ENCODER_DIR       = 1;       // +1 / -1 so that +E reads as a positive angle
// ------------------------------------------------

const uint8_t AS5600_ADDR   = 0x36;
const uint8_t REG_STATUS    = 0x0B;
const uint8_t REG_RAW_ANGLE = 0x0C;
const uint8_t REG_AGC       = 0x1A;
const uint8_t REG_MAGNITUDE = 0x1B;
const float   COUNTS_PER_REV = 4096.0;

int16_t lastRaw = -1;
long    totalCounts = 0;   // since last zero, wraps unrolled
bool    readError = false;
char    lineBuf[24];
uint8_t lineLen = 0;

bool readBytes(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(AS5600_ADDR, (size_t)len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool read12(uint8_t reg, uint16_t &val) {
  uint8_t b[2];
  if (!readBytes(reg, b, 2)) return false;
  val = ((uint16_t)(b[0] & 0x0F) << 8) | b[1];
  return true;
}

// Degrees turned by the shaft the magnet is on, since zero.
float encoderDeg() { return ENCODER_DIR * totalCounts * 360.0 / COUNTS_PER_REV; }

// Encoder degrees -> plate degrees.
float plateDeg() { return ENCODER_ON_MOTOR ? encoderDeg() / GEAR_RATIO : encoderDeg(); }

// Expected encoder degrees for one Marlin step.
float expectedEncDegPerStep() {
  return ENCODER_ON_MOTOR ? 360.0 / MOTOR_STEPS_REV : 1.0 / STEPS_PER_DEG;
}

unsigned long failedReads = 0;   // reads that failed even after retries (since last zero)

void sample() {
  uint16_t raw;
  bool ok = false;
  for (uint8_t i = 0; i < 3 && !ok; i++) ok = read12(REG_RAW_ANGLE, raw);
  if (!ok) {
    failedReads++;
    if (!readError) Serial.println(F("ERROR: I2C read failed"));
    readError = true;
    return;
  }
  if (readError) Serial.println(F("I2C read OK again"));
  readError = false;
  if (lastRaw >= 0) {
    int16_t d = (int16_t)raw - lastRaw;
    if (d > 2048)  d -= 4096;
    if (d < -2048) d += 4096;
    totalCounts += d;
  }
  lastRaw = raw;
}

void printStatus() {
  uint8_t st, agc;
  uint16_t mag;
  if (!readBytes(REG_STATUS, &st, 1) || !readBytes(REG_AGC, &agc, 1) || !read12(REG_MAGNITUDE, mag)) {
    Serial.println(F("ERROR: status read failed"));
    return;
  }
  Serial.print(F("Magnet: "));
  if (!(st & 0x20))     Serial.print(F("NOT DETECTED"));
  else if (st & 0x10)   Serial.print(F("TOO WEAK"));
  else if (st & 0x08)   Serial.print(F("TOO STRONG"));
  else                  Serial.print(F("OK"));
  Serial.print(F("  AGC=")); Serial.print(agc);
  Serial.print(F("  MAGNITUDE=")); Serial.println(mag);
}

void report(float commandedPlateDeg) {
  if (commandedPlateDeg == 0) { Serial.println(F("Commanded angle must not be 0")); return; }

  float steps      = commandedPlateDeg * STEPS_PER_DEG;      // what Marlin sent
  float measEnc    = encoderDeg();
  float measPlate  = plateDeg();
  float expEnc     = steps * expectedEncDegPerStep();
  float measPerStep = measEnc / steps;
  float expPerStep  = expectedEncDegPerStep();
  float ratio       = measEnc / expEnc;
  float errPct      = (ratio - 1.0) * 100.0;

  Serial.println(F("------------------------------------------------"));
  Serial.print(F("Commanded plate angle : ")); Serial.print(commandedPlateDeg, 3); Serial.println(F(" deg"));
  Serial.print(F("Marlin steps sent     : ")); Serial.println(steps, 1);
  Serial.print(F("Encoder counts        : ")); Serial.println(totalCounts);
  Serial.print(F("Failed I2C reads      : ")); Serial.println(failedReads);
  Serial.print(ENCODER_ON_MOTOR ? F("Measured motor angle  : ") : F("Measured plate angle  : "));
  Serial.print(measEnc, 3); Serial.print(F(" deg  (expected ")); Serial.print(expEnc, 3); Serial.println(F(")"));
  if (ENCODER_ON_MOTOR) {
    Serial.print(F("=> plate angle (/" )); Serial.print(GEAR_RATIO, 2); Serial.print(F(")  : "));
    Serial.print(measPlate, 3); Serial.println(F(" deg"));
  }
  Serial.print(F("Degrees per step      : ")); Serial.print(measPerStep, 5);
  Serial.print(F("  (expected ")); Serial.print(expPerStep, 5); Serial.println(F(")"));
  Serial.print(F("Error                 : ")); Serial.print(errPct, 2); Serial.println(F(" %"));

  if (labs(totalCounts) < 50) {
    Serial.println(F("RESULT: NOT MEASURABLE - the encoder barely moved. Use a bigger move (or check the motor turned)."));
    return;
  }
  if (ratio < 0) {
    Serial.println(F("!! Encoder counted the opposite way: set ENCODER_DIR = -1 and repeat."));
    return;
  }

  // Resolution of this measurement: +-1 count on the measured angle.
  float resPct = 100.0 / max(1L, labs(totalCounts));
  if (fabs(errPct) <= resPct + 0.2) {
    Serial.println(F("RESULT: OK - steps match the angle within measurement resolution."));
  } else if (ENCODER_ON_MOTOR) {
    Serial.println(F("RESULT: MISMATCH at the motor shaft."));
    Serial.println(F("  Same % every run      -> microstepping is not 16 (check driver jumpers/MOTOR_STEPS_REV)."));
    Serial.println(F("  Random / speed-related -> lost steps: lower speed/accel or raise driver current."));
    Serial.println(F("  (Gear ratio can't be checked from the motor shaft - put the magnet on the plate for that.)"));
  } else {
    Serial.println(F("RESULT: MISMATCH at the plate."));
    Serial.print(F("  If the % error is the same on every run, set:  M92 E"));
    Serial.print(STEPS_PER_DEG / ratio, 3);
    Serial.println(F("   (then M500 to save, and update Configuration.h)"));
    Serial.print(F("  Implied gear ratio: ")); Serial.println(GEAR_RATIO / ratio, 3);
    Serial.println(F("  If it varies between runs -> lost steps or backlash, not a steps/deg error."));
  }
  Serial.print(F("  (measurement resolution about +-")); Serial.print(resPct, 2); Serial.println(F(" %)"));
  Serial.println(F("Type z to zero for the next run."));
}

void handleLine(char *s) {
  while (*s == ' ') s++;
  if (*s == 0) return;
  if (*s == 'z' || *s == 'Z') {
    totalCounts = 0;
    failedReads = 0;
    Serial.println(F("Zeroed. Now rotate the base, then type the commanded angle."));
  } else if (*s == 's' || *s == 'S') {
    printStatus();
  } else {
    report(atof(s));
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);  // 100 kHz: tolerant of jumper wires / weak pull-ups
  Serial.println();
  Serial.println(F("=== Rotary base steps/degree check ==="));
  Wire.beginTransmission(AS5600_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("AS5600 NOT found at 0x36 - check wiring (run as5600_test first)."));
  }
  printStatus();
  Serial.print(F("Config: ")); Serial.print(STEPS_PER_DEG, 3); Serial.print(F(" steps/deg, gear "));
  Serial.print(GEAR_RATIO, 2); Serial.print(F(", magnet on "));
  Serial.println(ENCODER_ON_MOTOR ? F("motor shaft") : F("plate"));
  Serial.print(F("Expected per step: ")); Serial.print(1.0 / STEPS_PER_DEG, 5);
  Serial.print(F(" deg plate = ")); Serial.print(360.0 / MOTOR_STEPS_REV, 4); Serial.println(F(" deg motor"));
  Serial.println(F("Type z, rotate the base, then type the commanded angle (e.g. 90)."));
  sample();
}

void loop() {
  sample();  // read continuously so no wrap-around is missed

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      lineBuf[lineLen] = 0;
      handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }
  }

  static unsigned long lastPrint = 0;
  static long lastPrinted = 0x7FFFFFFF;
  if (millis() - lastPrint >= 250 && totalCounts != lastPrinted) {
    lastPrint = millis();
    lastPrinted = totalCounts;
    Serial.print(F("plate ")); Serial.print(plateDeg(), 2);
    Serial.print(F(" deg   encoder ")); Serial.print(encoderDeg(), 2); Serial.println(F(" deg"));
  }
}
