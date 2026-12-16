#include <Wire.h>

const uint8_t MPU = 0x68;

// SETTINGS YOU CAN CHANGE

//   1 = X axis up,  2 = Y axis up,  3 = Z axis up (board lying flat)
// For a robot with the board mounted vertically, pick the axis that
// points to the sky when the robot is perfectly balanced.
#define GRAVITY_AXIS 3

// Set to -1 if that axis points DOWN (towards the floor) instead of up.
#define GRAVITY_SIGN 1

const int   ROUNDS        = 5;     // how many successful rounds to average
const int   SAMPLES       = 1000;  // readings per round (more = more accurate)
const int   COUNTDOWN_SEC = 5;     // seconds to get your hands off the board
const int   MOVE_LIMIT    = 300;   // max gyro spread (raw units, ~2.3 deg/s) before , a round is rejected because the board moved

// SENSOR VALUES (same labels as the main project)
float ax, ay, az;                  // acceleration in g (1 g = gravity)
float gx, gy, gz;                  // rotation speed in deg/s

// Final results (averaged over all rounds)
float biasX = 0, biasY = 0, biasZ = 0;   // gyro offsets in deg/s
float axOff = 0, ayOff = 0, azOff = 0;   // accelerometer offsets in g

bool mpuOk = false;

// MPU6050 low-level functions
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t read16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

// Reads the RAW sensor numbers (no conversion, no offsets).
// Raw numbers give the most accurate averages.
bool readRaw(int16_t &rax, int16_t &ray, int16_t &raz,
             int16_t &rgx, int16_t &rgy, int16_t &rgz) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);                       // start of accel data
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  rax = read16(); ray = read16(); raz = read16();
  read16();                               // temperature (not used)
  rgx = read16(); rgy = read16(); rgz = read16();
  return true;
}

// One calibration round.
// Returns true if the board stayed still, false if it moved.
// Outputs: average gyro (deg/s) and average accel error (g).
bool calibrateRound(float &rGx, float &rGy, float &rGz,
                    float &rAx, float &rAy, float &rAz) {
  long sumAx = 0, sumAy = 0, sumAz = 0;
  long sumGx = 0, sumGy = 0, sumGz = 0;
  int16_t minGx = 32767, minGy = 32767, minGz = 32767;
  int16_t maxGx = -32768, maxGy = -32768, maxGz = -32768;
  int n = 0;

  for (int i = 0; i < SAMPLES; i++) {
    int16_t a1, a2, a3, g1, g2, g3;
    if (readRaw(a1, a2, a3, g1, g2, g3)) {
      sumAx += a1; sumAy += a2; sumAz += a3;
      sumGx += g1; sumGy += g2; sumGz += g3;
      if (g1 < minGx) minGx = g1;  if (g1 > maxGx) maxGx = g1;
      if (g2 < minGy) minGy = g2;  if (g2 > maxGy) maxGy = g2;
      if (g3 < minGz) minGz = g3;  if (g3 > maxGz) maxGz = g3;
      n++;
    }
    delay(3);
  }
  if (n < SAMPLES / 2) return false;      // too many I2C errors

  if ((maxGx - minGx) > MOVE_LIMIT ||
      (maxGy - minGy) > MOVE_LIMIT ||
      (maxGz - minGz) > MOVE_LIMIT) return false;

  // Gyro offset = the average reading while still (should be 0).
  rGx = (sumGx / (float)n) / 131.0;       // 131 LSB per deg/s (+-250 deg/s range)
  rGy = (sumGy / (float)n) / 131.0;
  rGz = (sumGz / (float)n) / 131.0;

  // Accelerometer average in g.
  float mAx = (sumAx / (float)n) / 16384.0;   // 16384 LSB per g (+-2 g range)
  float mAy = (sumAy / (float)n) / 16384.0;
  float mAz = (sumAz / (float)n) / 16384.0;

  // Expected values: 0 g on the two horizontal axes, 1 g on the "up" axis.
  float expX = 0, expY = 0, expZ = 0;
  if (GRAVITY_AXIS == 1) expX = GRAVITY_SIGN;
  if (GRAVITY_AXIS == 2) expY = GRAVITY_SIGN;
  if (GRAVITY_AXIS == 3) expZ = GRAVITY_SIGN;

  // Accel offset = what we measured minus what we should have measured.
  rAx = mAx - expX;
  rAy = mAy - expY;
  rAz = mAz - expZ;
  return true;
}

void runCalibration() {
  Serial.println();
  Serial.println(F("====================================================="));
  Serial.println(F("  MPU6050 CALIBRATION"));
  Serial.println(F("====================================================="));
  Serial.println(F("Put the MPU in its balanced (upright) position."));
  Serial.println(F("KEEP IT STILL. Do not touch the board or the table."));

  // Countdown so you can take your hands off
  for (int s = COUNTDOWN_SEC; s > 0; s--) {
    Serial.print(F("Starting in "));
    Serial.print(s);
    Serial.println(F(" s ... KEEP STILL"));
    delay(1000);
  }

  float totGx = 0, totGy = 0, totGz = 0;
  float totAx = 0, totAy = 0, totAz = 0;
  int done = 0;
  int attempts = 0;

  // Repeat until we have good rounds (max 3x attempts)
  while (done < ROUNDS && attempts < ROUNDS * 3) {
    attempts++;
    Serial.print(F("Round "));
    Serial.print(done + 1);
    Serial.print(F("/"));
    Serial.print(ROUNDS);
    Serial.print(F(" ... KEEP STILL ... "));

    float rGx, rGy, rGz, rAx, rAy, rAz;
    if (calibrateRound(rGx, rGy, rGz, rAx, rAy, rAz)) {
      totGx += rGx; totGy += rGy; totGz += rGz;
      totAx += rAx; totAy += rAy; totAz += rAz;
      done++;
      Serial.println(F("OK"));
    } else {
      Serial.println(F("MOVEMENT DETECTED - repeating this round"));
      delay(1500);                        // give you time to let go
    }
  }

  if (done == 0) {
    Serial.println(F("# FAILED: board kept moving or I2C errors. Try again (send c)."));
    return;
  }

  // Average of all good rounds = final offsets.
  biasX = totGx / done;  biasY = totGy / done;  biasZ = totGz / done;
  axOff = totAx / done;  ayOff = totAy / done;  azOff = totAz / done;

  printResults(done);
}

// Prints the results as lines you can COPY and PASTE into the robot code.
void printResults(int rounds) {
  Serial.println();
  Serial.print(F("Calibration finished using "));
  Serial.print(rounds);
  Serial.println(F(" good rounds."));
  Serial.println();
  Serial.println(F("====== COPY THESE LINES INTO YOUR ROBOT CODE ======"));
  Serial.println();

  Serial.println(F("// ---- GYROSCOPE OFFSETS (deg/s) ----"));
  Serial.println(F("// Value the gyro reads while NOT moving. Subtract it from every"));
  Serial.println(F("// gyro reading:  gx = rawGx / 131.0 - biasX;"));
  Serial.print(F("float biasX = "));  Serial.print(biasX, 4);
  Serial.println(F(";   // gyro X offset. Used for: roll rate"));
  Serial.print(F("float biasY = "));  Serial.print(biasY, 4);
  Serial.println(F(";   // gyro Y offset. Used for: pitch rate"));
  Serial.print(F("float biasZ = "));  Serial.print(biasZ, 4);
  Serial.println(F(";   // gyro Z offset. Used for: yaw rate (turning)"));
  Serial.println();

  Serial.println(F("// ---- ACCELEROMETER OFFSETS (g) ----"));
  Serial.println(F("// Error of the accelerometer. Subtract it from every accel reading:"));
  Serial.println(F("//   ax = rawAx / 16384.0 - axOff;"));
  Serial.print(F("float axOff = "));  Serial.print(axOff, 4);
  Serial.println(F(";   // accel X offset (g). Fixes tilt reading on X"));
  Serial.print(F("float ayOff = "));  Serial.print(ayOff, 4);
  Serial.println(F(";   // accel Y offset (g). Fixes tilt reading on Y"));
  Serial.print(F("float azOff = "));  Serial.print(azOff, 4);
  Serial.println(F(";   // accel Z offset (g). Fixes tilt reading on Z"));
  Serial.println();

  Serial.println(F("// ---- SAME OFFSETS IN RAW UNITS (for the MPU6050 offset registers) ----"));
  Serial.print(F("int gyroOffsetX = "));  Serial.print((int)(biasX * 131.0));
  Serial.println(F(";   // raw gyro X offset (LSB). 131 LSB = 1 deg/s"));
  Serial.print(F("int gyroOffsetY = "));  Serial.print((int)(biasY * 131.0));
  Serial.println(F(";   // raw gyro Y offset (LSB)"));
  Serial.print(F("int gyroOffsetZ = "));  Serial.print((int)(biasZ * 131.0));
  Serial.println(F(";   // raw gyro Z offset (LSB)"));
  Serial.print(F("int accelOffsetX = ")); Serial.print((int)(axOff * 16384.0));
  Serial.println(F(";   // raw accel X offset (LSB). 16384 LSB = 1 g"));
  Serial.print(F("int accelOffsetY = ")); Serial.print((int)(ayOff * 16384.0));
  Serial.println(F(";   // raw accel Y offset (LSB)"));
  Serial.print(F("int accelOffsetZ = ")); Serial.print((int)(azOff * 16384.0));
  Serial.println(F(";   // raw accel Z offset (LSB)"));
  Serial.println();

  // Starting angle the robot will think it has if it is perfectly upright.
  Serial.println(F("// ---- REFERENCE: angle shown by the accelerometer after correction ----"));
  Serial.println(F("// Should be about 0.0 when the robot is balanced. If your robot"));
  Serial.println(F("// balances at a different angle, use that as your setpoint."));
  Serial.println(F("// roll  = atan2(ay, az) * 180 / PI;"));
  Serial.println(F("// pitch = atan2(-ax, sqrt(ay*ay + az*az)) * 180 / PI;"));
  Serial.println();
  Serial.println(F("====================================================="));
  Serial.println(F("Send  c  to calibrate again."));
}

void setup() {
  Serial.begin(115200);                   // set Serial Monitor to 115200
  delay(200);
  Wire.begin();                           // Uno: SDA = A4, SCL = A5
  Wire.setClock(400000);

  Wire.beginTransmission(MPU);
  Wire.write(0x6B);
  Wire.write(0);                          // wake the MPU up
  mpuOk = (Wire.endTransmission() == 0);

  if (!mpuOk) {
    Serial.println(F("# MPU6050 NOT FOUND - check wiring (SDA=A4, SCL=A5)"));
    return;
  }
  mpuWrite(0x1A, 0x03);                   // low-pass filter: less vibration noise
  Serial.println(F("# MPU6050 OK"));
  delay(100);
  runCalibration();                       // starts automatically
}

void loop() {
  // Type  c  in the Serial Monitor to run the calibration again.
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'c' && mpuOk) runCalibration();
  }
}
