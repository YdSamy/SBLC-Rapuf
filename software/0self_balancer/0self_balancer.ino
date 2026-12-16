#include <Wire.h>

// ---- CALIBRATION OFFSETS ----
// Gyro offsets are measured at every boot (AUTO_GYRO_CAL 1), so these are only fallback values.
float biasX = 3.4291, biasY = -0.5351, biasZ = 0.2122;  // gyro offsets (deg/s)
// Calibrated accelerometer offsets (fine balance angle is tuned via 'setpoint' below).
float axOff = 0.0813, ayOff = -0.0097, azOff = 0.2004;  // accel offsets (g)

// ---- SETTINGS ----
const uint8_t MPU = 0x68;
#define USE_PITCH 1      // 1 = tips around Y axis (pitch), 0 = around X (roll)
#define MOTOR_DIR 1      // -1 if wheels run away from the fall
#define LEFT_DIR 1       // -1 to reverse left motor
#define RIGHT_DIR 1      // -1 to reverse right motor
#define DEBUG 0         // 1 = print angle/output to Serial Monitor (needs USB)
#define AUTO_GYRO_CAL 0  // 1 = measure gyro offsets at every power-up (hold robot still ~2 s) / 0 = use the biasX/Y/Z values above

// Gyro range: +-500 deg/s (register 0x1B = 0x08), sensitivity 65.5 LSB per deg/s
const float GYRO_SCALE = 65.5;

// ---- FILTER ----
const float GYRO_WEIGHT = 0.995;  // trust the gyro more, accelerometer only corrects slow drift

// ---- PID ----
// output = Kp*error + integral + Kd*rate, error = angle - setpoint
float Kp = 30.0;       // push back strength 38.9
float Ki = 7.0;        // add LAST 7.0
float Kd = 0.65;       // damping, reduces wobble 0.7
float setpoint = 2.3;  // balance angle (deg): read it with DEBUG 1 while the robot balances by hand
const float INTEGRAL_LIMIT = 60.0;  // max contribution of the I term

// ---- MOTORS ----
const int MIN_PWM = 40;          // PWM where motors just start turning
const float DEADBAND = 4.0;      // output below this is ignored (no relay chatter near upright)
const float LEFT_TRIM = 1.0;    // left power scale
const float RIGHT_TRIM = 1.0;   // right power scale
const float FALL_ANGLE = 50.0;   // stop motors past this angle
const float RESUME_ANGLE = 3.0;  // restart when this close to setpoint

// ---- L298N PINS ----
const uint8_t ENA = 5, IN1 = 11, IN2 = 10;  // motor A: speed (PWM), direction pins
const uint8_t ENB = 3, IN3 = 9, IN4 = 6;    // motor B: speed (PWM), direction pins

// ---- SENSOR VALUES ----
float ax, ay, az;           // acceleration (g)
float gx, gy, gz;           // rotation speed (deg/s)
float roll = 0, pitch = 0;  // filtered angles (deg)
float angle = 0, rate = 0;  // balance angle and its rotation speed
float integral = 0;
bool fallen = false, mpuOk = false;
uint8_t failCount = 0;

// ---------------- MPU6050 ----------------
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

bool readMPU() {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  int16_t rax = read16(), ray = read16(), raz = read16();
  read16();  // temperature (unused)
  int16_t rgx = read16(), rgy = read16(), rgz = read16();
  ax = rax / 16384.0 - axOff;
  ay = ray / 16384.0 - ayOff;
  az = raz / 16384.0 - azOff;
  gx = rgx / GYRO_SCALE - biasX;
  gy = rgy / GYRO_SCALE - biasY;
  gz = rgz / GYRO_SCALE - biasZ;
  return true;
}

// Measures the gyro offsets at power-up (robot must be still).
void calibrateGyro() {
  float sx = 0, sy = 0, sz = 0;
  int n = 0;
  biasX = biasY = biasZ = 0;
  for (int i = 0; i < 500; i++) {
    if (readMPU()) {
      sx += gx;
      sy += gy;
      sz += gz;
      n++;
    }
    delay(3);
  }
  if (n > 0) {
    biasX = sx / n;
    biasY = sy / n;
    biasZ = sz / n;
  }
}

// ---------------- MOTORS ----------------
// speed: -255 (reverse) to +255 (forward)
void setMotor(int speed, uint8_t en, uint8_t inA, uint8_t inB) {
  digitalWrite(inA, speed > 0);
  digitalWrite(inB, speed < 0);
  analogWrite(en, constrain(abs(speed), 0, 255));
}

void stopMotors() {
  setMotor(0, ENA, IN1, IN2);
  setMotor(0, ENB, IN3, IN4);
}

// Smooth deadband: nothing below DEADBAND, then ramps from MIN_PWM up to 255.
void driveMotors(float out) {
  out *= MOTOR_DIR;
  int pwm = 0;
  if (fabs(out) > DEADBAND) {
    pwm = MIN_PWM + (int)((fabs(out) - DEADBAND) * (255 - MIN_PWM) / (255.0 - DEADBAND));
    if (out < 0) pwm = -pwm;
  }
  setMotor((int)(pwm * LEFT_TRIM) * LEFT_DIR, ENA, IN1, IN2);
  setMotor((int)(pwm * RIGHT_TRIM) * RIGHT_DIR, ENB, IN3, IN4);
}

// ---------------- ANGLE ----------------
void updateAngle(float dt) {
  float accRoll = atan2(ay, az) * 180.0 / PI;
  float accPitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
  // complementary filter
  roll = GYRO_WEIGHT * (roll + gx * dt) + (1.0 - GYRO_WEIGHT) * accRoll;
  pitch = GYRO_WEIGHT * (pitch + gy * dt) + (1.0 - GYRO_WEIGHT) * accPitch;
#if USE_PITCH
  angle = pitch;
  rate = gy;
#else
  angle = roll;
  rate = gx;
#endif
}

// ---------------- SETUP ----------------
void setup() {
#if DEBUG
  Serial.begin(115200);
#endif
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();

  Wire.begin();
  Wire.setClock(400000);
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);
  Wire.write(0);  // wake up
  mpuOk = (Wire.endTransmission() == 0);
  if (!mpuOk) return;    // MPU not found: check wiring
  mpuWrite(0x1A, 0x03);  // low-pass filter
  mpuWrite(0x1B, 0x08);  // gyro range +-500 deg/s
  delay(1000);           // hold the robot upright and still
#if AUTO_GYRO_CAL
  calibrateGyro();
#endif

  if (readMPU()) {
    roll = atan2(ay, az) * 180.0 / PI;
    pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
  }
}

// ---------------- LOOP ----------------
void loop() {
  if (!mpuOk) return;

  static uint32_t last = micros();
  uint32_t now = micros();
  if (now - last < 5000UL) return;  // 200 Hz
  float dt = (now - last) / 1000000.0;
  last = now;

  if (!readMPU()) {
    if (++failCount > 10) {
      stopMotors();
      integral = 0;
    }
    return;
  }
  failCount = 0;

  updateAngle(dt);
  float error = angle - setpoint;

  if (fabs(angle) > FALL_ANGLE) fallen = true;
  if (fallen) {
    stopMotors();
    integral = 0;
    if (fabs(error) < RESUME_ANGLE) fallen = false;
    return;
  }

  // Anti-windup: only integrate while the output is not saturated
  if (fabs(Kp * error + integral + Kd * rate) < 255) {
    integral += Ki * error * dt;
  }
  integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  float output = constrain(Kp * error + integral + Kd * rate, -255, 255);
  driveMotors(output);

#if DEBUG
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();
    Serial.print(F("Angle:"));
    Serial.print(angle, 1);
    Serial.print(F(",Out:"));
    Serial.println(output, 0);
  }
#endif
}
