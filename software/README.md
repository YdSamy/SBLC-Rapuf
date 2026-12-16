# Software

Both Arduino sketches are organized into matching sketch folders so they open directly in the Arduino IDE without prompts.

## Sketches

1. **[`MPU6050_Calibration/MPU6050_Calibration.ino`](MPU6050_Calibration/MPU6050_Calibration.ino)**
   - Measures gyroscope (`biasX`, `biasY`, `biasZ` in °/s) and accelerometer (`axOff`, `ayOff`, `azOff` in g) offsets over multiple still rounds.
   - Serial Monitor baud rate: **`115200`**. Send `c` to re-run calibration.

2. **[`0self_balancer/0self_balancer.ino`](0self_balancer/0self_balancer.ino)**
   - Runs a **200 Hz** (`5000 µs`) loop reading the MPU6050 over 400 kHz I²C.
   - Uses a complementary filter (`GYRO_WEIGHT = 0.995`) and PID controller (`Kp = 30.0`, `Ki = 7.0`, `Kd = 0.65`, `setpoint = 2.3`, `INTEGRAL_LIMIT = 60.0`) with anti-windup.
   - Includes fall protection (`FALL_ANGLE = 50.0°`, `RESUME_ANGLE = 3.0°`) and motor deadband/minimum PWM mapping (`DEADBAND = 4.0`, `MIN_PWM = 40`).
   - Set `#define DEBUG 1` to stream `Angle` and `Out` to Serial Monitor (`115200` baud) while tuning.

## Toolchain & Dependencies
- **IDE:** Arduino IDE
- **Libraries:** `Wire.h` (included with the standard Arduino AVR board package).

> **Upload Safety:** Always turn **off** the inline switch on the **12V battery cable** before plugging in USB and uploading sketches from the Arduino IDE.

## Setup & Tuning Workflow
```mermaid
flowchart LR
    S1["1. Upload MPU6050_Calibration.ino"] --> S2["2. Hold Upright & Read Serial (115200)"]
    S2 --> S3["3. Paste biasX/Y/Z & ax/y/zOff into 0self_balancer.ino"]
    S3 --> S4["4. Verify MOTOR_DIR, LEFT_DIR, RIGHT_DIR"]
    S4 --> S5["5. Tune Kp, Ki, Kd & setpoint (DEBUG 1)"]
```
