# Self-Balancing Robot (Arduino Uno + MPU6050 + L298N)

A two-wheeled self-balancing robot built with an **Arduino Uno**, an **MPU6050** 6-axis IMU, and an **L298N** dual H-bridge motor driver, programmed using the **Arduino IDE**. The firmware runs a **200 Hz** control loop using a complementary filter and a PID controller with anti-windup and motor deadband compensation.

---

## Repository Structure

```text
├── hardware/                  # Wiring schematic, pinouts, and BOM
│   ├── README.md
│   ├── wiring-schematic.png
│   ├── arduino-uno-pinout.png
│   ├── l298n-pinout.png
│   └── mpu6050-pinout.jpg
├── software/                  # Arduino sketches (IDE-ready folders)
│   ├── README.md
│   ├── 0self_balancer/
│   │   └── 0self_balancer.ino
│   └── MPU6050_Calibration/
│       └── MPU6050_Calibration.ino
├── 3d/                        # 3D-printable chassis files
│   ├── README.md
│   └── Balancer.stl
├── media/                     # Test & demo videos + README GIF previews
│   ├── demo-1.gif
│   ├── demo-1.mp4
│   ├── demo-2.gif
│   └── demo-2.mp4
├── .gitignore
└── README.md
```

---

## Hardware & Pinout

### Components
- **Microcontroller:** Arduino Uno (Rev3)
- **IMU Sensor:** MPU6050 (I²C address `0x68`)
- **Motor Driver:** L298N Dual H-Bridge
- **Actuators:** 2× DC Geared Motors
- **Power:** Battery pack (inline power switch on the **12V battery cable**, with common ground to the Arduino Uno)
- **Chassis:** Custom 3D-printed frame ([`3d/Balancer.stl`](3d/Balancer.stl))

### Wiring Table

#### MPU6050 → Arduino Uno
| MPU6050 Pin | Arduino Uno Pin | Notes |
|---|---|---|
| `VCC` | `5V` | Power |
| `GND` | `GND` | Common ground |
| `SDA` | `A4` | I²C Data |
| `SCL` | `A5` | I²C Clock (400 kHz) |

#### L298N → Arduino Uno & Power
| L298N Pin | Connection | Notes |
|---|---|---|
| `ENA` | `D5` (PWM) | Motor A speed (**remove jumper**) |
| `IN1` | `D11` | Motor A direction |
| `IN2` | `D10` | Motor A direction |
| `IN3` | `D9` | Motor B direction |
| `IN4` | `D6` | Motor B direction |
| `ENB` | `D3` (PWM) | Motor B speed (**remove jumper**) |
| `+12V` | 12V battery cable (via inline switch) | Motor power supply — **turn off during USB code uploads** |
| `GND` | Battery `-` **and** Arduino `GND` | Common ground required |

> See [`hardware/README.md`](hardware/README.md) for the full wiring schematic and individual module pinouts.

![Wiring Schematic](hardware/wiring-schematic.png)

---

## System Architecture & Control Loop

### Hardware & Signal Flow
```mermaid
flowchart LR
    BAT["Battery Pack (12V / GND)"] -->|"12V Cable via Power Switch"| L298N["L298N Motor Driver"]
    BAT -.->|Common GND| UNO["Arduino Uno"]
    MPU["MPU6050 IMU (0x68)"] -->|"I2C 400 kHz (SDA A4, SCL A5)"| UNO
    UNO -->|"PWM (D5, D3) + DIR (D11, D10, D9, D6)"| L298N
    L298N -->|OUT1 / OUT2| MA["Left DC Motor"]
    L298N -->|OUT3 / OUT4| MB["Right DC Motor"]
```

### 200 Hz Balancing Control Loop
```mermaid
flowchart TD
    A["Read MPU6050 Raw Accel & Gyro (200 Hz)"] --> B["Complementary Filter (0.995 Gyro + 0.005 Accel)"]
    B --> C{"|angle| > FALL_ANGLE (50°)?"}
    C -- Yes --> D["Stop Motors & Reset Integral"]
    D --> E{"|angle - setpoint| < RESUME_ANGLE (3°)?"}
    E -- No --> D
    E -- Yes --> F["Resume Control"]
    C -- No --> F
    F --> G["PID Controller (Kp=30.0, Ki=7.0, Kd=0.65) + Anti-Windup"]
    G --> H["Deadband (> 4.0) & Min PWM (40-255) Mapping"]
    H --> I["Drive Left & Right Motors via L298N"]
```

---

## Software & Setup

> **Toolchain & Dependencies:** Built and uploaded with the **Arduino IDE**. Both sketches only use the built-in Arduino `Wire.h` library—no external libraries are required.
>
> **Safety Note:** Turn **off** the inline power switch on the **12V battery cable** before connecting the Arduino Uno over USB to upload code. This prevents the motors from running unexpectedly and protects the Uno during code-pushing sessions.

### 1. Calibrate the MPU6050
1. Open [`software/MPU6050_Calibration/MPU6050_Calibration.ino`](software/MPU6050_Calibration/MPU6050_Calibration.ino) in the Arduino IDE.
2. Set `GRAVITY_AXIS` (`1` = X, `2` = Y, `3` = Z) and `GRAVITY_SIGN` (`1` or `-1`) to match how the sensor is mounted on your robot.
3. Upload the sketch, open the **Serial Monitor at `115200` baud**, and hold the robot still in its upright position.
4. Copy the printed `biasX/Y/Z` and `axOff/ayOff/azOff` values.

### 2. Upload the Balancing Firmware
1. Open [`software/0self_balancer/0self_balancer.ino`](software/0self_balancer/0self_balancer.ino).
2. Paste your calibrated offsets into the `CALIBRATION OFFSETS` section.
3. Adjust settings if needed:
   - `USE_PITCH` (`1` = pitch around Y-axis, `0` = roll around X-axis)
   - `MOTOR_DIR`, `LEFT_DIR`, `RIGHT_DIR` (`1` or `-1` to match wheel direction)
   - `Kp`, `Ki`, `Kd`, and `setpoint` for PID tuning (`DEBUG 1` prints `Angle` and `Out` over Serial at `115200` baud)
4. Select **Arduino Uno** and upload.

> See [`software/README.md`](software/README.md) for detailed tuning and safety parameters (`FALL_ANGLE`, `RESUME_ANGLE`, `DEADBAND`, `MIN_PWM`).

---

## 3D Model & Demo Media

- **3D Model:** [`3d/Balancer.stl`](3d/Balancer.stl) — see [`3d/README.md`](3d/README.md).
- **Demo Videos:**

| Demo 1 | Demo 2 |
|---|---|
| ![Demo 1](media/demo-1.gif) | ![Demo 2](media/demo-2.gif) |
| [Full Video (MP4)](media/demo-1.mp4) | [Full Video (MP4)](media/demo-2.mp4) |
