# Hardware & Wiring

This folder contains the circuit schematic, module pinouts, and wiring reference for the self-balancing robot.

## Full Wiring Schematic

![Wiring Schematic](wiring-schematic.png)

## Pinout Connections

### MPU6050 → Arduino Uno
| MPU6050 | Arduino Uno | Function |
|---|---|---|
| `VCC` | `5V` | 5V power input |
| `GND` | `GND` | Ground |
| `SDA` | `A4` | I²C Serial Data |
| `SCL` | `A5` | I²C Serial Clock |

### L298N Motor Driver → Arduino Uno & Power
| L298N | Connection | Function |
|---|---|---|
| `ENA` | `D5` (PWM) | Motor A speed control (**jumper removed**) |
| `IN1` | `D11` | Motor A direction |
| `IN2` | `D10` | Motor A direction |
| `IN3` | `D9` | Motor B direction |
| `IN4` | `D6` | Motor B direction |
| `ENB` | `D3` (PWM) | Motor B speed control (**jumper removed**) |
| `+12V` | Battery `+` | Motor supply |
| `GND` | Battery `-` + Arduino `GND` | Common ground |

## Module Pinout References

| Arduino Uno | L298N | MPU6050 |
|---|---|---|
| ![Arduino Uno Pinout](arduino-uno-pinout.png) | ![L298N Pinout](l298n-pinout.png) | ![MPU6050 Pinout](mpu6050-pinout.jpg) |
