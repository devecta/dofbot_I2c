# DOFBOT Servo Control with LwM2M (Zephyr RTOS)

This project provides a Zephyr-based **IPSO Servo Object (3200)** for remote control via LwM2M and an **I²C driver** for controlling DOFBOT’s bus servos.

It integrates:
- **Custom LwM2M Object** (`ipso_servo.c`) → exposes servos to an LwM2M server
- **I²C Servo Driver** (`dofbot_i2c.c/.h`) → handles low-level servo angle/position control

---

## Features

### LwM2M Object (`ipso_servo.c`)
- Object ID `3200` (IPSO Servo)
- Resources:
  - **5500** → `Digital Output State` (ON/OFF)
  - **5600** → `Servo Angle` (0–180°)
- Up to **6 servo instances** supported
- Default initialization: `/3200/0` … `/3200/5`
- Safe bounds checking and error logging

### DOFBOT I²C Driver (`dofbot_i2c.c`)
- **I²C device**: `i2c2` (`DT_NODELABEL(i2c2)`)
- Functions:
  - `init_i2c()` → initialize bus
  - `servo_set_angle(addr, angle, id)` → set servo angle (0–180°)
  - `servo_set_position(reg, id, pos)` → set raw servo position (96–4000)
  - `servo_read_position(id, *pos)` → read servo position
  - `servo_read_angle(id, *angle)` → read servo angle in degrees
- Safe clamping of values:
  - Angle: `0–180°`
  - Position: `96–4000`

---

## Hardware Requirements

- DOFBOT (or similar bus-servo robotic arm)
- Servo controller board at **I²C address `0x15`**
- Servo registers:
  - Write: `0x11–0x16`
  - Read: `0x31–0x36`
- Zephyr-supported hardware with I²C (e.g., ESP32, STM32, nRF52)

---

## Build Instructions

1. Place the files in your Zephyr project:
