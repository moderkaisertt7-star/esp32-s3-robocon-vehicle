# ESP32-S3 Autonomous Multi-Sensor Mini Vehicle (ROBOCON)

Autonomous 4WD/2WD robotics platform built on **ESP32-S3** with multiplexed I2C sensors, separated buck power rails, and wireless ESP-NOW teleoperation.

## System Architecture
- **MCU:** ESP32-S3 (dual-core Xtensa LX7)
- **Motor Driver:** TB6612FNG dual-channel MOSFET driver
- **Sensors:** 3x VL53L0X Time-of-Flight (ToF) + MPU6050 IMU via PCA9548A I2C multiplexer
- **Power:** Separated buck converter rails (Mini 560 Pro) to isolate motor transients from logic
- **Wireless:** 2.4 GHz peer-to-peer ESP-NOW joystick link

## Repository Structure
- `firmware/` - ESP32-S3 motor control & sensor integration firmware (PlatformIO / Arduino)
- `espnow_link/` - Dual-node ESP-NOW transmitter (joystick) and receiver (car) sketches
- `simulide/` - Pre-hardware SimulIDE circuit verification files (`.sim1`)
- `docs/` - System wiring schematic (`01_SO_DO_MACH_XE_TU_HANH_REV3.png`)

## Circuit Diagram
![System Wiring Schematic](docs/01_SO_DO_MACH_XE_TU_HANH_REV3.png)

## Author
**Nguyen Le Minh Sang** - Control Engineering & Automation, International University (VNU-HCM)
