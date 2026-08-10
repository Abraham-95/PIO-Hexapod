# Hexapod Robot Framework

**PlatformIO-based firmware framework for a 18-DOF hexapod robot using OpenRB-150 and Dynamixel AX-series servos.**

This project is designed as a modular locomotion framework for research and development of **wireless teleoperation**, **inverse kinematics**, **gait generation**, and **IMU-based balance stabilization** on a hexapod robot platform.

---

## Overview

The framework implements a **Finite State Machine (FSM)** architecture to manage robot behaviors such as initialization, standing, sleeping, walking, jumping, and IMU-assisted stabilization. The system is optimized for **real-time control at 125 Hz** and supports wireless control through an external ESP32 communication module.

---

## Hardware Platform

| Component              | Description             |
| ---------------------- | ----------------------- |
| **Main Controller**    | OpenRB-150              |
| **Servos**             | Dynamixel AX-18A        |
| **Degrees of Freedom** | 18 DOF (3 DOF × 6 legs) |
| **IMU**                | BNO08x                  |
| **Wireless Interface** | ESP32 + Bluepad32       |
| **Power Source**       | 3S LiPo Battery         |

---

## Main Features

### Locomotion

* Tripod gait generation
* Forward / backward walking
* Side strafing
* In-place rotation
* Smooth gait interpolation using Bézier curves

### Control System

* Finite State Machine (FSM)
* Real-time inverse kinematics
* Wireless gamepad teleoperation
* UART-based microcontroller communication

### IMU & Stabilization

* Quaternion orientation processing
* Standing stabilization
* Walking stabilization with configurable response dynamics
* Body translation and rotation compensation
* Support polygon based balance correction

### Utilities

* OLED status display
* Debug logging
* CSV telemetry output for research experiments
* Latency measurement utilities

---

## Build Environment

### Requirements

* **PlatformIO**
* **Visual Studio Code**
* **OpenRB-150 platform support**
* **Dynamixel2Arduino library**

---

## Control Loop

The firmware operates with a **125 Hz main loop**:

| Task                    | Typical Frequency |
| ----------------------- | ----------------- |
| Main control loop       | **125 Hz**        |
| IMU logging             | 50 Hz             |
| OLED update             | 10–20 Hz          |
| Wireless control update | 125 Hz            |

---

## Coordinate System

The framework uses a body-centered coordinate convention:

```text
        +Y (Forward)
          ^
          |
- X <-----+-----> +X
          |
          v
       -Y (Backward)

+Z : Upward
-Z : Toward ground
```

---

## Current Capabilities

* [x] Wireless PS4 controller integration
* [x] Real-time UART communication
* [x] 18-DOF inverse kinematics
* [x] Tripod gait locomotion
* [x] Quaternion-based standing stabilization
* [x] Walking stabilization
* [x] OLED monitoring interface
* [x] Experimental telemetry logging

---

## Future Development

Planned improvements:

* Dynamic gait transitions
* Adaptive terrain response
* Foot force / contact sensing
* Visual odometry integration
* Autonomous navigation
* ROS 2 interface support

---

## Project Information

**Project Name:** PIO Hexapod Framework

**Target Platform:** OpenRB-150

**Development Environment:** PlatformIO

**Application:** Research and development of wireless teleoperated hexapod robots with IMU-based balance stabilization.

---

## License

This project is intended for **educational, research, and experimental robotics development**. Adapt and extend the framework according to your hardware configuration and research requirements.
