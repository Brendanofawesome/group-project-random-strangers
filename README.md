# Automatic Dodgeball Turret

> Automatic Dodgeball Turret for Defence and ATTACK!

## Team

| Name | GitHub | Email |
|------|--------|-------|
| Zoya Shamak | [@ZoyaS](https://github.com/ZoyaS) | zoya.shamak@sjsu.edu |
| Isa Pudiyapura | [@github210878](https://github.com/github210878) | isa.pudiyapura@sjsu.edu |
| Eric Huang | [@eiechuang](https://github.com/eiechuang) | eric.huang01@sjsu.edu |
| Brendan Parvin | [@brendanofawesome](https://github.com/Brendanofawesome) | brendan.parvin@sjsu.edu |

**Advisor:** [Prof. Wencen Wu]

---

# Project Design  

## Problem Statement  

**Dodgeball is a timeless game of skill and agility. We hope to fix that!**  
With our turret, you no longer need any particular ability to:
 - aim and fire dodgeballs at targets
 - defend against incoming dodgeballs using *hit-to-kill* 

# Proof-of-Concept Scope

## Overall Goal
Demonstrate a functional prototype capable of detecting, tracking, aiming at, and launching an interceptor toward a dodgeball target.

## Current Functionality
Demonstrate a working 2-axis gimbal system that can be controlled by a Jetson Orin Nano  
Implement ball tracking and trajectory estimation  
Implement flywheel motors and a solenoid loader for automatic launching*  
**Although our launch system is built, the flywheel imbalance causes strong vibrations when spinning at high speed. Our solenoid arm is also too short to push the ball into the wheels. Therefore, the current launch system functions more as a demonstrator rather than a final product*

## Missing Functionality
Launch system that auto-fires and is powerful enough to hit a moving target several feet away  
Ability to model the interceptor trajectory to plan where to fire for intercept  

# Project Status

## Status Legend

- ✅ Complete
- ❌ Abandoning
- 🚧 In progress
- ⬜ Not started

## 1. Mechanical System

- 🚧 **Fully functional mechanical system**
  - ✅ Gimbal with control in both yaw and pitch axes
    - ✅ Virtual model
    - ✅ Physical model
    - ✅ Testing
  - 🚧 Flywheel-based dodgeball launching system
    - ✅ Flywheel design
    - ✅ Launch-trigger design
    - ❌ Testing

## 2. Electrical System

- ✅ **Fully functional electrical system**
  - ✅ Yaw motor operating with position feedback
  - ✅ Pitch motor operating with position feedback
  - ✅ Slip ring installed on the yaw axis
  - ✅ Flywheel ESCs operating with feedback
  - ✅ Motor power supply operational
  - ✅ JST-style electrical connections implemented

## 3. Motor-Control System

- 🚧 **System for configuring and controlling motor parameters**
  - ✅ I2C Drivers for Jetson
  - ✅ I2C Drivers for Launch Controller
  - ✅ I2C Driver for Gimbal Controllers
  - ✅ Motor parameters persist across resets
  - ✅ Web-server control interface

## 4. Targeting and Firing System

- 🚧 **Targeting and Firing system**
  - ✅ Camera-to-gimbal coordinate transformation
  - ✅ Interceptor Trajectory Estimation
  - ❌ Web-server control for firing at an arbitrary point on the camera view
  - ✅ Intercept-time and position calculator
  - ✅ Target tracking and trajectory estimation
  - ✅ Firing safety interlocks
  - ✅ Launch confirmation and failure detection

## 5. System Integration

- ❌ End-to-end operation from target detection to firing
- ✅ Communication between the Jetson and all motor controllers
- ❌ Emergency-stop functionality
- ✅ Startup, shutdown, and fault-recovery behavior
- ❌ Repeatable firing accuracy testing
- ❌ System performance and latency measurements
    

---

# Implementation  

## Screenshots  
| Feature | Screenshot |
|---------|------------|

## Tech Stack

| Function | Category | Technology | Runs On |
|---|---|---|---|
| Command and control interface | Frontend | Next.js | Jetson |
| System command processing | Backend | fastAPI Python service | Jetson |
| Target interception planning | Planning | Intercept Optimizer in Python | Jetson |
| Trajectory estimation | Planning | Kalman Filter in Python | Jetson |
| Target recognition | Sensing | YOLOv26 | Jetson |
| Depth measurement and Tracking | Sensing | ZED 2i Stereo Camera and ZED SDK | Jetson |
| Motor-controller communication | Communication | Custom I2C protocol | Jetson and Microcontrollers |
| Gimbal position control | Low-level control | Hall-Effect Angle Sensing and SimpleFOC | Pitch Motor Controllers (2×ESP32) |
| Flywheel speed control | Movement | ESC Feedback Control | Flywheel Controller (ESP32) |

## System Architecture Diagram
<img width="100%" alt="Dodgeball Defense Machine System Architecture drawio (3)" src="https://github.com/user-attachments/assets/5baeaf5e-4709-4545-beaf-d42d407f0178" />

# Getting Started  
 
## Mechanical 
Please examine the [SolidWorks assembly](/hardware/3D%20Models/Turret.SLDASM)  
Fabricate the wood parts and 3D print all the 3D-printed parts.  
You will need a metric machine screw set and a brass threaded insert set.  

## Electrical   
Connect microcontrollers to peripherals and update the code to fit your pin assignments.  
You will probably need a slip ring to pass wires through the yaw axis. There is room for a slip ring in the pitch axis, but our team did not use one.  
Pick a motor power supply that is low enough to keep your motors and motor drivers happy.  

## Software  
all our code is located Within [software/Firmware_Targets](/software/Firmware_Targets/)  
The Gimbal controller code needs to be configured to compile for the correct axis each time you flash. The settings are in config.h  
The Flywheel controller code may require a different DSHOT library if you are not using the ESP32C3 microcontroller  
The main Jetson applictaion is located in [Jetson/demo](software/Firmware_Targets/Jetson/demo/). There you will find a README.md for instructions.  

---

# License

This project is licensed under the [LGPLv3 License](www.gnu.org/licenses/lgpl-3.0.en.htm) - see the [LICENSE](LICENSE.md) file for details.

---

*CMPE 195A/B - Senior Design Project | San Jose State University | Spring 2026*
