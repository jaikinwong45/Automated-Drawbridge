# Automated Drawbridge System

**McMaster University | Automation Technology Engineering | Fall 2026**
<img width="1206" height="657" alt="image" src="https://github.com/user-attachments/assets/d8dc0baf-1790-4363-afc1-e5c15230f176" />

## Project Overview

An automated drawbridge prototype developed using Arduino and LabVIEW. The system integrates ultrasonic sensors, ambient light sensing, traffic lights and servo motor control to coordinate vehicle traffic and boat passage.

The project was developed collaboratively by a team of four students.

## Key Features

- Bidirectional boat detection using two ultrasonic sensors.
- Automated bridge raising and lowering using a servo motor.
- Green, yellow and red traffic light sequencing.
- Automatic streetlights based on ambient light levels.
- Sensor hysteresis to prevent unwanted switching.
- Automatic and manual operating modes.
- Serial communication between Arduino and LabVIEW at 9600 baud.
- Boat counting, clearance detection and alarm functionality.
- Six-state finite state machine (FSM).

## System Operation

1. During normal operation, the bridge remains lowered and the traffic light is green.
2. Ultrasonic sensors detect an approaching boat.
3. The traffic light changes to yellow and then red to stop vehicle traffic.
4. The servo motor raises the drawbridge.
5. The system monitors boat passage and clearance.
6. Once the boat has cleared, the bridge lowers and normal traffic resumes.

The streetlights operate independently using an ambient light sensor.

## Hardware Components

- Arduino
- Two ultrasonic distance sensors
- Ambient light sensor
- Servo motor
- Red, yellow and green LEDs
- Four white streetlight LEDs
- Buzzer
- Breadboard and wiring

## Software and Technologies

- Arduino IDE
- C++
- NI LabVIEW
- UART Serial Communication
- Finite State Machine (FSM)
- Sensor and Actuator Integration

## Project Files

| File | Description |
| --- | --- |
| drawbridge_main_ino.ino | Arduino control logic |
| Drawbridge_project.vi | LabVIEW program |

## Engineering Concepts

- Embedded systems
- Industrial automation
- Sensor-based control
- Human-machine interface (HMI)
- Sequential control logic
- Safety interlocks
