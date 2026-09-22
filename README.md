# Fire and Rescue Reconnaissance Hexacopter

Senior capstone project for CECS 490A at California State University, Long Beach, developed by team S01-T03.

## Overview

This project develops a hexacopter for fire and rescue reconnaissance. The aircraft carries thermal and RGB cameras and runs computer vision and deep learning onboard to locate heat sources and people. A payload dispenser releases a payload at a designated location.

## Objectives

- Detect hotspots onboard from thermal imagery
- Detect people onboard from RGB imagery
- Dispense a payload on command
- Fly GPS waypoint missions outdoors for testing
- Demonstrate the mission indoors without GPS, within university flight restrictions

Planned extensions include obstacle avoidance, room measurement, and self-directed search.

## System Architecture

```mermaid
flowchart LR
    GCS["Ground Control Station"] <-->|MAVLink| FC["Flight Controller<br/>PX4"]
    FC <-->|MAVLink| PI["Companion Computer<br/>Raspberry Pi 5"]
    CAM["Thermal and RGB Cameras"] --> PI
```
![System Draft](docs/assets/SystemDraft.png)

- **Flight controller:** runs PX4 and handles stabilization, navigation, and failsafes.
- **Companion computer:** a Raspberry Pi 5 runs the mission logic and the detection pipeline, and commands the flight controller over MAVLink.
- **Ground control station:** monitors telemetry and supervises the mission.

## Software

- **Autopilot:** PX4
- **Mission logic:** Python over MAVLink
- **Detection:** computer vision and deep learning on the Raspberry Pi 5
- **Simulation:** PX4 software-in-the-loop (SITL) with Gazebo
- **Tooling:** Python test harness and flight log analysis

## Simulation

Mission software is developed and tested in simulation before hardware flight. From a PX4-Autopilot checkout:

```bash
make px4_sitl gz_x500
```

Mission scripts connect to the simulated vehicle over MAVLink on UDP port 14540, the port PX4 uses for offboard APIs. The simulation currently uses PX4's stock quadcopter model.

## Roadmap

- [x] Build and launch PX4 SITL
- [ ] Fly the simulated vehicle manually from a ground station
- [ ] Fly a scripted mission from Python
- [ ] Hotspot detection
- [ ] Human detection
- [ ] Hardware integration and flight testing