# UAS Fire Mission

A drone project for finding fires with a thermal camera and confirming them
with RGB video. The intended flow is:

**thermal hotspot → RGB fire confirmation → multi-fire logging and localization.**

## Platform and software

- **Vehicle:** S500 quadcopter. Flight is tested in simulation before physical
  flight.
- **Flight stack:** PX4 (SITL), ROS 2 Jazzy, and Gazebo Harmonic for simulation.
  Mission logic is a C++ ROS 2 package; a Micro XRCE-DDS Agent connects PX4 to
  ROS 2, and QGroundControl is used for monitoring.
- **Onboard computer:** Raspberry Pi 5 running Ubuntu Server 24.04, with a
  Waveshare Thermal USB Camera (B) and a Waveshare OS02K10 RGB USB camera.
  Camera tools are Python: Pysenxor for the thermal camera and OpenCV/V4L2 for
  RGB. The Pi has no ROS 2 and serves an HTTP preview/events endpoint.
- **Development machine:** Ubuntu 24.04 Desktop in VMware with the same ROS 2,
  PX4, and Gazebo stack, plus the project-local Python ML environment.
- **Fire-confirmation ML:** Python 3 with CPU-only PyTorch and torchvision.
  D-Fire is the first dataset; FLAME 3 and a YOLO detector come later.

## Current state

- **Flight simulation:** bounded search routes, a pause/resume service, and a
  mission-state topic.
- **Cameras:** Pi live preview and recording, thermal hotspot detection, and a
  laptop bridge that pauses the mission on a confirmed hotspot.
- **RGB fire confirmation:** the current milestone is an offline binary
  classifier trained from D-Fire only. It answers "fire/smoke or no fire"
  for a whole RGB frame. No model has been trained yet, and it is not connected
  to the mission.
- **Not yet:** live RGB confirmation in the mission, YOLO detection, fire
  tracking, localization, or multi-fire logging.

## Plan

1. **Thermal detection (working):** find persistent hot regions.
2. **RGB confirmation (current):** train and evaluate the binary baseline
   using official D-Fire data, then check it against local room images.
3. **Detection and tracking:** add a YOLO fire/smoke detector, bring in
   FLAME 3 for paired RGB and radiometric thermal imagery, and give each fire
   a persistent track ID.
4. **Localization and logging:** combine camera geometry, vehicle pose, and
   altitude to estimate where each fire is; record one entry per fire.
5. **Mission integration:** use confirmed fires to influence mission
   pause/resume and the launcher.

Later stages wait until the RGB baseline works and is approved.

## Repository map

- `src/uas_fire_mission/` — ROS 2 mission package.
- `scripts/` — camera, thermal, and mission-helper scripts; the ML baseline is
  in `scripts/ml/binary/`.
- `.ml/` — local ML environment, data, and runs (gitignored; no datasets or
  models are committed).
- `setup.md`, `simulation.md`, `scripts/README.md`,
  `fire-confirmation.md` — project documentation.

## Documentation

- [Development setup](setup.md)
- [Flight mission simulation](simulation.md)
- [Cameras, thermal detection, and mission pause](scripts/README.md)
- [RGB fire confirmation](fire-confirmation.md)

See [LICENSE](LICENSE) for the project license.
