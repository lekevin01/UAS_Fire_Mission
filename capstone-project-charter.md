# Directed Airflow System — Project Charter & Technical Reference

**Senior Capstone · Fall 2026 – Spring 2027**

---

## 1. Charter

Two sentences. Same system, same code, two audiences. Every decision below gets tested against them.

**Product framing (committee, poster, Design Day):**
> One smart controller makes a room full of cheap fans intelligent — personalized cooling at a fraction of the cost and power of air conditioning.

**Engineering framing (interviews, résumé, technical reviews):**
> Centralized multi-target tracking with sensor fusion and real-time effector assignment over a deterministic bus.

**The decision rule:** if a proposed feature serves neither sentence, cut it.

### In scope
- One controller serving multiple fans
- Person detection, tracking, and fan assignment in real time
- Two physical fan nodes, plus a simulated fleet to prove scalability
- Measured performance data, not claims

### Out of scope (say this out loud when asked)
- Mains-voltage motor control — safety, and most programs prohibit it
- Motorized tilt in the fall — manual tilt, like every pedestal fan
- Per-fan cameras or per-fan LiDAR — defeats the cost thesis
- Cloud, phone app, voice control — not engineering, just surface area

---

## 2. What the system is

A small controller unit mounts on a wall or a low stand. It holds a camera and a LiDAR. It watches the room.

Fans sit around the room on stands. Each has a motor, a pivoting head, and a small circuit board. Nothing on a fan looks intelligent from the outside — that is deliberate, and it is why the design stays cheap.

One cable runs from the controller to the fans, carrying both power and data. The controller works out where people are, decides which fan should cover whom, and sends each fan a heading and a speed about twenty times a second. The fans obey. They never see the camera and never know a person exists.

**All intelligence is bought once. Fans stay dumb and cheap. Adding a fan costs almost nothing.**


![How the system works](system-overview.svg)


---

## 3. Hardware

### Controller unit — build one

| Item | Approx. cost | Role |
|---|---|---|
| Raspberry Pi 5, 4 GB | $60 | Runs Linux and all perception, tracking, and allocation |
| Camera Module 3 | $25 | Identifies people and gives bearing |
| RPLIDAR C1 | $100 | 360° range; works in darkness; maps room geometry |
| CAN HAT (MCP2515-based) | $25 | Connects the Pi to the fan bus |
| PSU + SD card | $20 | — |
| BME280 temp/humidity | $8 | Environmental logging for the comfort argument |

**Controller subtotal ≈ $238**

### Fan node — build two

| Item | Approx. cost | Role |
|---|---|---|
| STM32G431 board (WeAct or Nucleo) | $8–12 | CAN controller is on-chip — no external controller needed |
| SN65HVD230 / TJA1051 transceiver | $3 | CAN physical layer |
| 140–200 mm 24 V axial fan, 4-wire | $25–45 | PWM speed input **and** tachometer output |
| NEMA 17 + TMC2209 driver | $14 | Pan axis |
| AS5600 magnetic encoder | $4 | Measures actual heading — proves commanded vs. achieved |
| Wiring, buck converter, connectors | $10 | — |

**Per fan ≈ $65 prototype. At production volume the added electronics are roughly $8–10 per fan** — MCU, transceiver, driver, encoder, PCB — on top of a fan and motor you would buy anyway.

### Shared / bench

| Item | Approx. cost | Role |
|---|---|---|
| CANable 2.0 | $36 | Bus debugging. Non-negotiable — you will not diagnose CAN blind |
| 24 V 5 A supply | $20 | — |
| Wire, 120 Ω terminators, connectors | $25 | — |
| Anemometer | $0–35 | Check the department lab before buying |

**Total system ≈ $500 for a two-fan build.**

### Why the fan is 140–200 mm, not a PC fan
A larger diameter delivers the same airflow at the target with a lower exit velocity — quieter, less power. The prototype stays on DC for bench safety; the production story is a 400 mm BLDC pedestal fan, which draws roughly half the power of an induction motor. That power figure is the core of the affordability argument.

### Why manual tilt
Every pedestal fan already works this way: motorized pan, hand-set tilt. Matching the product convention costs nothing and removes a motor, driver, bracket, and control loop. Leave room on the mount to motorize it in spring.

**Note:** a 2D LiDAR scans one horizontal slice — bearing and range, no height. If tilt gets motorized later, height must come from the camera.

---

## 4. Communications — three layers

Each layer is independent. This is deliberate: a failure or a cut in one layer does not take down the others.

| Layer | Link | Carries | Criticality |
|---|---|---|---|
| Control | CAN, 500 kbps | Fan headings and speeds; fan status | **Hard real-time. Required.** |
| Compute | ROS 2 topics, on the Pi | Detections, tracks, commands | Soft real-time. Required. |
| Telemetry | MQTT over WiFi/Ethernet | Dashboard data | Not real-time. **Optional.** |

### Why CAN and not WiFi (have this answer ready)
1. Every fan needs a power cable regardless. CAN adds two conductors inside a cable already being run. **Zero additional cable runs.**
2. Deployment assumes no network infrastructure. CAN needs none.
3. One radio for the whole room instead of one per fan.
4. Differential twisted pair survives right next to PWM-driven motors.
5. Bounded latency. Linux vision is not deterministic; the actuation path must be.

### CAN message set — freeze this in week 2

| CAN ID | Message | Rate | Payload |
|---|---|---|---|
| `0x080` | Heartbeat (controller → all) | 10 Hz | sequence counter, system mode |
| `0x100+n` | Fan command | 50 Hz | pan_cmd i16 (0.1°), tilt_cmd i16, duty u8 (%), mode u8, counter + CRC u8 |
| `0x200+n` | Fan status | 10 Hz | pan_actual i16, tilt_actual i16, rpm u16, fault flags u8 |
| `0x300+n` | Telemetry | 1 Hz | temp i8, RH u8, current u16 |

Two features worth building, both of which read as professional:
- **Rolling counter + CRC** in the command frame, so a node rejects stale or corrupted commands. This is the AUTOSAR end-to-end protection pattern — name it in your report.
- **Heartbeat timeout.** If a node hears nothing for 300 ms it reverts to a safe default sweep. This is your answer when an interviewer asks what happens when the controller dies.

### Bus load — your scalability number
An 8-byte standard CAN frame at 500 kbps occupies roughly 260 µs of wire time. Three nodes at the rates above produce about **5% bus load**. Holding a 40% ceiling for latency headroom, **one bus supports roughly 30 fans.**

Measure this and put it on a slide. It quantifies the entire centralized-compute thesis in one number.

---

## 5. ROS 2 layout

ROS 2 Jazzy on Ubuntu 24.04. Seven nodes:

| Node | Subscribes | Publishes | Job |
|---|---|---|---|
| `camera_driver` | — | `/image_raw` | Camera frames |
| `lidar_driver` (rplidar_ros) | — | `/scan` | 360° range scan |
| `perception` | `/image_raw` | `/detections` | Finds people, outputs bearings |
| `fusion` | `/detections`, `/scan` | `/targets` | Pairs camera bearings with LiDAR ranges |
| `tracker` | `/targets` | `/tracks` | Keeps identity across frames; estimates motion |
| `allocator` | `/tracks`, `/fan_status` | `/fan_cmd` | Decides which fan covers whom |
| `can_bridge` (ros2_socketcan) | `/fan_cmd` | `/fan_status` | Translates topics ↔ CAN frames |

Only `can_bridge` touches hardware. Everything above it is testable without a single fan built.

### What ROS 2 gives you free
- **rosbag2** — records every topic. Your data collection requirement, solved. Also your demo-day insurance: if live hardware fails, play the bag.
- **rviz2** — live view of the room, LiDAR scan, tracked people, and fan headings as arrows. This is your demo visual.

Gazebo is optional and probably not worth the time. rviz2 plus the simulated node below is enough.

---

## 6. Simulation strategy

Write a `fan_sim` node that impersonates a fan node on a **virtual CAN interface** (`vcan0`, built into Linux):

- Accepts the same `0x100+n` commands
- Models the head pivoting at a realistic slew rate
- Replies with `0x200+n` status frames

**The allocator cannot tell it from a real fan.** That property is the whole point.

What this buys:
1. Develop the entire stack before any hardware exists
2. Run the full system in CI with no hardware attached
3. Demo 30 fans while owning 2
4. Monte Carlo experiments — synthetic walking paths, compare tracking strategies, report results

---

## 7. MQTT — the optional layer

**Purpose:** get telemetry from the Pi to a laptop dashboard. Nothing else.

An `mqtt_bridge` node subscribes to `/tracks` and `/fan_status` and republishes as JSON to a Mosquitto broker on the Pi. The laptop subscribes and displays — Grafana if you want it polished, MQTT Explorer if you just want to prove it works.

**Why it is safely optional:** no part of the control loop touches it. Cut it and the system is unaffected. If time runs out, rosbag2 already recorded everything and you plot it in Python afterward.

Build this only after Milestone 3.

---

## 8. How the pieces serve the goals

| Component | Product framing | Engineering framing |
|---|---|---|
| One camera + one LiDAR for the room | Cost is bought once, not per fan | Centralized acquisition sensor |
| Camera + LiDAR combined | Works at night, works when facing away | Multi-sensor data fusion |
| Track identity across frames | Fan doesn't lose you when you move | Track initiation, maintenance, deletion |
| Assigning fans to people | Everyone gets covered fairly | Effector–target assignment |
| Handoff as someone crosses the room | Seamless coverage | Track handoff between effectors |
| Aiming ahead of a walker | Air arrives where you will be | Intercept / lead computation |
| CAN bus | Cheap, no network needed | Deterministic control network |
| Heartbeat + CRC | Fan fails safe | Fault tolerance and graceful degradation |

**Present the right column as structural analogy, never as a claim to have built a weapons system.** Engineers respect "this is the same problem shape" and immediately distrust overselling. The honest version is the stronger one.

---

## 9. Milestones

Fall is roughly 15 weeks. Front-load the electrical path — the mechanical build is what eats semesters.

| # | Weeks | Deliverable | Status |
|---|---|---|---|
| M0 | 1–2 | Charter written. CAN message set frozen. Parts ordered. | |
| M1 | 3–5 | One fan node pivots on command over CAN. Encoder confirms actual heading. | |
| M2 | 6–8 | Camera + LiDAR fused. One person tracked. Heading published to `/fan_cmd`. | |
| M3 | 9–11 | Two physical fans. Allocator assigns. Handoff works as a person crosses. | |
| M4 | 12–14 | Simulated fleet. Bus load measured. Latency budget measured. | |
| M5 | 15 | Fall demo + rosbag recorded as backup | |

Spring: lead prediction, learned zones from LiDAR, Monte Carlo study, and — if M1–M4 landed clean — motorized tilt or a fan-mounted confirmation sensor.

**M1 and M2 are the schedule risk.** Everything after them is refinement.

---

## 10. Metrics to collect

Not features. Numbers.

1. **Tracking error** — degrees, over time, while the target moves
2. **Time on target** — percentage of time the airflow actually covers the person
3. **Latency budget** — broken out per stage: capture → detect → fuse → track → allocate → CAN → actuate → settle. Almost no student produces this. It is the best slide in the deck.
4. **Bus load vs. fan count** — measured at 2 fans, extrapolated to 30
5. **Cost per fan vs. fan count** — showing controller cost amortizing

---

## 11. Failure answers — rehearse these

Interviewers probe failure modes more than features. Graceful degradation is the clearest signal of engineering maturity.

| Question | Answer |
|---|---|
| Camera fails or room goes dark? | LiDAR continues; presence and range still available |
| LiDAR fails? | Camera continues; range degrades to estimate from image |
| A fan node stops responding? | Controller flags it, reassigns coverage to remaining fans |
| Controller dies? | Heartbeat timeout; fans revert to safe default sweep |
| Two people cross paths? | Data association keeps identity through the crossing |
| Corrupted CAN frame? | CRC and rolling counter reject it; last valid command holds |

---

## 12. Working rules

- **Freeze interfaces early.** The CAN message set and ROS topic names are contracts. Once frozen, every piece is independently testable — and if a teammate delivers nothing, `fan_sim` fills the gap and your demo still runs.
- **Build a fallback at every layer.** Simulated node, recorded video, rosbag for demo day. Live demos fail.
- **Commit under your own name, frequently, with real messages.** At grading and in interviews, the git history is the evidence of who did the work.
- **Give isolated work to non-contributors** — enclosure, poster, BOM spreadsheet. Nothing on the critical path.
- **Order long-lead items first.** LiDAR and fans ship slowest.

---

## 13. Decision log

Keep appending. Interviewers ask *why*, and a written record beats memory.

| Decision | Chosen | Rejected | Reason |
|---|---|---|---|
| Fan bus | CAN | WiFi/MQTT per fan, RS-485 | No infrastructure needed; noise immunity next to motors; bounded latency; one radio not N |
| Sensor placement | On controller | On each fan | Fan-mounted camera is blind wherever the fan isn't pointing; also N cameras breaks cost thesis |
| Range sensing | LiDAR | Camera-only, ToF per fan | Works in darkness; cost amortizes across fans; enables learned zones |
| Tilt | Manual | Motorized | Matches product convention; removes a full axis from fall scope |
| Fan size | 140–200 mm DC | 120 mm PC fan | Larger diameter delivers the same airflow at lower exit velocity — quieter, less power |
| Fan count | 2 real + simulated fleet | 1 real, or 4+ real | 2 proves multi-node and handoff; simulation proves scale at no cost |

---

*Last updated: 25 August 2026*
