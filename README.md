# UAS Fire Mission — local flight phase

This is a separate proposed next revision based on your three uploaded C++
files. Extract it alongside your repository and compare it before merging.
Its first flight goal is **rise 1 m, hover for 5 host seconds, land, and confirm
automatic disarming**, using PX4 local position. It does not command a real
aircraft unless you explicitly select a flight mode and pass `--execute`.

## What changed

| Layer | Responsibility | Start reading here |
| --- | --- | --- |
| Startup | Parse arguments, connect, choose observation/check/flight | `mission/src/main.cpp` |
| Mission | Sequence flight, check state, handle cancellation/failure | `mission/src/mission/flight_mission.cpp` |
| Vehicle | Own MAVSDK plugins and telemetry subscriptions | `mission/src/vehicle/vehicle.cpp` |
| Shared types | Represent state and commands without SDK types | `mission/src/vehicle/vehicle_interface.hpp` |

Only Vehicle includes/calls MAVSDK. The small `VehicleInterface` lets the same
mission run against a fake vehicle in tests. It has no SDK dependency and is
not another autopilot. The previous connection/local-position teaching methods
remain on Vehicle, but `main` now uses a full timestamped state snapshot.

The flight path uses Offboard local position targets, `Action::arm()`, and
`Action::land()`. It **does not use `Action::takeoff()`**: local ascent and later
local offsets share one position-target mechanism. This is a deliberate
adaptation of the takeoff/land reference example, not a claim that the Action
takeoff API always requires GPS. See [the code walkthrough](docs/phase_2.md).

## Build on your Ubuntu 24.04 machine

Prerequisites: CMake 3.23+, a C++20 compiler, and your existing **MAVSDK 4.1.0**
installation. The supplied CMake project requires that exact SDK version.
From this extracted project's root:

```bash
cmake --preset default
cmake --build --preset default
ctest --preset default
```

For a normal rebuild, repeat only the build command. To clean compiled outputs:

```bash
cmake --build --preset default --target clean
cmake --build --preset default
```

To discard the entire CMake configuration, from this project's root:

```bash
rm -rf build
cmake --preset default
cmake --build --preset default
```

If integrating these sources into your existing repo, merge the source lists
and target settings into its CMake files; these files describe a standalone
project and may omit your repository's other targets. Do not compile your old
Vehicle/main copies alongside the new ones. No `.vscode` directory is needed.

## First SITL run

Terminal 1, using your established simulator command:

```bash
cd ~/Workspace/PX4-Autopilot
HEADLESS=1 PX4_GZ_SIM_RENDER_ENGINE=ogre PX4_SIM_SPEED_FACTOR=0.5 make px4_sitl gz_x500
```

Terminal 2, from this project's root, first observe and then check local state:

```bash
./build/mission udpin://0.0.0.0:14540 --mode observe
./build/mission udpin://0.0.0.0:14540 --mode check
```

Both modes register telemetry but send no arm/movement commands. Start the
following flight test with SITL grounded and disarmed; do not manually run
`commander arm` or `commander takeoff` first:

```bash
./build/mission udpin://0.0.0.0:14540 --mode hover --execute --height 1 --hover 5
```

The program waits for fresh local position, velocity, attitude, health, armed,
in-air, and mode samples. It primes a ground-position setpoint, requests
Offboard, waits for arming readiness, arms normally, and requests the ascent.
The hover clock starts only after arrival and low-speed settling are observed.
Success requires telemetry confirming **grounded and disarmed after landing**.

Check ascent/hover/landing in QGroundControl and inspect the PX4 log. An ACK
means the request was accepted; it does not prove that the motion happened.
If a request fails, retain the program output and PX4 arming/failsafe messages.

## GPS and control limits

This application neither requests GPS coordinates nor checks global/home
position health. **PX4 still needs a usable local estimate** for these position
targets. Standard `gz_x500` can obtain that estimate with simulated GPS: passing
this test does not validate GPS-denied operation. Later indoor work needs the
MTF-01 flow/range setup and PX4 estimator configuration validated separately.

The default software envelope is a 3 m horizontal radius and 2 m above the
recorded launch position. It is an abort check, not a collision boundary or
onboard geofence; a vehicle can cross it before the program reacts.

Ctrl+C requests a controlled abort. When the application still has a connection
and fresh Offboard-mode telemetry after an arm attempt, it requests landing.
If PX4 leaves Offboard, it relinquishes control rather than switching the mode
back. On a lost link it cannot guarantee landing; PX4's configured onboard
failsafes are responsible. No forced arm or forced airborne disarm is used.

All durations are **host wall-clock durations**. Five hover seconds are not
five simulated seconds at a 0.5 simulation speed. Each stream has its own
receipt timestamp; freshness cannot reveal every upstream queue delay or
estimator failure. Blocking SDK requests also have SDK timeouts, so phase
deadlines are not hard real-time limits.

An optional `--mode route --execute --offset 1,0` exercises a one-metre local
north offset and return at hover height. This is a later SITL experiment, not
part of the first hover acceptance test. Offsets are from launch, not from the
previous waypoint. Local north/east are estimator axes, not aircraft forward/right.

## Validation status

On the assistant's machine, the mission/CLI sources compiled with GCC using
`-std=c++20 -Wall -Wextra -Wpedantic -Werror`. All **28 deterministic C++ tests**
passed. A fake vehicle exercises completion checks,
stale/invalid state, cancellation, mode takeover, link loss, ambiguous arming
ACKs, and landing timeouts. These tests do not model PX4 flight dynamics.

This machine does not have MAVSDK, CMake, PX4, or Gazebo.
The MAVSDK adapter/full executable and CMake presets have **not been built
here**, and no SITL or physical flight has been performed. API choices were
checked against the main/v4 documentation, not a local 4.1.0 header build.
The Ubuntu build and SITL acceptance steps above remain required validation.

To run just the C++ decisions on a machine with CMake but without MAVSDK:

```bash
cmake --preset logic-tests
cmake --build --preset logic-tests
ctest --preset logic-tests
```

## Documentation to open alongside the code

- [MAVSDK takeoff and land example](https://mavsdk.mavlink.io/main/en/cpp/examples/takeoff_and_land.html)
- [MAVSDK Offboard guide](https://mavsdk.mavlink.io/main/en/cpp/guide/offboard.html)
- [Offboard API](https://mavsdk.mavlink.io/main/en/cpp/api_reference/classmavsdk_1_1_offboard.html)
- [Telemetry API](https://mavsdk.mavlink.io/main/en/cpp/api_reference/classmavsdk_1_1_telemetry.html)
- [Action API](https://mavsdk.mavlink.io/main/en/cpp/api_reference/classmavsdk_1_1_action.html)
- [PX4 Offboard requirements](https://docs.px4.io/main/en/flight_modes/offboard.html)

Suggested commit after your build/test review:
`feat(mission): add local takeoff hover and landing sequence`

## AI disclosure draft

“OpenAI ChatGPT/Codex assisted in drafting mission software, tests, and
documentation. Generated code requires team review,
compilation against MAVSDK 4.1.0, and simulation/hardware validation. Team
members are responsible for explaining the implementation and reporting the
validation actually performed.” Update this statement with your own work and
your course's submission requirements.
