# GPS-free SITL search test

Use the existing Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic installation. This tests mission software for the S500 project using PX4's X500 simulation model. Installation is covered in `setup.md`.

The test searches **4.5 m North × 3.25 m East**, with **0.75 m lane spacing**, **1.25 m height above the starting position**, and a **6.0 m horizontal abort radius**. These are our mission parameters, not PX4 example defaults.

## Build the update once

Extract the update into `~/Workspace/UAS_Fire_Mission`, replacing the matching files. In `src/uas_fire_mission/package.xml`, add this beside the other dependencies if missing:

```xml
<depend>std_srvs</depend>
```

In a new terminal:

```bash
cd ~/Workspace/UAS_Fire_Mission
source /opt/ros/jazzy/setup.bash
colcon build --packages-select uas_fire_mission
```

Dependency declarations and services follow the [official ROS 2 C++ service tutorial](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html).

## Terminal 1 — PX4 and Gazebo server

Stop the previous mission and simulation before switching models. Start with the simulated aircraft landed and disarmed. Reuse an Agent already running.

```bash
cd ~/Workspace/PX4-Autopilot
HEADLESS=1 PX4_GZ_SIM_RENDER_ENGINE=ogre PX4_SIM_SPEED_FACTOR=0.5 PX4_SYS_AUTOSTART=4021 make px4_sitl gz_x500_flow
```

`4021` is the flow airframe found in our installed PX4 checkout. PX4 documents the airframe selector, renderer, and speed settings in its [Gazebo simulation guide](https://docs.px4.io/main/en/sim_gazebo_gz/).

At this terminal's **`pxh>` prompt**, check:

```text
param show SYS_AUTOSTART
param show EKF2_GPS_CTRL
commander check
```

Expect airframe `4021`, GPS aiding `0`, and passing preflight checks before flight. If a check fails, read its reported reason instead of bypassing it. [PX4 commander reference](https://docs.px4.io/main/en/modules/modules_system#commander).

## Terminal 2 — Gazebo window

After Terminal 1 starts the server:

```bash
gz sim --render-engine ogre -g
```

Ensure simulation time advances. Open QGroundControl separately and keep it connected; use Gazebo to observe local movement.

## Terminal 3 — DDS Agent

```bash
source /opt/ros/jazzy/setup.bash
source ~/Workspace/UAS_Fire_Mission/install/setup.bash
MicroXRCEAgent udp4 -p 8888
```

Keep this running. [Official PX4 Agent setup](https://docs.px4.io/main/en/ros2/user_guide#setup-the-agent).

## Terminal 4 — Run the decimal-distance search

```bash
cd ~/Workspace/UAS_Fire_Mission
source /opt/ros/jazzy/setup.bash
source ~/Workspace/UAS_Fire_Mission/install/setup.bash

ros2 run uas_fire_mission mission --ros-args \
    -p fly:=true -p route:=search \
    -p altitude_m:=1.25 \
    -p search_length_m:=4.5 -p search_width_m:=3.25 \
    -p lane_spacing_m:=0.75 -p max_radius_m:=6.0
```

The node takes off, hovers, flies six alternating passes, returns above the starting point, and lands. Targets are offsets from the captured starting position, not absolute coordinates:

| Pass | East offset (m) | North movement (m) |
|---|---:|---|
| 1 | 0.00 | 0.0 → 4.5 |
| 2 | 0.75 | 4.5 → 0.0 |
| 3 | 1.50 | 0.0 → 4.5 |
| 4 | 2.25 | 4.5 → 0.0 |
| 5 | 3.00 | 0.0 → 4.5 |
| 6 | 3.25 | 4.5 → 0.0 |

The last lane shift is **0.25 m**, followed by a return to `(0.0, 0.0)`. The planner produces 12 horizontal waypoints, including lane shifts and the final return. The route fits inside the 6 m software abort radius and its 0.25 m planning margin.

## Terminal 5 — Optional pause/resume test

Once Terminal 4 reports **Following the next local waypoint**, open a new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Workspace/UAS_Fire_Mission/install/setup.bash
ros2 service call /mission/pause std_srvs/srv/SetBool "{data: true}"
```

Check for `success: true` and observe the aircraft settle into a hover. Resume in the same terminal **within 30 wall seconds**:

```bash
ros2 service call /mission/pause std_srvs/srv/SetBool "{data: false}"
```

The mission returns toward the interrupted waypoint and repeats its hold before continuing. A service success means the request was accepted, not that the aircraft has already stopped. Takeoff, the initial hover, and landing cannot be paused. An expired pause requests recovery landing and marks the mission unsuccessful.

The call syntax follows [ROS 2's service CLI tutorial](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Services/Understanding-ROS2-Services.html#ros2-service-call).

## What to verify and where to read the code

- The waypoint logs use decimal coordinates and match the offsets above after adding the starting position.
- During pause the horizontal target stays fixed; after resume the route continues without skipping its waypoint.
- Completion is reported only after PX4 confirms landed and disarmed.
- `main.cpp` reads the parameters and connects the ROS service to `Mission::set_paused()`.
- `Mission::make_search_waypoints()` creates offsets; `select_waypoint()` adds the starting position; `set_paused()` changes the target and mission state.
- `Vehicle::hold_position()` publishes the PX4 heartbeat and position target, following the [official PX4 Offboard example](https://docs.px4.io/main/en/ros2/offboard_control).

**Verification performed:** 105 existing mission/pause scenarios and four additional larger decimal-route scenarios passed with simulated feedback. The added checks cover fractional starting coordinates, all 12 route targets, pause/resume, and rejection with an insufficient radius. ROS 2/PX4/Gazebo execution still needs validation on the VM.
