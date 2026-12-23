# Flight mission simulation

Use the existing Ubuntu 24.04, ROS 2 Jazzy, PX4, and Gazebo Harmonic installation. The physical project is an S500 quadcopter; this test uses the working X500 simulator with simulated GPS. This revision adds a configurable rectangular flight area. GPS-free positioning and physical indoor flight remain separate validation tasks; these bounds do not detect walls.

## Install this revision and build

Extract the complete package into `~/Workspace/UAS_Fire_Mission`, replacing the matching files under `src/uas_fire_mission/`. It includes the package dependencies, launch file, and profile. If you previously customized the maintainer/license metadata, retain those values in `package.xml`.

In a new terminal:

```bash
cd ~/Workspace/UAS_Fire_Mission
source /opt/ros/jazzy/setup.bash
colcon build --packages-select uas_fire_mission
```

Wait for a successful build. The [ROS 2 service tutorial](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html) explains dependency declarations and the same build process.

## Terminal 1 — PX4 server (headless)

Start with the previous mission stopped and the simulated aircraft landed. Stop the old simulation and close its Gazebo window before restarting. Use the original working launch:

```bash
cd ~/Workspace/PX4-Autopilot
HEADLESS=1 PX4_GZ_SIM_RENDER_ENGINE=ogre PX4_SIM_SPEED_FACTOR=0.5 make px4_sitl gz_x500
```

Keep this running. Open QGroundControl in the same VM and keep it connected. [Official PX4 Gazebo setup](https://docs.px4.io/main/en/sim_gazebo_gz/).

In QGroundControl, turn **Virtual Joystick** off so it cannot fight the mission's Offboard control. Leave PX4 controller parameters at their defaults; this mission does not require speed tuning.

## Terminal 2 — DDS Agent

Reuse an Agent already running. Otherwise:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Workspace/UAS_Fire_Mission/install/setup.bash
MicroXRCEAgent udp4 -p 8888
```

Keep this running. [Official PX4 Agent setup](https://docs.px4.io/main/en/ros2/user_guide#setup-the-agent).

## Terminal 3 — Load the mission profile

```bash
cd ~/Workspace/UAS_Fire_Mission
source /opt/ros/jazzy/setup.bash
source ~/Workspace/UAS_Fire_Mission/install/setup.bash
ros2 launch uas_fire_mission mission.launch.xml
```

This default launch **only observes telemetry**. Stop it with Ctrl+C. To execute the flight:

```bash
ros2 launch uas_fire_mission mission.launch.xml fly:=true
```

Expected sequence: take off, hover, follow the search route, return above the start, land, and confirm disarming.

## Terminal 4 — Gazebo window (optional)

The stack runs headless; QGroundControl shows the flight. If you want to watch in Gazebo too, start it after the mission is running:

```bash
gz sim --render-engine ogre -g
```

On this VMware VM, opening the Gazebo window after the stack is up keeps the desktop responsive. Skip this terminal if you do not need the window.

## Change the mission in one file

Edit `src/uas_fire_mission/config/search.yaml`, rebuild, and relaunch. Parameters are read once at startup.

| Setting | Profile value | Meaning |
|---|---:|---|
| `route` | `search` | Alternatives: `hover`, `north_return`, `square` |
| `altitude_m` | 1.25 | Height above the captured starting position |
| `search_length_m` | 4.5 | Room X search extent, in metres |
| `search_width_m` | 3.25 | Room Y search extent, in metres |
| `lane_spacing_m` | 0.75 | Room Y spacing between passes |
| `max_radius_m` | 6.0 | Additional horizontal abort radius around takeoff |
| `room_x_min_m`, `room_x_max_m` | -0.75, 5.25 | Allowed room X offsets from takeoff |
| `room_y_min_m`, `room_y_max_m` | -0.75, 4.0 | Allowed room Y offsets from takeoff |
| `room_yaw_deg` | 0.0 | Room X direction: 0 = local North; +90 = local East |
| `max_height_m` | 2.0 | Upward displacement limit from takeoff |
| `leg_m` | 3.75 | Used by `north_return` and `square` |
| `hover_s` | 5.0 | Initial hover, in wall seconds |
| `waypoint_hold_s` | 2.0 | Hold at pass endpoints, in wall seconds |

This search has six alternating passes at room Y offsets `0.0`, `0.75`, `1.5`, `2.25`, `3.0`, and `3.25` m. The final lane shift is 0.25 m. All 12 waypoints are offsets from the captured starting position, including the final return. The route must fit 0.25 m inside the configured radius.

## What the room limits mean

The origin is the captured takeoff position. At the default yaw of zero, room X/Y follow PX4 local North/East. `room_yaw_deg` rotates both the route and its boundary together; aircraft heading alone does not define the room axes. The room footprint is configured, not discovered.

The shipped rectangle is **6.0 by 4.75 m in simulation**: X from -0.75 to 5.25, Y from -0.75 to 4.0. The 4.5 by 3.25 m search is inside it. All units are metres; decimal values are supported.

- Before control starts, the node rejects a route unless takeoff and every waypoint fit 0.25 m inside both the rectangle and the radius. The flight altitude must be at least 0.25 m below `max_height_m`.
- During flight, including pause, crossing an estimated-position limit requests Land and cancels the route. While waiting for Land mode, the node holds the measured position instead of continuing toward the old waypoint. Recovery landing ends with an unsuccessful mission result.
- Selecting another mode in QGroundControl or by RC stops mission commands. The node does not switch back to Offboard or resume automatically.

These are **aircraft-centre software limits**, not wall coordinates or guaranteed containment. For a real room, choose limits inside the walls with clearance for the aircraft, braking, and measured estimator error. Optical flow does not detect walls and may drift. No obstacle avoidance, mapping, or hardware-ready room dimensions are supplied. [PX4 optical-flow documentation](https://docs.px4.io/main/en/sensor/optical_flow).

## Test operator landing in simulation

While the search is running, select **Land** from QGroundControl's flight-mode selector. The aircraft should land, and the ROS node should report that PX4 left Offboard and stop. An unsuccessful mission exit is expected because the search was interrupted. This checks mode handover, not the physical transmitter or receiver. Later, assign an RC flight-mode switch position to **Land**, using [QGroundControl Flight Modes setup](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/flight_modes_px4.html). Do not assign it to Kill. [PX4 Land mode](https://docs.px4.io/main/en/flight_modes_mc/land) requires a valid local position estimate and disarms after landing by default.

The profile/launch arrangement uses [standard ROS 2 parameter files](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Launch/Using-ROS2-Launch-For-Large-Projects.html#loading-parameters-from-yaml-file) and the [ROS 2 XML launch format](https://design.ros2.org/articles/roslaunch_xml.html).

## Vision integration: pause and resume

The `/mission/pause` service lets vision software or the laptop hotspot bridge interrupt waypoint flight without changing PX4 communication code. The service is always advertised: when the node is launched without `fly:=true`, or when the aircraft is not in waypoint flight, it returns `success=false` with a reason instead of disappearing.

For a manual test, wait for `Following the next local waypoint` in the mission terminal. In a new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Workspace/UAS_Fire_Mission/install/setup.bash
ros2 service call /mission/pause std_srvs/srv/SetBool "{data: true}"
```

Observe the aircraft settle. Resume in that same terminal within the pause limit (default 30 wall seconds, configured by `pause_timeout_s` in `config/search.yaml`):

```bash
ros2 service call /mission/pause std_srvs/srv/SetBool "{data: false}"
```

`std_srvs` supplies this standard request/response type: `data` is the request; `success` and `message` are the response. A repeated pause request reports “Already paused”; a resume request when not paused reports “Not paused; nothing to resume.” Success means the request was accepted, not that the aircraft has already stopped. Resume returns toward the interrupted waypoint and restarts its hold. Takeoff, the initial hover, and landing cannot be paused. An expired pause requests landing and marks the mission unsuccessful. [Official service CLI](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Services/Understanding-ROS2-Services.html#ros2-service-call).

The node also publishes `/mission/state` at 10 Hz (transient-local, reliable) so operators and the bridge can observe the actual phase instead of inferring it from the service response:

```bash
ros2 topic echo /mission/state --once
```

The message reports `phase` (`waiting`, `travel`, `hold_waypoint`, `paused`, `landing`, etc.), `paused`, `pause_remaining_s`, waypoint progress, route, and the last transition message. When launched without `fly:=true`, it reports `phase=disabled` and `flight_enabled=false`.

`fly:=true` is an explicit SITL opt-in for automatic flight; it is not a real-aircraft arming or authorization mechanism.

## Understand the code

| File | Responsibility |
|---|---|
| `config/search.yaml` | Mission dimensions and timings |
| `launch/mission.launch.xml` | Load the profile and the explicit flight-enable argument |
| `msg/MissionState.msg` | State message published on `/mission/state` |
| `src/main.cpp` | Read settings, serve pause/resume, publish state, and run the 100 ms timer |
| `src/mission.cpp` | Plan waypoints, sequence flight, check feedback, and handle pause/landing |
| `src/vehicle.cpp` | Receive PX4 telemetry and command results; publish flight requests |
| `include/uas_fire_mission/` | Class declarations and member documentation |

Mission startup streams setpoints before requesting Offboard. Only after PX4 confirms Offboard and passes its arming checks does the node request normal arming. Unconfirmed mode requests retry once per second, up to the existing timeout. Telemetry confirms progress; an accepted command alone does not. [Official PX4 Offboard example](https://docs.px4.io/main/en/ros2/offboard_control).

The terminal now logs changes in PX4 mode and readiness, plus unsuccessful command results addressed to this companion. Detailed sensor/arming failures still come from PX4/QGroundControl.

## Verification limits

Validated in the VM: a full 12-waypoint SITL flight completed, pause/resume was exercised during waypoint flight, and a held hotspot paused the mission once and then resumed. Detector reacquisition and bridge behavior are covered by the automated tests. Real-aircraft behavior, GPS-free indoor positioning, and physical sensor validation remain separate tasks.
