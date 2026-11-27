# UAS Fire Mission — Development Setup

Working setup for ROS 2 flight software and PX4 SITL in an Ubuntu 24.04 VMware VM. SITL runs PX4 against a simulated aircraft. These instructions cover simulation, not hardware flight.

Already installed and built? Go to [Daily startup](#daily-startup-four-terminals).

## Environment and paths

| Component | Project configuration |
|---|---|
| Operating system | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy Desktop with `ros-dev-tools` |
| Simulation | Gazebo Harmonic, `gz_x500` |
| Rendering | OGRE 1, selected in the launch commands |
| Simulation speed | `PX4_SIM_SPEED_FACTOR=0.5` |
| PX4 connection | uXRCE-DDS over UDP port 8888 |
| Agent version | Micro XRCE-DDS Agent `v2.4.3` |
| Flight software | C++17, built with colcon |
| Editor | VS Code with clangd |
| PX4 checkout | `~/Workspace/PX4-Autopilot` |
| Team repository / ROS workspace | `~/Workspace/UAS_Fire_Mission` |

The current simulation uses the X500 model for software testing. Physical hexacopter configuration is a separate step.

## One-time setup

Skip components that are already installed. Keep the existing working PX4 checkout when using this guide on an established development VM.

### 1. Install the software

1. Install Ubuntu **24.04** in VMware with **Accelerate 3D graphics** enabled.
2. Follow the [ROS 2 Jazzy Ubuntu installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). Choose **Desktop** for the development VM and install the development tools. After configuring the ROS package repository, the packages are:

   ```bash
   sudo apt update
   sudo apt install -y ros-jazzy-desktop ros-dev-tools build-essential cmake git
   ```

3. For a new PX4 installation, use the project's workspace location:

   ```bash
   mkdir -p ~/Workspace
   cd ~/Workspace
   git clone --recursive https://github.com/PX4/PX4-Autopilot.git
   bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
   ```

   Follow the script's instructions and reboot when requested. See the [PX4 Ubuntu development guide](https://docs.px4.io/main/en/dev_setup/dev_env_linux_ubuntu).

4. Install QGroundControl using its [Linux installation instructions](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/getting_started/download_and_install.html).
5. Open the team's existing Git repository at `~/Workspace/UAS_Fire_Mission`.

### 2. Configure the repository's ignore rules

Make sure these entries appear once in the existing root `.gitignore`, before adding dependency repositories:

```gitignore
/build/
/install/
/log/
/.cache/
/compile_commands.json
/src/Micro-XRCE-DDS-Agent/
/src/px4_msgs/
```

Track the team's source package, `src/uas_fire_mission/`, and `setup.md`. The downloaded dependencies and generated files remain local. Ignore rules do not automatically untrack previously committed files.

### 3. Download the dependencies

Run each clone only when its destination folder does not already exist:

```bash
cd ~/Workspace/UAS_Fire_Mission
mkdir -p src
cd src

git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
git clone https://github.com/PX4/px4_msgs.git
```

The Agent's detached-HEAD notice is expected when selecting the `v2.4.3` release tag. The Agent version follows [PX4's ROS 2 setup guide](https://docs.px4.io/main/en/ros2/user_guide#jazzy).

The workspace source directory now contains:

| Directory | Purpose |
|---|---|
| `src/uas_fire_mission/` | Team-owned flight software |
| `src/px4_msgs/` | PX4 message and service definitions for ROS |
| `src/Micro-XRCE-DDS-Agent/` | Bridge between PX4 and ROS 2 |

### 4. Match the interfaces to the PX4 checkout

Our project uses a development checkout of PX4 `main`. Synchronize the interface definitions from that actual checkout so ROS and PX4 use the same data layouts. This replaces definition files inside the downloaded `px4_msgs` dependency.

```bash
cd ~/Workspace/UAS_Fire_Mission/src/px4_msgs || exit

rm -f msg/*.msg srv/*.srv

cp ~/Workspace/PX4-Autopilot/msg/*.msg msg/
cp ~/Workspace/PX4-Autopilot/msg/versioned/*.msg msg/

find ~/Workspace/PX4-Autopilot/srv -maxdepth 2 -type f \
    -name '*.srv' -exec cp -t srv/ {} +
```

PX4's versioned definitions are copied into the flat ROS interface folders. See the [px4_msgs synchronization instructions](https://github.com/PX4/px4_msgs#how-the-definitions-are-kept-in-sync-px4_msgs-quirks).

Repeat this synchronization after changing PX4 revisions. Rebuild PX4 before running the changed firmware, and rebuild the ROS workspace with `colcon build --cmake-force-configure` so added or removed interface files are picked up.

### 5. Build the workspace

From the workspace root, with ROS loaded:

```bash
cd ~/Workspace/UAS_Fire_Mission
source /opt/ros/jazzy/setup.bash

colcon build

source ~/Workspace/UAS_Fire_Mission/install/setup.bash
```

The first build downloads and builds Agent dependencies. Wait for a successful build summary before continuing.

For clangd, create this local link after the package builds:

```bash
cd ~/Workspace/UAS_Fire_Mission
ln -sfn build/uas_fire_mission/compile_commands.json compile_commands.json
```

The link lets clangd read the actual include paths and compiler options. It is covered by the ignore rules above. See [clangd project setup](https://clangd.llvm.org/installation#project-setup).

## Rebuild after editing the flight code

Use **Terminal 4**. Stop its existing node with Ctrl+C if it is still observing telemetry, then:

```bash
cd ~/Workspace/UAS_Fire_Mission
source /opt/ros/jazzy/setup.bash

colcon build --packages-select uas_fire_mission

source ~/Workspace/UAS_Fire_Mission/install/setup.bash
```

This rebuilds the team's package using its already-built dependencies. After changing the dependency definitions themselves, rebuild those dependencies too using the full workspace build above.

## Daily startup: four terminals

**Building compiles the software. Sourcing loads environment settings. Neither starts PX4, Gazebo, or the Agent.**

Use one terminal per process below. Reuse any process already running instead of starting a duplicate. Commands marked `bash` run at Ubuntu's normal `$` prompt.

| Terminal | Process | Keep running during flight? |
|---|---|---|
| 1 | PX4 SITL and Gazebo server | Yes |
| 2 | Gazebo GUI | Yes, to observe the test |
| 3 | Micro XRCE-DDS Agent | Yes |
| 4 | Telemetry check, then the mission node | Yes, until the test completes |

### Terminal 1 — PX4 SITL

```bash
cd ~/Workspace/PX4-Autopilot

HEADLESS=1 PX4_GZ_SIM_RENDER_ENGINE=ogre PX4_SIM_SPEED_FACTOR=0.5 make px4_sitl gz_x500
```

The first launch may compile PX4 and download simulation assets. Keep this terminal open. Once PX4 starts, its `pxh>` prompt accepts PX4 console commands, not Ubuntu shell commands.

The renderer and speed selections apply to this launch only. Keep the renderer selection in the command rather than exporting it in `.bashrc`.

Reference: [PX4 Gazebo simulation](https://docs.px4.io/main/en/sim_gazebo_gz/).

### Terminal 2 — Gazebo GUI

After Terminal 1 has started the simulation server:

```bash
gz sim --render-engine ogre -g
```

The `-g` option opens the GUI separately. Confirm the aircraft is visible and simulation time advances. Press Play if the simulation is paused.

Reference: [Gazebo Harmonic getting started](https://gazebosim.org/docs/harmonic/getstarted/).

### Terminal 3 — DDS Agent

Load both ROS and the project workspace in this terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Workspace/UAS_Fire_Mission/install/setup.bash

MicroXRCEAgent udp4 -p 8888
```

Leave it running. PX4 SITL normally starts its DDS client automatically and connects to this Agent on UDP port 8888. Only one Agent should use this connection.

Reference: [PX4 DDS setup](https://docs.px4.io/main/en/ros2/user_guide#setup-the-agent).

### QGroundControl — open alongside the terminals

Launch QGroundControl using the installed AppImage or desktop shortcut. Confirm it is connected to the simulated vehicle and leave it connected during flight. PX4's default Offboard example expects a ground-station or RC connection before arming.

QGroundControl monitors this test. The ROS node runs the flight sequence. Run a separate QGC waypoint mission only after the ROS flight has finished and landed.

### Terminal 4 — load the environment and verify live data

Every new ROS terminal needs both setup commands:

```bash
cd ~/Workspace/UAS_Fire_Mission

source /opt/ros/jazzy/setup.bash
source ~/Workspace/UAS_Fire_Mission/install/setup.bash
```

- `/opt/ros/jazzy/setup.bash` makes the installed ROS tools available.
- The project's `install/setup.bash` makes its built packages and dependencies available.

Check actual position delivery before starting flight:

```bash
ros2 topic echo /fmu/out/vehicle_local_position_v1 \
    --qos-reliability best_effort --once
```

Wait for one position message and for the command to return. Check that `xy_valid` and `z_valid` are true. Small position variations while stationary are expected from the estimator.

The `_v1` name matches the working PX4 checkout. If a future checkout changes message versions, find its published name with `ros2 topic list -t`.

**If no message arrives, use the troubleshooting section below before running a flight command.** Seeing topic names alone does not prove messages are arriving.

## Run the flight software in Terminal 4

Start Terminals 1–3, connect QGroundControl, and pass the live-position check above first. Run one mission at a time, starting with the simulated aircraft landed and disarmed.

### Observe telemetry

```bash
ros2 run uas_fire_mission mission
```

Prints valid position estimates without starting a flight. Stop observation with Ctrl+C before running a flight.

### Run the complete search-flight sequence

```bash
ros2 run uas_fire_mission mission --ros-args -p fly:=true -p route:=search
```

The default flight is:

1. Wait for fresh, valid ground-state telemetry and preflight checks.
2. Establish Offboard control and confirm normal arming.
3. Climb 1 metre above the captured starting position and settle.
4. Hover for 5 wall-clock seconds.
5. Fly alternating North/South passes across a 1 m by 1 m area, with 0.5 m lane spacing.
6. Return above the captured starting point.
7. Request landing and confirm both landed and disarmed feedback.

The search route is a flight pattern. Camera-based detection is a separate integration task. Use an obstacle-free simulation area; this planner has no obstacle map.

### Select another route

Change the `route` value in the command above:

| `route` value | Flight after takeoff and the initial hover |
|---|---|
| `hover` | Land without horizontal movement |
| `north_return` | Move North, hold, return above the start, and land |
| `square` | Fly North, East, South, and West back to the start, then land |
| `search` | Follow the configured serpentine grid, return, and land |

Omitting `fly:=true` leaves flight disabled. Existing `move:=true` and `square:=true` commands remain supported as route aliases. Choose one selector: `route`, `move`, or `square`.

### Configure the flight

Settings are read when the node starts and stay fixed during that mission. Use decimal values for floating-point ROS parameters, such as `1.0`.

| Parameter | Default | Meaning |
|---|---|---|
| `altitude_m` | `1.0` | Height above the captured starting position; allowed range 0.5–1.5 m |
| `leg_m` | `1.0` | North-return distance or square side length |
| `search_length_m` | `1.0` | Search extent along North |
| `search_width_m` | `1.0` | Search extent along East |
| `lane_spacing_m` | `0.5` | Eastward spacing between search lanes; minimum 0.1 m |
| `hover_s` | `5.0` | Initial hover, in wall-clock seconds; allowed range 0–60 |
| `waypoint_hold_s` | `2.0` | Hold at route corners or search-pass endpoints; allowed range 0–30 s |
| `max_radius_m` | `2.0` | Horizontal software abort radius around the start; configurable from 1–10 m |

For example, a 1.2 m long by 1.0 m wide search:

```bash
ros2 run uas_fire_mission mission --ros-args \
    -p fly:=true -p route:=search \
    -p search_length_m:=1.2 -p search_width_m:=1.0 -p lane_spacing_m:=0.5
```

Configuration is checked before flight requests are published. The planner allows at most 100 waypoints. Dimensions and square corners must fit at least 0.25 m inside `max_radius_m`; increase the radius explicitly if planning a larger SITL route.

All targets use local NED coordinates: North, East, Down. Negative Down offsets mean higher positions. Height and heading stay fixed during horizontal movement. Arrival requires a position error below 0.15 m and speed below 0.20 m/s for ten consecutive timer updates.

Keep Terminals 1–3 running throughout the mission. The timer runs every 100 ms. Mission durations use wall-clock time, including when simulation runs at half speed.

### Completion and interrupted flights

Normal completion returns above the start before landing. The application reports success only after landed and disarmed feedback.

A route timeout, changed position reference, or invalid position can trigger a recovery landing at the current location. A PX4 failsafe, stale aircraft-status feedback, or an external mode change stops the application's flight commands. PX4 retains its configured failsafe behavior. Use QGroundControl to inspect or recover an interrupted simulation flight.

The application checks a 2 m upward displacement threshold as well as the configured horizontal radius. These are software abort checks, not guarantees of physical containment.

The earlier hover and North-return flights were verified in the team's SITL. The consolidated mission logic, square, search planner, and configuration checks have been tested with simulated feedback; run the ROS 2/PX4 integration test on the VM after installing this update.

References: [PX4 ROS 2 Offboard example](https://docs.px4.io/main/en/ros2/offboard_control), [ROS 2 parameters](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Using-Parameters-In-A-Class-CPP.html).

## Troubleshooting

| Symptom | Check |
|---|---|
| Only `/rosout` and `/parameter_events` appear | Ensure PX4 in Terminal 1 and the Agent in Terminal 3 are running. Source both setup files in Terminal 4, then check topics again. |
| Topics exist but no position message arrives | Confirm Gazebo is playing and simulation time advances. Check the Agent's connection output and the PX4 DDS client status below. |
| Missing/stale telemetry warnings during startup | Read the named input: local position, vehicle status, or landing detector. Check that topic and the DDS connection. Flight has not been requested yet. |
| `Package 'uas_fire_mission' not found` | Source the project's `install/setup.bash` in that same terminal after a successful build. |
| Offboard mode or arming is not confirmed | Keep QGroundControl connected and inspect PX4/QGC health-check messages. |
| Gazebo window is blank | Use the OGRE 1 settings in both Terminal 1 and Terminal 2 commands. |
| clangd reports missing ROS or PX4 headers | Build successfully, confirm the compilation-database link exists, and restart clangd in VS Code. |

### Check the PX4 DDS client

In **Terminal 1 at the `pxh>` prompt**, run:

```text
uxrce_dds_client status
```

If it reports that the client is not running, start it at that same PX4 prompt:

```text
uxrce_dds_client start -t udp -h 127.0.0.1 -p 8888
```

Keep the Agent running in Terminal 3, then repeat the live-position check in Terminal 4.

### Inspect the available ROS topics

In **Terminal 4**, after loading both setup files:

```bash
ros2 topic list -t
```

Look for local-position, vehicle-status, and landing-detector topics. The working checkout publishes `/fmu/out/vehicle_local_position_v1`, `/fmu/out/vehicle_status_v4`, and `/fmu/out/vehicle_land_detected`. Version suffixes can change with PX4 revisions.

## Code and documentation

| File | Responsibility |
|---|---|
| `src/uas_fire_mission/src/main.cpp` | Initialize ROS, read route/settings, and run the mission timer |
| `src/uas_fire_mission/src/mission.cpp` | Validate settings, build the waypoint route, and check flight progress |
| `src/uas_fire_mission/src/vehicle.cpp` | Subscribe to PX4 telemetry and publish flight requests |
| `src/uas_fire_mission/include/uas_fire_mission/` | Class declarations and member documentation |

- [ROS 2 C++ subscriber tutorial](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Publisher-And-Subscriber.html#write-the-subscriber-node)
- [PX4 local-position message fields](https://docs.px4.io/main/en/msg_docs/VehicleLocalPosition)
- [PX4 subscriber QoS settings](https://docs.px4.io/main/en/ros2/user_guide#ros-2-subscriber-qos-settings)

Current local-coordinate commands have been tested in SITL. GPS-free indoor hardware flight still requires a separately configured and validated position estimator.
