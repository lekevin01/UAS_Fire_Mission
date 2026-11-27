# UAS Fire Mission — Development Setup

Ubuntu 24.04, ROS 2 Jazzy, PX4 SITL, and Gazebo Harmonic in VMware.
Already installed and built? Go to [Daily startup](#daily-startup).

Installation follows the official guides linked below. Commands use our existing workspace paths. The renderer and simulation-speed settings are our tested VM settings.

## 1. Install the development environment

Skip software already installed on the working VM.

### VMware and Ubuntu

Follow [PX4's Windows virtual-machine setup](https://docs.px4.io/main/en/dev_setup/dev_env_windows_vm), using **Ubuntu 24.04 Desktop**. Enable **Accelerate 3D graphics** before installing Ubuntu and complete the guide's VMware Tools setup.

### PX4 and Gazebo

Follow [PX4's Ubuntu development setup](https://docs.px4.io/main/en/dev_setup/dev_env_linux_ubuntu). For a new installation, use our directory:

```bash
mkdir -p ~/Workspace
cd ~/Workspace
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
```

Complete the script's instructions and reboot. Keep an existing working PX4 checkout in place.

### ROS 2

Follow the official [ROS 2 Jazzy Ubuntu installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). Complete its system setup, install **Desktop** and **development tools**, and run its verification example.

### QGroundControl

Follow the official [QGroundControl Linux installation guide](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/getting_started/download_and_install.html), including its dependencies and AppImage permissions.

## 2. Set up the ROS workspace

Official reference: [PX4 ROS 2 guide — Installation & Setup](https://docs.px4.io/main/en/ros2/user_guide#installation-setup).

Our existing Git repository, `~/Workspace/UAS_Fire_Mission`, is the ROS workspace. The guide calls its example workspace `~/ros2_px4_ws`; use our path instead.

For a new workspace, clone the dependencies as shown in PX4's **Setup ROS 2 workspace** and **Setup the Agent** sections. Skip each clone if its folder already exists:

```bash
mkdir -p ~/Workspace/UAS_Fire_Mission/src
cd ~/Workspace/UAS_Fire_Mission/src

git clone https://github.com/PX4/px4_msgs.git
git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
```

PX4 requires matching message definitions in the firmware and `px4_msgs`. Follow the official guide's matching branch/tag instructions for the PX4 version being used. A branch called `main` changes over time; the name alone does not guarantee two existing checkouts match. Keep the current working dependencies in place.

Our flight package is `src/uas_fire_mission/`. No additional ROS workspace or example package is required to run it.

Project repository rule: keep these entries in the root `.gitignore`:

```gitignore
/build/
/install/
/log/
/.cache/
/compile_commands.json
/src/px4_msgs/
/src/Micro-XRCE-DDS-Agent/
```

## 3. Build

Open a new terminal:

```bash
cd ~/Workspace/UAS_Fire_Mission
source /opt/ros/jazzy/setup.bash
colcon build
```

Wait for a successful build. This follows [PX4's workspace build](https://docs.px4.io/main/en/ros2/user_guide#setup-ros-2-workspace) and the [ROS 2 colcon tutorial](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html).

## Daily startup

Use four terminals. Keep each process running and reuse processes already running. Open QGroundControl separately and keep it connected to SITL.

### Terminal 1 — PX4 and Gazebo server

```bash
cd ~/Workspace/PX4-Autopilot
HEADLESS=1 PX4_GZ_SIM_RENDER_ENGINE=ogre PX4_SIM_SPEED_FACTOR=0.5 make px4_sitl gz_x500
```

PX4 documents `make px4_sitl gz_x500` and these launch settings in its [Gazebo simulation guide](https://docs.px4.io/main/en/sim_gazebo_gz/). We select headless operation, OGRE 1, and half speed for the working VM.

The simulator starts PX4's DDS client automatically. No manual client-start command is part of normal startup.

### Terminal 2 — Gazebo window

After Terminal 1 starts the simulation:

```bash
gz sim --render-engine ogre -g
```

This opens the GUI for the running server. Ensure simulation time is advancing.
Reference: [Gazebo Harmonic — Getting Started](https://gazebosim.org/docs/harmonic/getstarted/).

### Terminal 3 — DDS Agent

```bash
source /opt/ros/jazzy/setup.bash
source ~/Workspace/UAS_Fire_Mission/install/setup.bash
MicroXRCEAgent udp4 -p 8888
```

Reference: [PX4 — Setup the Agent](https://docs.px4.io/main/en/ros2/user_guide#setup-the-agent).

### Terminal 4 — Our project

Load both environments in each new terminal used to run the project:

```bash
cd ~/Workspace/UAS_Fire_Mission
source /opt/ros/jazzy/setup.bash
source ~/Workspace/UAS_Fire_Mission/install/setup.bash
```

Observe telemetry:

```bash
ros2 run uas_fire_mission mission
```

## Run a flight

These commands belong to our flight package; they are not commands from PX4's example. Its control interface is based on the official [ROS 2 Offboard example](https://docs.px4.io/main/en/ros2/offboard_control).

Keep Terminals 1–3 running. In Terminal 4, stop telemetry observation with Ctrl+C. Start with the simulated aircraft landed and disarmed:

```bash
ros2 run uas_fire_mission mission --ros-args -p fly:=true -p route:=hover
```

Use `north_return`, `square`, or `search` instead of `hover` to select another route. Run one mission at a time.

The baseline `gz_x500` launch does not establish GPS-free operation. Optical-flow simulation is a separate validation step.

## Rebuild after code changes

Stop the mission node. Open a new terminal and repeat the commands in **Build**, then reload both environments in Terminal 4 before running again.

## If something fails

| Problem | Check |
|---|---|
| Package not found | Build successfully, then source both setup files in the terminal running the project. |
| No fresh telemetry | Keep PX4 and the Agent running and ensure Gazebo is playing. See [PX4 ROS 2 troubleshooting](https://docs.px4.io/main/en/ros2/user_guide#troubleshooting). |
| Arming rejected | Read PX4/QGroundControl's health messages and keep QGroundControl connected. |
| Editor errors while the build succeeds | Use [clangd's official project setup](https://clangd.llvm.org/installation#project-setup) to check its compilation database. |
