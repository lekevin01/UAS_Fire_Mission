# PX4 SITL Development Environment: VMware + Ubuntu 24.04

Setup guide for running PX4 SITL with Gazebo inside a VMware virtual machine on Windows. SITL (software-in-the-loop) runs the PX4 flight software on the PC against a simulated vehicle.

Links were checked on October 14, 2026. PX4 links point to the `main` docs, which match the branch cloned in section 4.2.

## 1. Overview

- **Host OS:** Windows, VMware Workstation Pro
- **Guest OS:** Ubuntu 24.04 LTS
- **Simulator:** Gazebo Harmonic, vehicle model `gz_x500`
- **Tested with:** Ubuntu 24.04.5, gz-sim 8.15.0
- Each teammate runs their own VM. Project code moves between VMs through git.
- Scope: Windows hosts only.

### Key constraint

The VM sees a virtual graphics adapter, not the host GPU: no NVIDIA driver and no CUDA inside the VM. Gazebo's default renderer, OGRE 2, does not render correctly in VMware. Every launch command in this guide selects OGRE 1 instead.

Sources: [PX4 Gazebo Simulation, `PX4_GZ_SIM_RENDER_ENGINE`](https://docs.px4.io/main/en/sim_gazebo_gz/), [gz-sim issue #1492, OGRE 2 black screen in VMware](https://github.com/gazebosim/gz-sim/issues/1492)

## 2. Windows host setup

1. Install VMware Workstation Pro.
2. **Laptops with both integrated and discrete graphics only** (for example Intel + NVIDIA): assign VMware to the discrete GPU. With VMware closed, open Settings > System > Display > Graphics, add each executable below, and set it to **High performance**:
   - `C:\Program Files (x86)\VMware\VMware Workstation\x64\vmware-vmx.exe`
   - `C:\Program Files (x86)\VMware\VMware Workstation\vmware.exe`

   If either file is not at that path, search the VMware install folder.

Source: [PX4 Windows VM Toolchain](https://docs.px4.io/main/en/dev_setup/dev_env_windows_vm). No official Microsoft page was found for the per-app GPU setting.

## 3. Create the VM

1. Download the Ubuntu 24.04 LTS Desktop ISO from [ubuntu.com](https://ubuntu.com/download/desktop).
2. In VMware, create a new virtual machine with the ISO as the installation medium.
3. Before installing Ubuntu, open **VM > Settings** and set:
   - **Processors:** 1 processor. Cores per processor: on Intel 12th gen and newer laptop CPUs, the performance (P) core count from Intel's spec page; on other CPUs, about half the host's cores. Rule of thumb, not measured.
   - **Memory:** about half of host RAM.
   - **Display:** **Accelerate 3D graphics** enabled. PX4 recommends enabling this before installing Linux.
   - **Hard disk:** TODO: confirm a minimum size from a working VM. VMware's default may be too small for the PX4 build and Gazebo.
4. Power on and install Ubuntu.
5. Shut down the VM and remove the CD/DVD drive in **VM > Settings**. Otherwise VMware warns about a missing ISO once the installer file moves.

Source: [PX4 Windows VM Toolchain](https://docs.px4.io/main/en/dev_setup/dev_env_windows_vm)

## 4. Ubuntu guest setup

### 4.1 VMware Tools

```
dpkg -l | grep open-vm-tools
```

Both `open-vm-tools` and `open-vm-tools-desktop` must be listed. If the desktop package is missing, install it and reboot:

```
sudo apt install open-vm-tools-desktop
```

Source: [PX4 Windows VM Toolchain](https://docs.px4.io/main/en/dev_setup/dev_env_windows_vm), step 10

### 4.2 Install the PX4 toolchain

```
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
```

Acknowledge prompts, then reboot. The script installs Gazebo Harmonic and the build toolchain. PX4 intends it for clean Ubuntu installs.

This clones `main`, PX4's development branch. The current stable release is v1.17.

Source: [PX4 Ubuntu Development Environment](https://docs.px4.io/main/en/dev_setup/dev_env_linux_ubuntu)

### 4.3 QGroundControl

```
sudo usermod -aG dialout "$(id -un)"
sudo systemctl mask --now ModemManager.service
sudo apt install -y libfuse2 libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor0
```

Log out and back in. The `dialout` and ModemManager lines matter only for USB serial devices such as a flight controller; QGroundControl lists the ModemManager line as optional. Download the Linux x86_64 AppImage from the source below and make it executable:

```
chmod +x QGroundControl-x86_64.AppImage
```

Source: [QGroundControl v5.1 Download and Install](https://docs.qgroundcontrol.com/Stable_V5.1/en/qgc-user-guide/getting_started/download_and_install.html)

## 5. Running the simulation

All commands run from `~/PX4-Autopilot`. The `PX4_GZ_SIM_RENDER_ENGINE=ogre` prefix selects OGRE 1 for that launch only; it does not belong in `~/.bashrc`.

Source for 5.1 to 5.3: [PX4 Gazebo Simulation](https://docs.px4.io/main/en/sim_gazebo_gz/)

### 5.1 Standard launch

```
PX4_GZ_SIM_RENDER_ENGINE=ogre make px4_sitl gz_x500
```

PX4 builds, opens Gazebo, spawns `x500_0`, and locks the camera onto the vehicle. The locked camera ignores mouse input.

### 5.2 Free-camera launch

```
PX4_GZ_SIM_RENDER_ENGINE=ogre PX4_GZ_NO_FOLLOW=1 make px4_sitl gz_x500
```

`PX4_GZ_NO_FOLLOW` is not in PX4's documentation. It is read by PX4's Gazebo startup script, `ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim` in the PX4 checkout ([source](https://github.com/PX4/PX4-Autopilot/blob/main/ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim)). The script sends the camera-follow command only when the variable is unset (excerpt; lines between omitted):

```
# Set up camera to follow the model if requested
if [ -z "${PX4_GZ_NO_FOLLOW}" ]; then
	echo "INFO [init] Setting camera to follow ${MODEL_NAME_INSTANCE}"
	...
	${gz_command} topic -t /gui/track -m gz.msgs.CameraTrack \
		-p "track_mode: FOLLOW, follow_target: {name: '${MODEL_NAME_INSTANCE}'},\
		follow_offset: {x: ${follow_x}, y: ${follow_y}, z: ${follow_z}}, follow_pgain: 1.0, track_pgain: 1.0"
	...
fi
```

To confirm the local checkout reads it:

```
grep -n "PX4_GZ_NO_FOLLOW" ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim
```

A printed line means the checkout supports it.

### 5.3 Headless launch

For slower machines, PX4 runs without the Gazebo window. Terminal 1:

```
HEADLESS=1 PX4_GZ_SIM_RENDER_ENGINE=ogre make px4_sitl gz_x500
```

To view the simulation later, wait for `Ready for takeoff!`, then in terminal 2:

```
gz sim --render-engine ogre -g
```

`-g` opens the window only and connects it to the running simulation ([Gazebo Harmonic Getting Started](https://gazebosim.org/docs/harmonic/getstarted/)). A window opened this way has a free camera.

The terminal 2 command is the same one PX4's Gazebo startup script runs when `HEADLESS` is unset. The script is `ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim` in the PX4 checkout ([source](https://github.com/PX4/PX4-Autopilot/blob/main/ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim)):

```
if [ -z "${HEADLESS}" ]; then
	echo "INFO [init] Starting gz gui"
	${gz_command} ${gz_sub_command} -g > /dev/null 2>&1 &
fi
```

- `gz_command` is `gz`.
- `gz_sub_command` is `sim`, with `--render-engine ogre` appended when `PX4_GZ_SIM_RENDER_ENGINE=ogre` is set.
- `> /dev/null 2>&1` discards the window's terminal output, and `&` runs it in the background.

The launch prefixes combine. The command used on the RTX 4060 team host, which needs the separate window (section 8) and a slower simulation (section 8, `vehicle_imu`), is:

```
HEADLESS=1 PX4_GZ_SIM_RENDER_ENGINE=ogre PX4_SIM_SPEED_FACTOR=0.5 make px4_sitl gz_x500
```

### 5.4 Camera controls

- Scroll wheel or right-click drag: zoom
- Left-click drag: pan
- Shift + left-click drag, or scroll-wheel-click drag: rotate
- Return to the vehicle: right-click `x500_0` in the Entity Tree > **Move to**
- Avoid right-click `x500_0` > **Follow**. It locks the view on the vehicle and mouse input stops moving the camera. Gazebo lists no shortcut to cancel it ([Gazebo Harmonic Keyboard Shortcuts](https://gazebosim.org/docs/harmonic/hotkeys/)). To recover, close the window with Ctrl + Q and reopen it with the terminal 2 command in section 5.3. PX4 keeps running while the window is closed.

Source: [Gazebo Harmonic, Understanding the GUI](https://gazebosim.org/docs/harmonic/gui/)

### 5.5 Flight check

At the `pxh>` prompt:

```
commander takeoff
commander land
```

`commander takeoff` arms the vehicle and climbs to `MIS_TAKEOFF_ALT` (default 2.5 m). `commander arm` alone arms without taking off, and PX4 disarms automatically after `COM_DISARM_PRFLT` (default 10 s).

Sources: [PX4 commander module](https://docs.px4.io/main/en/modules/modules_system#commander), [PX4 Takeoff Mode](https://docs.px4.io/main/en/flight_modes_mc/takeoff), [PX4 Auto-Disarming](https://docs.px4.io/main/en/advanced_config/prearm_arm_disarm#auto-disarming)

### 5.6 QGroundControl

From the folder containing the AppImage:

```
./QGroundControl-x86_64.AppImage
```

QGroundControl connects to SITL automatically over UDP on localhost. The message `Geolocation disabled for UID 1000` is harmless.

Source: [PX4 Gazebo Simulation](https://docs.px4.io/main/en/sim_gazebo_gz/), "QGroundControl should be able to automatically connect"

## 6. Moving a VM to another machine (optional)

1. Shut down Ubuntu from inside the guest and confirm **State: Powered off** in VMware. A suspended VM may fail to resume on a different CPU.
2. Copy the whole VM folder (the folder containing the `.vmx` file; default `Documents\Virtual Machines\<name>`) to an exFAT or NTFS drive.
3. On the target machine, copy the folder to the internal drive and **File > Open** the `.vmx` file.
4. At first power-on, answer **I Copied It** when both copies stay in use.
5. Adjust section 3 settings for the new host, and repeat section 2 on a laptop with two GPUs.

No official source checked for this section.

## 7. Keeping VMs in sync with the team

- **Code:** commit and push; teammates pull.
- **Installed software:** git does not carry packages. Any `apt install` or `pip install` a teammate runs for the project must be added to the setup script in this repository.

## 8. Troubleshooting

- **Gazebo window blank or black:** the `PX4_GZ_SIM_RENDER_ENGINE=ogre` prefix is missing. With it, the startup log prints `Setting Gazebo render engine to 'ogre'!` ([`px4-rc.gzsim`](https://github.com/PX4/PX4-Autopilot/blob/main/ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim)). The same fix resolves the OGRE 2 crash `OpenGL 3.3 is not supported` ([PX4 issue #21607](https://github.com/PX4/PX4-Autopilot/issues/21607)).
- **Gazebo crashes at startup (unverified):** check `~/.profile` and `~/.bashrc` for `SVGA_VGPU10=0` and delete the line. No official source found for this fix.
- **Camera ignores scroll and drag:** use section 5.2 or 5.3.
- **Gazebo window opens but the vehicle never appears:** use the separate launch in section 5.3. Observed on one team host (RTX 4060); the standard launch works on another. Cause not yet identified.
- **`Disarmed by auto preflight disarming`:** the vehicle was armed without a takeoff. Use `commander takeoff`.
- **`Manual control loss: switching to RTL` while flying with the QGroundControl virtual joystick:** observed whenever the QGroundControl window loses focus. Keep QGroundControl as the active window during manual flight.
- **`vehicle_imu ... timestamp error`:** harmless once when Gazebo closes. Repeating during the simulation means Gazebo is stalling, which can end in `Accel #0 fail: TIMEOUT!` and a failsafe. On one team host, adding `PX4_SIM_SPEED_FACTOR=0.5` to the launch command (simulation runs at half real time) stopped both ([PX4 Gazebo Simulation, Change Simulation Speed](https://docs.px4.io/main/en/sim_gazebo_gz/)).
- **Last resort:** prefix the launch with `LIBGL_ALWAYS_SOFTWARE=1` to render on the CPU. This takes CPU time from PX4 and the physics simulation ([gz-sim issue #1492](https://github.com/gazebosim/gz-sim/issues/1492)).

## 9. Known limitations

- No GPU passthrough in VMware Workstation, so model training runs outside the VM.
- PX4 warns that simulation in a VM runs much slower than native Linux, and that a vehicle may crash from insufficient VM resources ([PX4 Windows VM Toolchain](https://docs.px4.io/main/en/dev_setup/dev_env_windows_vm)).
- Simulated cameras, when added, will render through OGRE 1; their performance in this VM is untested.
- PX4 lists the VM toolchain as community supported. PX4's core-supported Windows path is WSL2, which has not been evaluated here ([PX4 Windows Setup](https://docs.px4.io/main/en/dev_setup/dev_env_windows_wsl)).