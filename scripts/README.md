# Cameras: live preview, recording, and hotspot detection

Pi 5 (Ubuntu Server) + Waveshare Thermal USB Camera (B) + Waveshare OS02K10
2MP IR-CUT USB Camera (A). The thermal camera uses vendor Pysenxor behind our
driver; the RGB camera is a standard UVC device handled through OpenCV/V4L2.
Thermal driver `0.1.0`, backend Pysenxor `1.4.1`.

Thermal docs: [Waveshare Thermal USB Camera (B)](<https://www.waveshare.com/wiki/Thermal_USB_Camera_(B)>),
[MI0802 datasheet](https://files.waveshare.com/wiki/Thermal-Camera-HAT/MI0802--Datasheet--v1.0.1.pdf),
[MI48x4 datasheet](https://files.waveshare.com/wiki/Thermal-Camera-HAT/MI48x4--Datasheet--v4.0.5.pdf),
[Pysenxor SDK zip](https://files.waveshare.com/wiki/Thermal-Camera-HAT/Pysenxor-master.zip).
RGB docs: [OS02K10 2MP IR-CUT USB Camera (A)](https://www.waveshare.com/product/raspberry-pi/cameras/usb-cameras/os02k10-2mp-ir-cut-usb-camera-a.htm),
[OS02K10 documentation](https://docs.waveshare.com/OS02K10-2MP-IR-CUT-USB-Camera-A).
Fire confirmation ML baseline: [fire-confirmation.md](../fire-confirmation.md).

## Copy-paste workflow

Run these on the Pi in the SSH terminal unless a step says to run it on the
laptop. All commands are complete and ready to run.

### Live preview (thermal + RGB)

On the Pi:

```bash
cd ~/Workspace/UAS_Fire_Mission
source ~/thermal-venv/bin/activate
python3 scripts/thermal_live.py
```

- `thermal_live.py` is a thin wrapper around the combined runner
  `scripts/camera_live.py`; either command runs the same program.
- Open the URL printed at startup in the laptop browser. The address comes from
  the Pi's current network connection, so nothing is hardcoded; use the printed
  URL (`Open this URL in the laptop browser: http://...:8080/`).
- Omit `--seconds` to preview continuously until `Ctrl+C`. Add `--seconds 15`
  for a short test that stops by itself, for example
  `python3 scripts/thermal_live.py --seconds 15`.
- The page shows Thermal and RGB automatically when the RGB camera is connected.
  If the RGB camera is not found, the thermal preview still runs.
- Closing the tab or browser does **not** stop capture or detection on the Pi.
  Press `Ctrl+C` in the terminal to stop the process.
- First time only: if the Pi user is not yet in the `dialout`/`video` groups,
  see **One-time Pi setup / permissions** below.

Endpoints served by `thermal_live.py`:

| Path | What it returns |
| --- | --- |
| `/` | Live preview page (Thermal, plus RGB when available) |
| `/stream` | Thermal MJPEG stream |
| `/snapshot.jpg` | One thermal JPEG |
| `/rgb/stream` | RGB MJPEG stream |
| `/rgb/snapshot.jpg` | One RGB JPEG |
| `/status.json` | Diagnostic RGB state; the page uses it to refresh after a camera change |
| `/events` | Confirmed hotspot events as JSON; used by the laptop pause bridge |

`/rgb/*` returns `404` with `--no-rgb`, and `503` when RGB is not running
(for example, after a runtime failure). Thermal endpoints keep working.

On the laptop, test a single RGB frame. When prompted, paste the Pi URL printed
at startup (the same URL you open in the browser); `curl -o` saves the file:

```bash
read -rp "Paste the Pi URL printed at startup: " PI_URL
curl -o ~/Downloads/live-rgb.jpg "${PI_URL%/}/rgb/snapshot.jpg"
```

The same pattern with `/snapshot.jpg` downloads one thermal frame.

#### Live preview options

| Option | Meaning |
| --- | --- |
| `--seconds N` | Stop after N seconds instead of waiting for `Ctrl+C`. |
| `--preview-fps N` | Preview render/send rate per camera; default 8 (5-10 intended, max 15). |
| `--palette NAME` | Thermal color palette; default `inferno`. `rainbow2` is the old default. |
| `--temp-range LOW HIGH` | Fixed thermal color range in Celsius; default auto scene min/max. |
| `--no-filter` | Turn off the thermal camera's temporal noise filter. |
| `--detect` | Run hotspot detection; off by default. See [Hotspot detection](#hotspot-detection). |
| `--detect-fps N` | Hotspot detector rate in Hz; default 5. |
| `--hotspot-threshold C` | Hotspot threshold in Celsius; default 60. |
| `--hotspot-min-area PIXELS` | Minimum connected hotspot size in pixels; default 4. |
| `--hotspot-frames N` | Consecutive fresh frames needed to confirm a hotspot; default 3. |
| `--hotspot-match-distance PIXELS` | Maximum centroid movement between frames; default 10. |
| `--hotspot-reacquire-seconds N` | How long a reported hotspot may briefly disappear and still count as the same one; default 4. |
| `--no-rgb` | Do not open or preview the RGB camera. |
| `--rgb-device DEVICE` | RGB device such as `/dev/video0` or index `0`; default auto-detect. |
| `--rgb-width PIXELS` | Requested RGB width; default 1280. |
| `--rgb-height PIXELS` | Requested RGB height; default 720. |
| `--rgb-fps N` | Requested RGB capture rate; default 30. |
| `--host ADDRESS` | HTTP bind address; default `0.0.0.0` (IPv4, reachable on the LAN). |
| `--port N` | HTTP port; default 8080. |

### One-time Pi setup / permissions

The Pi user needs permission to use both cameras. In the Pi terminal, check:

```bash
groups
```

If both `dialout` and `video` are not listed, add them:

```bash
sudo usermod -aG dialout,video "$USER"
```

Then run this once in the terminal:

```bash
newgrp video
```

That switches the current terminal to the new permission. Closing and reopening
the terminal also works. **No Pi reboot is needed.**

- `dialout` is for the thermal camera; `video` is for the RGB camera.
- The camera Python packages are already installed in `~/thermal-venv`. The
  RGB camera needs no extra packages.
- The commands below include `source ~/thermal-venv/bin/activate`; that tells
  the terminal to use the camera's Python environment.

### Record thermal video (on the Pi)

```bash
cd ~/Workspace/UAS_Fire_Mission
source ~/thermal-venv/bin/activate
python3 scripts/record_thermal.py
```

- `record_thermal.py` starts the camera in continuous mode and runs until you
  press `Ctrl+C`. It writes into a new folder in `~/Downloads/` on the Pi.
  `~/Downloads/latest` points to the newest recording.
- Add `--seconds 10` to the record command if you want a short test clip that
  stops by itself. The `.npz` files are written in 60-frame chunks; that is
  file batching, not a periodic camera capture.
- The `MI48` warnings are normal.
- Expected frame shape: `(62, 80)`. Each run contains `thermal.mp4`,
  `temperatures-*.npz`, and `metadata.json`.
- Stop `thermal_live.py` first; only one program can own the thermal camera at
  a time (see [How the code works](#how-the-code-works)).

### Copy recordings to the laptop

```bash
scp -r uas:~/Downloads/latest/. ~/Downloads/thermal-latest/
```

`uas:` is the Pi SSH alias. This copies the newest recording into the laptop's
Downloads folder. `<run-directory>` means the timestamped folder name printed
by the recorder. To copy one specific older run:

```bash
scp -r uas:~/Downloads/<run-directory> ~/Downloads/
```

For the newest run, the exact command is the `latest` one above.

### CLI definitions

| Part | Meaning |
| --- | --- |
| `cd ~/Workspace/UAS_Fire_Mission` | Change this terminal into the project folder. `~` means your home folder. |
| `source ~/thermal-venv/bin/activate` | Run the activation file in this terminal. It makes `python3` use the venv's Python for this terminal only. |
| `scp -r SOURCE DEST` | Copy files over SSH. `-r` means recursive, which is needed for folders. |
| `uas:PATH` | The `PATH` on the Pi. `uas` is the laptop's SSH alias for it. |
| `~/Downloads/latest/.` | The contents of the newest recording folder on the Pi. |
| `<run-directory>` | The timestamped folder name printed by the recorder. |
| `curl -o FILE URL` | Download URL into FILE on the laptop. `-o` names the output file. |
| `PI_URL` | The Pi URL printed at startup; paste it when a command prompts for it. |

### Recorder options

| Option | Meaning |
| --- | --- |
| `--seconds N` | Optional stop timer. Without it, record continuously until `Ctrl+C`. |
| `--output DIR` | Put recordings in DIR instead of `~/Downloads`. |
| `--fps N` | Requested frame rate; default 15. |
| `--palette NAME` | Color palette; default `inferno`. `rainbow2` is the old default. |
| `--temp-range LOW HIGH` | Fixed color range in Celsius; default auto min/max. |
| `--no-filter` | Turn off the camera's temporal noise filter. |

### Hotspot colors (optional)

On the Pi:

```bash
cd ~/Workspace/UAS_Fire_Mission
source ~/thermal-venv/bin/activate
python3 scripts/record_thermal.py --temp-range 20 400
```

On the laptop:

```bash
scp -r uas:~/Downloads/latest/. ~/Downloads/thermal-latest/
```

The default palette is `inferno`; `ironbow` is another good choice for
hotspots. Without `--temp-range`, colors auto-scale to the scene, so the
hottest object gets the hot color; that is why a body can show red. Use the
`.npz` temperatures for detection.

### Thermal palettes (optional)

<p align="center">
  <img src="thermal-palettes.png" alt="Thermal palettes" width="600">
</p>

Pick a palette with `--palette NAME` in either `thermal_live.py` or
`record_thermal.py` (for example `inferno`, `ironbow`, or `rainbow2`).

## RGB camera

Waveshare OS02K10 2MP IR-CUT USB Camera (A). It is a standard UVC/MJPG camera,
so it needs no vendor SDK; `scripts/rgb_camera.py` auto-detects it through
OpenCV's V4L2 backend.

- On this Pi it appears as `/dev/video0`, with a second node `/dev/video1`, and
  the USB name `WX-2MK10: WX-2MK10`. Auto-detection ignores non-USB (Pi ISP)
  video nodes and picks the working UVC capture node.
- Default capture is 1280x720 MJPG at a requested 30 fps. OpenCV reports 60 fps
  in `CAP_PROP_FPS`, but measured capture is about 30 fps. The code treats 30 as
  nominal; the live preview logs the measured rate. Do not rely on the reported
  60.
- While `thermal_live.py` runs, stop other programs that open `/dev/video0`.
- If RGB fails at startup, the thermal preview still runs. If RGB stops during
  a run, the page reports `RGB camera stopped` (it polls `/status.json` and
  refreshes), `/rgb/snapshot.jpg` returns `503`, and thermal capture continues.

Confirm the RGB camera in the live preview page; `/rgb/snapshot.jpg` returns
the 1280x720 JPEG.

Optional IR-CUT and fill light (not needed for preview): install `v4l-utils`
with `sudo apt install v4l-utils`, then use the
[Waveshare Linux guide](https://docs.waveshare.com/OS02K10-2MP-IR-CUT-USB-Camera-A/Linux):

- `backlight_compensation` controls the IR-CUT: `1` = night vision, `0` = daytime.
- `gain` controls the fill light: `1` = on, `0` = off.
- Because of the on-board switch, first set both to `1` once, then set the state
  you want. For example:

```bash
# First run once: both set to 1, because of the on-board switch.
v4l2-ctl -d /dev/video0 --set-ctrl gain=1
v4l2-ctl -d /dev/video0 --set-ctrl backlight_compensation=1

# Then choose the state, for example daytime with the fill light off.
v4l2-ctl -d /dev/video0 --set-ctrl backlight_compensation=0
v4l2-ctl -d /dev/video0 --set-ctrl gain=0
```

## Hotspot detection

The detector finds persistent hot regions in the 80x62 temperature frames.

### Test on a saved recording (offline replay)

"Offline replay" means running the detector on a saved recording instead of the
live camera. It lets you test and tune without pointing the camera at a heat
source; the live detector uses the same code.

Run it on the newest recording:

```bash
cd ~/Workspace/UAS_Fire_Mission
source ~/thermal-venv/bin/activate
python3 scripts/thermal_hotspot.py ~/Downloads/latest --threshold 40.5 --min-area 4 --frames 3
```

- On the saved room recording used during testing, this reported one event
  (`peak 41.2 C, area 21 px`).
- The default threshold is 60 C, intended for real fire. Normal room recordings
  peak around 36-42 C, so use lower thresholds only for replay testing.
- It steps through the recording at 5 Hz (`--detect-fps`), just like the live
  detector.

Offline options:

| Option | Meaning |
| --- | --- |
| `--threshold C` | Hotspot threshold in Celsius; default 60. |
| `--min-area PIXELS` | Minimum connected region size in pixels; default 4. |
| `--frames N` | Consecutive fresh frames required to confirm; default 3. |
| `--match-distance PIXELS` | Maximum centroid movement between fresh frames; default 10. |
| `--reacquire-seconds N` | How long a reported hotspot may briefly disappear and still count as the same one; default 4. |
| `--detect-fps N` | Simulated detector rate in Hz; default 5. |

### Live detection (on the Pi)

```bash
cd ~/Workspace/UAS_Fire_Mission
source ~/thermal-venv/bin/activate
python3 scripts/thermal_live.py --detect --hotspot-threshold 60
```

- Each confirmed hotspot is logged once as
  `HOTSPOT CONFIRMED: peak ... C, area ... px, centre (x=..., y=...), ...`.
- Detection runs on the newest unseen thermal frame at 5 Hz (`--detect-fps`),
  separate from the preview. Detection results are events, not an overlay on
  the video.
- A hotspot is confirmed when 3 consecutive fresh detector frames
  (`--hotspot-frames`) contain an 8-connected region at or above the threshold
  (`--hotspot-threshold`) with at least `--hotspot-min-area` pixels, matched to
  the same region within `--hotspot-match-distance` pixels between frames.
- Once reported, a hotspot is not repeated while it stays present. If it
  flickers out briefly, it is still treated as the same hotspot; only after it
  has been gone longer than `--hotspot-reacquire-seconds` (default 4 s) does a
  later appearance count as a new event.
- Live hotspot options are the same as in
  [Live preview options](#live-preview-options); `--detect-fps` defaults to 5.

### Pause the mission from a hotspot (ROS 2 bridge)

The Pi has no ROS 2, so a small bridge on the laptop watches the Pi's `/events`
endpoint and calls `/mission/pause`.

On the Pi (leave this running):

```bash
cd ~/Workspace/UAS_Fire_Mission
source ~/thermal-venv/bin/activate
python3 scripts/thermal_live.py --detect --hotspot-threshold 60
```

On the laptop, start the simulation and mission first. Start the PX4 headless
server, the MicroXRCEAgent, and the mission node as described in
[simulation.md](../simulation.md); `/mission/pause` is always advertised, but it
rejects requests when the mission is not flying. Wait for
`Following the next local waypoint` in the mission terminal.

To keep the laptop side to one terminal (agent + mission + bridge), run:

```bash
cd ~/Workspace/UAS_Fire_Mission
bash scripts/run_pause_stack.sh
```

When prompted, paste the Pi URL printed at startup. The script starts the
MicroXRCEAgent, launches the mission with `fly:=true`, starts the bridge, and
follows their logs. `Ctrl+C` stops all three. Pass `--pi-url URL` and
`--resume-after 5` directly if you prefer; without `--resume-after` it
defaults to 5 seconds, and `--resume-after 0` waits for manual resume.

The mission and bridge run headless. PX4, QGroundControl, and the Pi live
preview stay in their own tabs; if you want the Gazebo window too, open it
after the stack is running (see [simulation.md](../simulation.md)).

Or run the three laptop pieces separately:

```bash
cd ~/Workspace/UAS_Fire_Mission
source /opt/ros/jazzy/setup.bash
source ~/Workspace/UAS_Fire_Mission/install/setup.bash
read -rp "Paste the Pi URL printed at startup: " PI_URL
python3 scripts/hotspot_pause_bridge.py --pi-url "$PI_URL" --resume-after 5
```

- When prompted, paste the Pi's printed URL (the same one you open in the
  browser).
- A confirmed hotspot makes the bridge call `/mission/pause` with `true`.
  `--resume-after 5` calls it with `false` again after 5 seconds.
- A held hotspot is reported once; brief dropouts under 4 s
  (`--hotspot-reacquire-seconds`) are treated as the same hotspot. While
  already paused, the bridge ignores new hotspot events until it resumes.
- Leave out `--resume-after` to keep the mission paused until you resume it:
  `ros2 service call /mission/pause std_srvs/srv/SetBool "{data: false}"`
- The pause limit is `pause_timeout_s` (default 30 s in
  `src/uas_fire_mission/config/search.yaml`); after that the mission requests
  landing.
- The mission node always advertises `/mission/pause`; without `fly:=true` it
  rejects requests with a message. It also publishes `/mission/state` with
  phase, pause remaining time, and waypoint progress
  (`ros2 topic echo /mission/state --once`).
- The bridge only acts on events confirmed after it starts. To test with an
  event already on the Pi, add `--include-existing`.
- If the mission node is not running, the bridge logs that the service is
  unavailable and keeps watching; if it is running without `fly:=true`, the
  pause request is rejected with a message.

### Unit tests

On the Pi:

```bash
cd ~/Workspace/UAS_Fire_Mission
source ~/thermal-venv/bin/activate
python3 -m unittest discover -s scripts -p 'test_*.py' -v
```

23 tests pass: 9 hotspot detector tests, 5 RGB camera driver tests, and 9 live
preview/HTTP tests. The RGB and HTTP tests use fake buffers, not camera hardware.

## How the code works

Recording path:

```text
USB thermal camera -> Pysenxor -> ThermalCamera.read() -> ThermalFrame (62x80, C)
                                                              |
                                              +---------------+---------------+
                                              |                               |
                                      record_thermal.py                record_thermal.py
                                      colors the frame                 saves the numbers
                                              |                               |
                                         thermal.mp4             temperatures-*.npz
```

Live data flow:

```text
thermal camera -> capture thread -> LatestValue
    -> preview thread (8 fps) -> ThermalRenderer -> JPEG -> /stream, /snapshot.jpg
    -> detector thread (5 Hz, --detect) -> HotspotDetector -> confirmed events
         -> /events -> laptop hotspot_pause_bridge.py -> /mission/pause

RGB camera -> capture thread -> LatestValue
    -> preview thread (8 fps) -> JPEG -> /rgb/stream, /rgb/snapshot.jpg
```

- Capture threads read their camera continuously. `LatestValue` keeps only the
  newest frame, so preview, detection, and HTTP clients never block capture.
- Preview threads render at `--preview-fps` (default 8); the optional detector
  thread processes the newest unseen thermal frame at `--detect-fps` (default
  5). Frames are skipped at those ticks, not in capture.
- The HTTP server runs separately from capture. Closing a tab or browser ends
  only that MJPEG client; capture and detection keep running.
- Detector events are separate from the preview: they are logged and served at
  `/events`, not drawn on the video.
- Only `camera_live.py` knows about both cameras. Thermal capture, preview, and
  detection loops live in `thermal_feed.py`; RGB capture and preview loops live
  in `rgb_feed.py`; the generic MJPEG/HTTP server, page, and latest-frame
  mailboxes live in `live_preview.py`. The drivers stay in
  `thermal_camera/camera.py` and `rgb_camera.py`.
- **One program per camera:** `thermal_live.py` / `camera_live.py` owns the
  thermal serial port.
  Do not run `record_thermal.py` while it is running; a second opener interrupts
  the thermal camera. The RGB camera is a separate USB device; stop other
  programs that open `/dev/video0` while live preview runs.
- The live thermal preview reuses `ThermalRenderer` from `record_thermal.py`, so
  its colors match the recorded video.

Files:

- `scripts/thermal_camera/camera.py` — the thermal driver. Opens the camera and
  returns a `ThermalFrame` with `temperature_c` (62x80) and a timestamp.
- `scripts/record_thermal.py` — the recorder. Uses the driver to save the color
  video and the raw temperature files.
- `scripts/rgb_camera.py` — the RGB driver. Opens a UVC camera (OS02K10) and
  returns an `RgbFrame` with `.bgr` and a timestamp.
- `scripts/live_preview.py` — generic preview mailboxes, MJPEG/HTTP server,
  browser page, and RGB status endpoint.
- `scripts/thermal_feed.py` — thermal capture, preview rendering, and optional
  hotspot detector loop.
- `scripts/rgb_feed.py` — RGB capture and preview loop.
- `scripts/camera_live.py` — combined runner and CLI that wires the feeds and
  server together.
- `scripts/thermal_live.py` — thin wrapper so the existing live command works.
- `scripts/thermal_hotspot.py` — hotspot detector and offline replay.
- `scripts/hotspot_pause_bridge.py` — laptop ROS 2 bridge from Pi hotspot
  events to `/mission/pause`.
- `scripts/run_pause_stack.sh` — one-terminal launcher for the agent, mission,
  and bridge.
- `scripts/test_thermal_hotspot.py`, `scripts/test_rgb_camera.py`,
  `scripts/test_camera_live.py` — unit tests.

Thermal colors are only added for the video. The `.npz` files are the
measurements.

## Rates on the Pi

Measured with both cameras connected:

| Path | Rate | Output |
| --- | --- | --- |
| Thermal capture | ~14.5 fps | 62x80 temperature frames |
| Thermal preview | 8 fps default (`--preview-fps`) | 400x310 JPEG |
| RGB capture | ~30 fps (OpenCV reports 60; measured is ~30) | 1280x720 MJPG |
| RGB preview | 8 fps default (`--preview-fps`) | 1280x720 JPEG |
| Hotspot detector (`--detect`) | 5 Hz default (`--detect-fps`) | newest unseen thermal frame |

- Capture threads read the cameras continuously; frame rates are reduced at the
  preview and detector ticks, not in capture.
- MJPEG clients (`/stream`, `/rgb/stream`) receive only the preview-rate JPEGs.
- Hotspot detection runs on its own tick and does not change the preview rate.

## Read the temperature data

```python
from pathlib import Path
import numpy as np

run = Path("~/Downloads/latest").expanduser()
batch = sorted(run.glob("temperatures-*.npz"))[0]
with np.load(batch) as data:
    temperatures = data["temperature_c"]
    times = data["unix_time_ns"]

print(temperatures.shape)   # (frames, 62, 80)
print(temperatures.min(), temperatures.max())
print(times[0])
```

Each frame is 62 rows by 80 columns of degrees Celsius.

## Use the drivers in Python

Run these from `scripts/` (with the venv active):

Thermal:

```python
from thermal_camera import ThermalCamera

with ThermalCamera() as camera:
    camera.start()
    frame = camera.read()
    print(frame.temperature_c.shape, frame.temperature_c.max())
```

RGB:

```python
from rgb_camera import RgbCamera

with RgbCamera() as camera:
    frame = camera.read()
    print(frame.bgr.shape)
```

`with` opens the camera on entry and closes it on exit. `read()` returns `None`
for a bad frame; call it again. A thermal `frame` also has `timestamp_ns`,
`frame_counter`, `device_timestamp`, and `sensor_temperature_c`. An RGB `frame`
has `bgr` (OpenCV BGR order), `timestamp_ns`, `frame_index`, and `device`;
`RgbCamera(device="/dev/video0")` overrides auto-detection.

## Reference

Camera docs: [Waveshare Thermal USB Camera (B)](<https://www.waveshare.com/wiki/Thermal_USB_Camera_(B)>),
[MI0802 datasheet](https://files.waveshare.com/wiki/Thermal-Camera-HAT/MI0802--Datasheet--v1.0.1.pdf),
[MI48x4 datasheet](https://files.waveshare.com/wiki/Thermal-Camera-HAT/MI48x4--Datasheet--v4.0.5.pdf),
[OS02K10 2MP IR-CUT USB Camera (A)](https://www.waveshare.com/product/raspberry-pi/cameras/usb-cameras/os02k10-2mp-ir-cut-usb-camera-a.htm),
[OS02K10 documentation](https://docs.waveshare.com/OS02K10-2MP-IR-CUT-USB-Camera-A).

The vendor's custom `rainbow2` and `ironbow` tables are in `senxor/utils.py`.
Standard palettes are in the [Matplotlib gallery](https://matplotlib.org/stable/gallery/color/colormap_reference.html).

The thermal packages are already in `~/thermal-venv`: the driver needs NumPy,
pyserial, crcmod, and Pysenxor; the recorder also needs OpenCV, cmapy,
Matplotlib, and FFmpeg. The RGB camera uses OpenCV's V4L2 backend; it has no
vendor SDK and needs no extra Python package. `v4l-utils` is optional and only
for IR-CUT/fill-light control. The vendor zip is kept locally at
`~/Workspace/UAS_Fire_Mission/vendor/Pysenxor-master.zip` on the Pi (not
committed; download it from the [Pysenxor SDK zip](https://files.waveshare.com/wiki/Thermal-Camera-HAT/Pysenxor-master.zip) link above).
