# Thermal camera

Pi 5 (Ubuntu Server) + Waveshare Thermal USB Camera (B).
Vendor Pysenxor handles USB; our driver wraps it.
Driver `0.1.0`, backend Pysenxor `1.4.1`.

Official docs: [Waveshare Thermal USB Camera (B)](<https://www.waveshare.com/wiki/Thermal_USB_Camera_(B)>),
[MI0802 datasheet](https://files.waveshare.com/wiki/Thermal-Camera-HAT/MI0802--Datasheet--v1.0.1.pdf),
[MI48x4 datasheet](https://files.waveshare.com/wiki/Thermal-Camera-HAT/MI48x4--Datasheet--v4.0.5.pdf),
[Pysenxor SDK zip](https://files.waveshare.com/wiki/Thermal-Camera-HAT/Pysenxor-master.zip).

## Copy-paste workflow

All commands are complete and ready to run.

### On the Pi (SSH terminal)

```bash
cd ~/Workspace/UAS_Fire_Mission
source ~/thermal-venv/bin/activate
python3 scripts/example_read_frame.py
python3 scripts/record_thermal.py
```

- `example_read_frame.py` prints the frame shape and temperature range.
- `record_thermal.py` starts the camera in continuous mode and runs until you
  press `Ctrl+C`. It writes into a new folder in `~/Downloads/` on the Pi.
  `~/Downloads/latest` points to the newest recording.
- Add `--seconds 10` to the record command if you want a short test clip that
  stops by itself. The `.npz` files are written in 60-frame chunks; that is
  file batching, not a periodic camera capture.
- The `MI48` warnings are normal.
- Expected frame shape: `(62, 80)`. Each run contains `thermal.mp4`,
  `temperatures-*.npz`, and `metadata.json`.

### On the laptop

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
| `python3 scripts/example_read_frame.py` | Run that Python file using the active Python. |
| `scp -r SOURCE DEST` | Copy files over SSH. `-r` means recursive, which is needed for folders. |
| `uas:PATH` | The `PATH` on the Pi. `uas` is the laptop's SSH alias for it. |
| `~/Downloads/latest/.` | The contents of the newest recording folder on the Pi. |
| `<run-directory>` | The timestamped folder name printed by the recorder. |

### Recorder options

| Option | Meaning |
| --- | --- |
| `--seconds N` | Optional stop timer. Without it, record continuously until `Ctrl+C`. |
| `--output DIR` | Put recordings in DIR instead of `~/Downloads`. |
| `--fps N` | Requested frame rate; default 15. |
| `--palette NAME` | Color palette; default `rainbow2`, `inferno` for hotspots. |
| `--temp-range LOW HIGH` | Fixed color range in Celsius; default auto min/max. |
| `--no-filter` | Turn off the camera's temporal noise filter. |

### Hotspot colors (optional)

On the Pi:

```bash
cd ~/Workspace/UAS_Fire_Mission
source ~/thermal-venv/bin/activate
python3 scripts/record_thermal.py --palette inferno --temp-range 20 400
```

On the laptop:

```bash
scp -r uas:~/Downloads/latest/. ~/Downloads/thermal-latest/
```

Use `inferno` (or `ironbow`) for hotspots. Without `--temp-range`, colors
auto-scale to the scene, so the hottest object gets the hot color; that is why
a body can show red. Use the `.npz` temperatures for detection.

### See the palettes (optional)

On the Pi:

```bash
cd ~/Workspace/UAS_Fire_Mission
source ~/thermal-venv/bin/activate
python3 scripts/palette_preview.py
```

On the laptop:

```bash
scp uas:~/Downloads/thermal-palettes.png ~/Downloads/
```

<p align="center">
  <img src="thermal-palettes.png" alt="Thermal palettes" width="600">
</p>

## How the code works

```text
USB camera -> Pysenxor -> ThermalCamera.read() -> ThermalFrame (62x80, C)
                                                      |
                                      +---------------+---------------+
                                      |                               |
                              record_thermal.py                record_thermal.py
                              colors the frame                 saves the numbers
                                      |                               |
                                 thermal.mp4             temperatures-*.npz
```

- `scripts/thermal_camera/camera.py` — the driver. Opens the camera and
  returns a `ThermalFrame` with `temperature_c` (62x80) and a timestamp.
- `scripts/record_thermal.py` — the recorder. Uses the driver to save the
  color video and the raw temperature files.
- `scripts/example_read_frame.py` — reads one frame and prints its min/max.
- `scripts/palette_preview.py` — writes the palette picture.

Color is only added for the video. The `.npz` files are the measurements.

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

## Use the driver in Python

Run this from `scripts/`:

```python
from thermal_camera import ThermalCamera

with ThermalCamera() as camera:
    camera.start()
    frame = camera.read()
    print(frame.temperature_c.shape, frame.temperature_c.max())
```

`with` opens the camera on entry and closes it on exit. `read()` returns `None`
for a bad frame; call it again. `frame` also has `timestamp_ns`,
`frame_counter`, `device_timestamp`, and `sensor_temperature_c`.

## Reference

The vendor's custom `rainbow2` and `ironbow` tables are in `senxor/utils.py`.
Standard palettes are in the [Matplotlib gallery](https://matplotlib.org/stable/gallery/color/colormap_reference.html).

The packages are already in `~/thermal-venv`. The driver needs NumPy, pyserial,
crcmod, and Pysenxor; the recorder also needs OpenCV, cmapy, Matplotlib, and
FFmpeg. The vendor zip is in `~/Workspace/UAS_Fire_Mission/vendor/Pysenxor-master.zip`.
