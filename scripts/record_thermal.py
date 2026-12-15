#!/usr/bin/env python3
"""Record a Waveshare Thermal USB Camera (B) over SSH on the Raspberry Pi."""

import argparse
from datetime import datetime
from pathlib import Path
import shutil
import subprocess
import sys
import time

from matplotlib import colormaps
import numpy as np
from serial import Serial, SerialException
from serial.tools import list_ports
from senxor.interfaces import MI_PIDs, MI_VID, USB_Interface
from senxor.mi48 import FPA_SHAPE, MI48, SENXOR_NAME


class ThermalSerial(Serial):
    def read(self, size=1):
        data = super().read(size)
        if len(data) != size:
            raise TimeoutError("The camera stopped responding on its USB serial port.")
        return data


def save_batch(directory, first_frame, frames, timestamps):
    path = directory / f"temperatures-{first_frame:06d}.npz"
    temporary = path.with_suffix(".npz.tmp")
    with temporary.open("wb") as output:
        np.savez_compressed(
            output,
            temperature_c=np.stack(frames),
            unix_time_ns=np.asarray(timestamps, dtype=np.int64),
        )
    temporary.replace(path)


def record(camera, directory, seconds):
    width, height = camera.fpa_shape
    palette = colormaps["inferno"](np.linspace(0, 1, 256), bytes=True)[:, :3]
    frames = []
    timestamps = []
    frame_count = 0
    preview = directory / "thermal.mp4"

    command = [
        "ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin",
        "-probesize", "32", "-analyzeduration", "0",
        "-use_wallclock_as_timestamps", "1",
        "-f", "rawvideo", "-pixel_format", "rgb24",
        "-video_size", f"{width}x{height}", "-framerate", "30", "-i", "pipe:0",
        "-fps_mode", "vfr", "-vf", f"scale={width * 6}:{height * 6}:flags=neighbor",
        "-c:v", "libx264", "-preset", "ultrafast", "-pix_fmt", "yuv420p",
        "-movflags", "+faststart", str(preview),
    ]

    with subprocess.Popen(command, stdin=subprocess.PIPE, start_new_session=True) as video:
        try:
            camera.start(stream=True, with_header=True)
            start = time.monotonic()
            print(f"Recording {width} × {height} thermal frames to {directory}", flush=True)
            print("Press Ctrl+C to stop and save the video.", flush=True)
            while seconds is None or time.monotonic() - start < seconds:
                data, _ = camera.read()
                if data is None or data.size != width * height or camera.crc_error:
                    continue

                frame = data.reshape(height, width).astype(np.float32)
                temperatures = np.clip((frame - 15.0) * (255.0 / 30.0), 0, 255)
                video.stdin.write(palette[temperatures.astype(np.uint8)].tobytes())
                frames.append(frame)
                timestamps.append(time.time_ns())
                frame_count += 1

                if len(frames) == 60:
                    save_batch(directory, frame_count - len(frames), frames, timestamps)
                    frames.clear()
                    timestamps.clear()
        except KeyboardInterrupt:
            pass
        finally:
            try:
                if frames:
                    save_batch(directory, frame_count - len(frames), frames, timestamps)
            finally:
                video.stdin.close()

    if video.returncode:
        raise RuntimeError(f"FFmpeg exited with code {video.returncode}.")
    if frame_count == 0:
        raise RuntimeError("No complete thermal frames were captured.")
    return frame_count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, help="Stop after this many seconds.")
    args = parser.parse_args()
    if args.seconds is not None and (not np.isfinite(args.seconds) or args.seconds <= 0):
        parser.error("--seconds must be a positive number.")
    if shutil.which("ffmpeg") is None:
        parser.exit(1, "FFmpeg is missing. On the Pi, run sudo apt install ffmpeg.\n")

    ports = [
        port.device for port in list_ports.comports()
        if port.vid == MI_VID and port.pid in MI_PIDs
    ]
    if len(ports) != 1:
        parser.exit(1, f"Expected one compatible SenXor USB camera. Found {ports}.\n")

    SENXOR_NAME.setdefault(5, "Waveshare Thermal USB Camera (B)")
    FPA_SHAPE.setdefault(5, (80, 62))

    root = Path.home() / "thermal-recordings"
    directory = root / datetime.now().astimezone().strftime("%Y-%m-%d_%H-%M-%S_%f")
    with ThermalSerial(ports[0], timeout=3, write_timeout=3) as port:
        usb = USB_Interface(port)
        camera = MI48([usb, usb], read_raw=False)
        directory.mkdir(parents=True)
        try:
            count = record(camera, directory, args.seconds)
        finally:
            try:
                camera.stop()
            except (SerialException, TimeoutError) as error:
                print(f"Could not close the camera cleanly: {error}", file=sys.stderr)

    latest = root / "latest"
    link = root / f".latest-{directory.name}"
    link.symlink_to(directory.name, target_is_directory=True)
    link.replace(latest)
    print(f"Saved {count} frames to {directory}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError) as error:
        sys.exit(f"Recording error: {error}")

