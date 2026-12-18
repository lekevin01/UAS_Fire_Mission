#!/usr/bin/env python3
"""Record thermal video and radiometric temperature data.

The camera is accessed through the project driver in ``thermal_camera``.  The
driver owns the camera connection; this file only handles display rendering,
video encoding, and saving the data.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

from thermal_camera import (
    BACKEND_NAME,
    BACKEND_VERSION,
    ThermalCamera,
)
from thermal_camera import __version__ as DRIVER_VERSION

try:
    # Palette definitions (including the custom rainbow2 and ironbow tables)
    # live in the vendor Pysenxor file senxor/utils.py.
    from senxor.utils import (
        RollingAverageFilter,
        cv_filter,
        cv_render,
        get_colormap,
        remap,
    )
except ImportError as error:
    raise SystemExit(
        "Recording needs the vendor Pysenxor utilities and OpenCV/cmapy. "
        "Activate the camera environment (source ~/thermal-venv/bin/activate) "
        "or see scripts/README.md."
    ) from error

logger = logging.getLogger("record_thermal")

DEFAULT_FPS = 15.0
DEFAULT_PALETTE = "rainbow2"
DISPLAY_SCALE = 5
RAW_BATCH_FRAMES = 60
FILTER_PARAMETERS = {"blur_ks": 3, "d": 5, "sigmaColor": 27, "sigmaSpace": 27}
DEFAULT_OUTPUT_ROOT = Path.home() / "Downloads"


@dataclass
class RecordingConfig:
    seconds: Optional[float]
    temp_range: Optional[Tuple[float, float]]
    palette: str


@dataclass
class RecordingStats:
    frames: int = 0
    skipped: int = 0
    batches: List[str] = field(default_factory=list)
    video: Optional[str] = None
    started_unix_ns: int = 0
    ended_unix_ns: int = 0
    first_frame_unix_ns: int = 0
    last_frame_unix_ns: int = 0
    last_temp_range: Optional[Tuple[float, float]] = None
    completed: bool = False
    error: Optional[str] = None


class ThermalRenderer:
    """Turn one temperature frame into the colour video frame.

    This follows the official Pysenxor example: a rolling 10-frame min/max
    range, the official spatial filter, and a configurable colour palette.
    """

    def __init__(self, shape, temp_range, palette):
        self.shape = (int(shape[0]), int(shape[1]))
        self.temp_range = temp_range
        self.palette = palette
        self.min_filter = RollingAverageFilter(N=10)
        self.max_filter = RollingAverageFilter(N=10)
        self.size = (
            self.shape[1] * DISPLAY_SCALE,
            self.shape[0] * DISPLAY_SCALE,
        )

    def render(self, temperature_c):
        """Return (BGR video frame, display low C, display high C)."""
        if self.temp_range is None:
            low = float(self.min_filter(float(temperature_c.min())))
            high = float(self.max_filter(float(temperature_c.max())))
        else:
            low, high = (float(self.temp_range[0]), float(self.temp_range[1]))

        if not math.isfinite(low) or not math.isfinite(high):
            raise RuntimeError("The camera returned a non-finite temperature.")
        if high - low < 0.5:
            high = low + 0.5

        clipped = np.clip(temperature_c, low, high)
        normalised = remap(clipped, curr_range=(low, high))
        filtered = cv_filter(
            normalised,
            FILTER_PARAMETERS,
            use_median=True,
            use_bilat=True,
            use_nlm=False,
        )
        bgr = cv_render(
            filtered,
            resize=self.size,
            colormap=self.palette,
            display=False,
        )
        return bgr, low, high


def _ffmpeg_has_fps_mode(ffmpeg):
    """-fps_mode replaced -vsync in FFmpeg 5.1."""
    try:
        result = subprocess.run(
            [ffmpeg, "-hide_banner", "-version"],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=10,
        )
    except (OSError, subprocess.SubprocessError):
        return True

    match = re.search(r"ffmpeg version\D*(\d+)\.(\d+)", result.stdout)
    if match is None:
        return True
    return (int(match.group(1)), int(match.group(2))) >= (5, 1)


def _ffmpeg_has_libx264(ffmpeg):
    try:
        result = subprocess.run(
            [ffmpeg, "-hide_banner", "-encoders"],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=10,
        )
    except (OSError, subprocess.SubprocessError):
        return False
    return "libx264" in result.stdout


def find_ffmpeg():
    """Return a usable FFmpeg path or raise a clear error."""
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        raise RuntimeError(
            "FFmpeg was not found. Install it with: sudo apt install ffmpeg"
        )
    if not _ffmpeg_has_libx264(ffmpeg):
        raise RuntimeError("The installed FFmpeg has no libx264 H.264 encoder.")
    return ffmpeg


class FFmpegVideoWriter:
    """Write BGR frames into an H.264 MP4 file."""

    def __init__(self, path, size, fps, ffmpeg):
        self.path = Path(path)
        self.log_path = self.path.with_suffix(".ffmpeg.log")
        width, height = size
        self._log = open(self.log_path, "wb")

        vfr = (
            ["-fps_mode", "vfr"]
            if _ffmpeg_has_fps_mode(ffmpeg)
            else ["-vsync", "vfr"]
        )
        command = [
            ffmpeg,
            "-hide_banner",
            "-loglevel",
            "error",
            "-nostdin",
            "-y",
            "-f",
            "rawvideo",
            "-pixel_format",
            "bgr24",
            "-video_size",
            "{}x{}".format(width, height),
            "-framerate",
            "{:g}".format(fps),
            "-use_wallclock_as_timestamps",
            "1",
            "-i",
            "pipe:0",
            "-an",
            "-c:v",
            "libx264",
            "-preset",
            "ultrafast",
            "-pix_fmt",
            "yuv420p",
            *vfr,
            "-movflags",
            "+faststart",
            str(self.path),
        ]
        try:
            self._process = subprocess.Popen(
                command,
                stdin=subprocess.PIPE,
                stderr=self._log,
                start_new_session=True,
            )
        except Exception:
            self._log.close()
            raise
        self._closed = False

    def write(self, frame):
        if self._closed:
            raise RuntimeError("The video writer is already closed.")
        if self._process.poll() is not None:
            raise RuntimeError(
                "FFmpeg stopped while recording; see {}.".format(self.log_path)
            )
        try:
            self._process.stdin.write(frame.tobytes())
        except (BrokenPipeError, OSError, ValueError) as error:
            raise RuntimeError(
                "FFmpeg stopped while recording; see {}.".format(self.log_path)
            ) from error

    def close(self):
        if self._closed:
            return
        self._closed = True
        try:
            if self._process.stdin is not None:
                self._process.stdin.close()
        except (BrokenPipeError, OSError):
            pass
        try:
            returncode = self._process.wait(timeout=60)
        except subprocess.TimeoutExpired:
            self._process.kill()
            returncode = self._process.wait()
        self._log.close()
        if returncode != 0:
            raise RuntimeError(
                "FFmpeg exited with code {}; see {}.".format(
                    returncode, self.log_path
                )
            )
        try:
            self.log_path.unlink()
        except OSError:
            pass


def create_output_directory(root):
    stamp = datetime.now().astimezone().strftime("%Y-%m-%d_%H-%M-%S_%f")
    directory = root / stamp
    directory.mkdir(parents=True, exist_ok=False)
    return directory


def write_metadata(directory, metadata):
    path = directory / "metadata.json"
    temporary = path.with_suffix(".json.tmp")
    with temporary.open("w", encoding="utf-8") as output:
        json.dump(metadata, output, indent=2, default=str)
    temporary.replace(path)


def update_latest_link(root, directory):
    latest = root / "latest"
    temporary = root / ".latest-{}".format(directory.name)
    try:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass
        temporary.symlink_to(directory.name, target_is_directory=True)
        temporary.replace(latest)
    except OSError as error:
        logger.warning("Could not update the 'latest' link: %s", error)
        try:
            temporary.unlink()
        except OSError:
            pass


def save_raw_batch(directory, first_frame, frames):
    payload = {
        "temperature_c": np.stack(
            [frame.temperature_c for frame in frames]
        ).astype(np.float16, copy=False),
        "unix_time_ns": np.asarray(
            [frame.timestamp_ns for frame in frames], dtype=np.int64
        ),
        "frame_index": np.arange(
            first_frame, first_frame + len(frames), dtype=np.int64
        ),
        "frame_counter": np.asarray(
            [frame.frame_counter for frame in frames], dtype=np.int64
        ),
        "device_timestamp": np.asarray(
            [frame.device_timestamp for frame in frames], dtype=np.int64
        ),
        "sensor_temperature_c": np.asarray(
            [frame.sensor_temperature_c for frame in frames], dtype=np.float32
        ),
    }
    path = directory / "temperatures-{:06d}.npz".format(first_frame)
    temporary = path.with_name(path.name + ".tmp")
    with temporary.open("wb") as output:
        np.savez_compressed(output, **payload)
    temporary.replace(path)
    return path.name


def record(camera, directory, config, stats, ffmpeg):
    """Capture frames until stopped, then finalize the video and raw data."""
    renderer = ThermalRenderer(
        (camera.height, camera.width),
        config.temp_range,
        config.palette,
    )
    video = None
    batch = []
    primary_error = None

    try:
        camera.start()
        video = FFmpegVideoWriter(
            directory / "thermal.mp4", renderer.size, camera.fps, ffmpeg
        )
        stats.video = video.path.name
        stats.started_unix_ns = time.time_ns()
        deadline = (
            time.monotonic() + config.seconds
            if config.seconds is not None
            else None
        )
        logger.info(
            "Recording to %s at %.2f FPS. Press Ctrl+C to stop.",
            directory,
            camera.fps,
        )

        next_report = time.monotonic() + 5.0
        consecutive_bad = 0
        while True:
            if deadline is not None and time.monotonic() >= deadline:
                break

            frame = camera.read()
            if frame is None:
                stats.skipped += 1
                consecutive_bad += 1
                if consecutive_bad >= 25:
                    raise RuntimeError(
                        "The camera did not return complete frames for 25 reads."
                    )
                continue
            consecutive_bad = 0

            if stats.first_frame_unix_ns == 0:
                stats.first_frame_unix_ns = frame.timestamp_ns
            stats.last_frame_unix_ns = frame.timestamp_ns

            bgr, low, high = renderer.render(frame.temperature_c)
            stats.last_temp_range = (low, high)
            video.write(bgr)

            batch.append(frame)
            stats.frames += 1
            if len(batch) >= RAW_BATCH_FRAMES:
                name = save_raw_batch(
                    directory, stats.frames - len(batch), batch
                )
                stats.batches.append(name)
                batch.clear()

            if time.monotonic() >= next_report:
                elapsed = max(
                    time.time_ns() - stats.started_unix_ns, 1
                ) / 1e9
                logger.info(
                    "Captured %d frames (%.1f fps); range %.1f to %.1f C",
                    stats.frames,
                    stats.frames / elapsed,
                    low,
                    high,
                )
                next_report = time.monotonic() + 5.0

        if stats.frames == 0:
            raise RuntimeError("No complete thermal frames were captured.")
    except KeyboardInterrupt:
        logger.info("Stopping the recording...")
    except BaseException as error:
        primary_error = error
        raise
    finally:
        stats.ended_unix_ns = time.time_ns()
        cleanup_errors = []
        if batch:
            try:
                name = save_raw_batch(
                    directory, stats.frames - len(batch), batch
                )
                stats.batches.append(name)
            except Exception as error:
                cleanup_errors.append(error)
        if video is not None:
            try:
                video.close()
            except Exception as error:
                cleanup_errors.append(error)
        try:
            camera.stop()
        except Exception as error:
            cleanup_errors.append(error)

        if cleanup_errors:
            if primary_error is None:
                raise cleanup_errors[0]
            for error in cleanup_errors:
                logger.error("Cleanup error: %s", error)

    stats.completed = True
    return stats


def build_metadata(args, camera, stats):
    started = (
        datetime.fromtimestamp(stats.started_unix_ns / 1e9).astimezone().isoformat()
        if stats.started_unix_ns
        else None
    )
    ended = (
        datetime.fromtimestamp(stats.ended_unix_ns / 1e9).astimezone().isoformat()
        if stats.ended_unix_ns
        else None
    )
    measured_fps = None
    if (
        stats.frames > 1
        and stats.last_frame_unix_ns > stats.first_frame_unix_ns
    ):
        span = (
            stats.last_frame_unix_ns - stats.first_frame_unix_ns
        ) / 1e9
        measured_fps = (stats.frames - 1) / span

    return {
        "tool": "scripts/record_thermal.py",
        "driver": {
            "name": "thermal_camera",
            "version": DRIVER_VERSION,
            "backend": BACKEND_NAME,
            "backend_version": BACKEND_VERSION,
        },
        "camera": camera.info,
        "camera_settings": camera.settings,
        "frame_shape": [camera.height, camera.width],
        "fps": {
            "requested": camera.requested_fps,
            "camera_reported": camera.fps,
            "measured": measured_fps,
        },
        "temperature_range_c": (
            list(args.temp_range)
            if args.temp_range is not None
            else "auto (10-frame rolling min/max)"
        ),
        "palette": args.palette,
        "video": stats.video,
        "video_resolution": [
            camera.width * DISPLAY_SCALE,
            camera.height * DISPLAY_SCALE,
        ],
        "radiometric_batches": stats.batches,
        "frames_recorded": stats.frames,
        "frames_skipped": stats.skipped,
        "started_local": started,
        "ended_local": ended,
        "temperature_range_last_c": (
            list(stats.last_temp_range) if stats.last_temp_range else None
        ),
        "completed": stats.completed,
        "error": stats.error,
    }


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=None,
        help="Stop after this many seconds (default: Ctrl+C).",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Recording root directory (default: ~/Downloads).",
    )
    parser.add_argument(
        "--fps",
        type=float,
        default=DEFAULT_FPS,
        help="Requested frame rate (default: %(default)s).",
    )
    parser.add_argument(
        "--temp-range",
        nargs=2,
        type=float,
        metavar=("LOW", "HIGH"),
        help="Fixed colour range in Celsius (default: rolling min/max).",
    )
    parser.add_argument(
        "--palette",
        default=DEFAULT_PALETTE,
        help="Color palette (default: %(default)s). Good for hotspots: "
        "inferno, ironbow, magma. Also: rainbow2, turbo, jet, viridis, hot.",
    )
    parser.add_argument(
        "--no-filter",
        action="store_true",
        help="Disable the camera's temporal noise filter.",
    )
    args = parser.parse_args(argv)

    if args.seconds is not None and (
        not math.isfinite(args.seconds) or args.seconds <= 0
    ):
        parser.error("--seconds must be a positive number.")
    if not math.isfinite(args.fps) or args.fps <= 0:
        parser.error("--fps must be a positive number.")
    if args.temp_range is not None:
        low, high = args.temp_range
        if not math.isfinite(low) or not math.isfinite(high) or high <= low:
            parser.error("--temp-range needs finite LOW < HIGH in Celsius.")
    try:
        get_colormap(args.palette)
    except Exception:
        parser.error(
            "Unsupported palette {!r} (try rainbow2, ironbow, inferno, "
            "magma, turbo, jet or viridis).".format(args.palette)
        )
    return args


def main(argv=None):
    args = parse_args(argv)
    logging.basicConfig(
        level=os.environ.get("LOGLEVEL", "INFO").upper(),
        format="%(asctime)s %(levelname)s: %(message)s",
        datefmt="%H:%M:%S",
    )

    camera = ThermalCamera(
        fps=args.fps,
        use_filter=not args.no_filter,
    )
    root = (
        args.output if args.output is not None else DEFAULT_OUTPUT_ROOT
    ).expanduser()
    stats = RecordingStats()
    directory = None
    exit_code = 0

    try:
        ffmpeg = find_ffmpeg()
        camera.open()
        directory = create_output_directory(root)
        logger.info("Output directory: %s", directory)
        write_metadata(directory, build_metadata(args, camera, stats))

        signal.signal(signal.SIGTERM, signal.default_int_handler)
        record(
            camera,
            directory,
            RecordingConfig(
                seconds=args.seconds,
                temp_range=(
                    tuple(args.temp_range)
                    if args.temp_range is not None
                    else None
                ),
                palette=args.palette,
            ),
            stats,
            ffmpeg,
        )
    except KeyboardInterrupt:
        logger.info("Recording interrupted.")
        exit_code = 130
    except Exception as error:
        stats.error = "{}: {}".format(type(error).__name__, error)
        logger.error("Recording failed: %s", error)
        logger.debug("Details", exc_info=True)
        exit_code = 1
    finally:
        camera.close()
        if directory is not None:
            try:
                write_metadata(directory, build_metadata(args, camera, stats))
            except Exception as error:
                logger.error("Could not write metadata.json: %s", error)
            if stats.frames > 0:
                update_latest_link(root, directory)

    if directory is not None:
        if exit_code == 0:
            logger.info(
                "Saved %d frames to %s (video: %s)",
                stats.frames,
                directory,
                stats.video,
            )
        else:
            logger.error(
                "Partial recording kept in %s (%d frames).",
                directory,
                stats.frames,
            )
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
