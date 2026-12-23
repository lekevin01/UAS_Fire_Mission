#!/usr/bin/env python3
"""Find persistent hot regions in radiometric thermal frames.

The detector is independent of the camera and ROS 2 so it can be tested on
recorded ``.npz`` data before going live:

    python3 scripts/thermal_hotspot.py ~/Downloads/latest --threshold 60

Live code uses the same class:

    from thermal_hotspot import HotspotConfig, HotspotDetector

    detector = HotspotDetector(HotspotConfig(threshold_c=60.0))
    events = detector.update(frame.temperature_c, frame.timestamp_ns)

Each call with a newer timestamp is one fresh frame.  A connected region at or
above the threshold must be matched in ``confirm_frames`` consecutive fresh
frames before one ``HotspotEvent`` is emitted.  A region that stays hot is not
reported again.  A reported region may briefly drop out for up to
``reacquire_timeout_s`` and still count as the same hotspot; only after a longer
disappearance is a later appearance a new hotspot.

Coordinates are pixels in the 80x62 frame: ``x`` is the column and ``y`` is
the row.
"""

from __future__ import annotations

import argparse
import logging
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator, List, Optional, Tuple

import cv2
import numpy as np

logger = logging.getLogger("thermal_hotspot")

DEFAULT_THRESHOLD_C = 60.0
DEFAULT_MIN_AREA_PX = 4
DEFAULT_CONFIRM_FRAMES = 3
DEFAULT_MATCH_DISTANCE_PX = 10.0
DEFAULT_REACQUIRE_TIMEOUT_S = 4.0
DEFAULT_DETECT_FPS = 5.0


@dataclass(frozen=True)
class HotspotConfig:
    """Settings for :class:`HotspotDetector`."""

    threshold_c: float = DEFAULT_THRESHOLD_C
    min_area_px: int = DEFAULT_MIN_AREA_PX
    confirm_frames: int = DEFAULT_CONFIRM_FRAMES
    match_distance_px: float = DEFAULT_MATCH_DISTANCE_PX
    reacquire_timeout_s: float = DEFAULT_REACQUIRE_TIMEOUT_S

    def __post_init__(self) -> None:
        if not math.isfinite(self.threshold_c):
            raise ValueError("threshold_c must be finite.")
        if self.min_area_px < 1:
            raise ValueError("min_area_px must be at least 1.")
        if self.confirm_frames < 1:
            raise ValueError("confirm_frames must be at least 1.")
        if (
            not math.isfinite(self.match_distance_px)
            or self.match_distance_px <= 0
        ):
            raise ValueError("match_distance_px must be positive and finite.")
        if (
            not math.isfinite(self.reacquire_timeout_s)
            or self.reacquire_timeout_s < 0
        ):
            raise ValueError(
                "reacquire_timeout_s must be non-negative and finite."
            )


@dataclass(frozen=True)
class HotspotEvent:
    """One hotspot that just reached the confirmation count."""

    timestamp_ns: int
    first_seen_ns: int
    peak_temperature_c: float
    area_px: int
    center_x: float
    center_y: float
    threshold_c: float
    frames_observed: int

    def describe(self) -> str:
        return (
            "peak {:.1f} C, area {} px, centre (x={:.1f}, y={:.1f}), "
            "{} consecutive fresh frames (threshold {:.1f} C)"
        ).format(
            self.peak_temperature_c,
            self.area_px,
            self.center_x,
            self.center_y,
            self.frames_observed,
            self.threshold_c,
        )

    def to_dict(self) -> dict:
        return {
            "timestamp_ns": self.timestamp_ns,
            "first_seen_ns": self.first_seen_ns,
            "peak_temperature_c": round(self.peak_temperature_c, 3),
            "area_px": self.area_px,
            "center_x_px": round(self.center_x, 2),
            "center_y_px": round(self.center_y, 2),
            "threshold_c": self.threshold_c,
            "frames_observed": self.frames_observed,
        }


@dataclass
class _Component:
    center_x: float
    center_y: float
    area_px: int
    peak_temperature_c: float


@dataclass
class _Track:
    center_x: float
    center_y: float
    frames: int
    first_seen_ns: int
    last_seen_ns: int
    reported: bool = False


class HotspotDetector:
    """Track connected hot regions across fresh frames.

    One call to :meth:`update` is one detector tick.  It finds 8-connected
    regions at or above ``threshold_c``, ignores regions smaller than
    ``min_area_px``, and matches each region to the nearest surviving track.
    Unreported tracks are dropped when no region matches them in a frame, so
    confirmation requires consecutive fresh frames.  A reported track is kept
    for up to ``reacquire_timeout_s`` so brief flicker does not re-trigger the
    same hotspot.
    """

    def __init__(self, config: Optional[HotspotConfig] = None):
        self.config = config or HotspotConfig()
        self._tracks: List[_Track] = []
        self._last_timestamp_ns: Optional[int] = None

    def reset(self) -> None:
        """Forget all tracks and accept the next timestamp again."""
        self._tracks.clear()
        self._last_timestamp_ns = None

    def update(self, temperature_c, timestamp_ns: int) -> List[HotspotEvent]:
        """Process one fresh frame and return any newly confirmed hotspots."""
        timestamp_ns = int(timestamp_ns)
        if (
            self._last_timestamp_ns is not None
            and timestamp_ns <= self._last_timestamp_ns
        ):
            logger.debug(
                "Ignoring stale frame timestamp %d (last %d).",
                timestamp_ns,
                self._last_timestamp_ns,
            )
            return []

        temperature = np.asarray(temperature_c, dtype=np.float32)
        if temperature.ndim != 2:
            raise ValueError(
                "temperature_c must be a 2D array, got shape {}.".format(
                    temperature.shape
                )
            )
        self._last_timestamp_ns = timestamp_ns
        reacquire_ns = int(
            round(self.config.reacquire_timeout_s * 1_000_000_000)
        )

        components = self._find_components(temperature)
        remaining = list(range(len(components)))
        updated_tracks: List[_Track] = []
        events: List[HotspotEvent] = []

        for track in self._tracks:
            best_index: Optional[int] = None
            best_distance = self.config.match_distance_px
            for index in remaining:
                component = components[index]
                distance = math.hypot(
                    component.center_x - track.center_x,
                    component.center_y - track.center_y,
                )
                if distance <= best_distance:
                    best_distance = distance
                    best_index = index

            if best_index is None:
                if (
                    track.reported
                    and timestamp_ns - track.last_seen_ns <= reacquire_ns
                ):
                    updated_tracks.append(track)
                continue

            component = components[best_index]
            remaining.remove(best_index)
            track.center_x = component.center_x
            track.center_y = component.center_y
            track.last_seen_ns = timestamp_ns
            track.frames += 1
            updated_tracks.append(track)
            if (
                not track.reported
                and track.frames >= self.config.confirm_frames
            ):
                track.reported = True
                events.append(
                    self._make_event(component, track, timestamp_ns)
                )

        for index in remaining:
            component = components[index]
            track = _Track(
                center_x=component.center_x,
                center_y=component.center_y,
                frames=1,
                first_seen_ns=timestamp_ns,
                last_seen_ns=timestamp_ns,
            )
            updated_tracks.append(track)
            if track.frames >= self.config.confirm_frames:
                track.reported = True
                events.append(
                    self._make_event(component, track, timestamp_ns)
                )

        self._tracks = updated_tracks
        return events

    def _find_components(self, temperature: np.ndarray) -> List[_Component]:
        hot = np.isfinite(temperature) & (
            temperature >= self.config.threshold_c
        )
        count, labels, stats, centroids = cv2.connectedComponentsWithStats(
            hot.astype(np.uint8),
            connectivity=8,
            ltype=cv2.CV_32S,
        )
        components = []
        for label in range(1, count):
            area = int(stats[label, cv2.CC_STAT_AREA])
            if area < self.config.min_area_px:
                continue
            peak = float(np.max(temperature[labels == label]))
            components.append(
                _Component(
                    center_x=float(centroids[label][0]),
                    center_y=float(centroids[label][1]),
                    area_px=area,
                    peak_temperature_c=peak,
                )
            )
        return components

    def _make_event(
        self, component: _Component, track: _Track, timestamp_ns: int
    ) -> HotspotEvent:
        return HotspotEvent(
            timestamp_ns=timestamp_ns,
            first_seen_ns=track.first_seen_ns,
            peak_temperature_c=component.peak_temperature_c,
            area_px=component.area_px,
            center_x=component.center_x,
            center_y=component.center_y,
            threshold_c=self.config.threshold_c,
            frames_observed=track.frames,
        )


def load_recording(path: Path) -> Tuple[np.ndarray, np.ndarray]:
    """Load temperature frames and host timestamps from a run or one NPZ."""
    source = Path(path).expanduser()
    if source.is_dir():
        files = sorted(source.glob("temperatures-*.npz"))
    elif source.is_file():
        files = [source]
    else:
        raise FileNotFoundError("Recording not found: {}".format(source))
    if not files:
        raise FileNotFoundError(
            "No temperatures-*.npz files in {}".format(source)
        )

    temperature_batches = []
    time_batches = []
    for file in files:
        with np.load(file) as data:
            if "temperature_c" not in data or "unix_time_ns" not in data:
                raise ValueError(
                    "{} must contain temperature_c and unix_time_ns.".format(
                        file
                    )
                )
            temperatures = np.asarray(data["temperature_c"])
            times = np.asarray(data["unix_time_ns"], dtype=np.int64)
        if temperatures.ndim != 3:
            raise ValueError(
                "{}: temperature_c must be (frames, height, width).".format(
                    file
                )
            )
        if len(temperatures) != len(times):
            raise ValueError(
                "{}: temperature_c and unix_time_ns lengths differ.".format(
                    file
                )
            )
        temperature_batches.append(temperatures)
        time_batches.append(times)

    temperatures = np.concatenate(temperature_batches)
    times = np.concatenate(time_batches)
    if len(temperatures) == 0:
        raise ValueError("Recording contains no frames.")
    order = np.argsort(times, kind="stable")
    return temperatures[order], times[order]


def _replay_indices(
    times_ns: np.ndarray, detect_fps: float
) -> Iterator[int]:
    """Yield the newest frame index at each simulated detector tick."""
    elapsed = (times_ns - times_ns[0]) / 1e9
    interval = 1.0 / detect_fps
    tick = 0.0
    last_index = -1
    while tick <= elapsed[-1] + 1e-9:
        index = int(np.searchsorted(elapsed, tick, side="right")) - 1
        if index >= 0 and index != last_index:
            last_index = index
            yield index
        tick += interval
    # Evaluate the final frame even if it arrived after the last 5 Hz tick.
    if last_index < len(times_ns) - 1:
        yield len(times_ns) - 1


def replay(
    path: Path, config: HotspotConfig, detect_fps: float
) -> Tuple[int, int, List[HotspotEvent]]:
    """Run the detector over a recording at a simulated tick rate."""
    temperatures, times_ns = load_recording(path)
    elapsed_s = max((int(times_ns[-1]) - int(times_ns[0])) / 1e9, 0.0)
    logger.info(
        "Loaded %d frames, %.2f s from %s",
        len(temperatures),
        elapsed_s,
        Path(path).expanduser(),
    )
    logger.info(
        "Replaying at %.1f Hz: threshold %.1f C, min area %d px, "
        "persistence %d fresh frames, match distance %.1f px",
        detect_fps,
        config.threshold_c,
        config.min_area_px,
        config.confirm_frames,
        config.match_distance_px,
    )

    detector = HotspotDetector(config)
    fresh_frames = 0
    events: List[HotspotEvent] = []
    for index in _replay_indices(times_ns, detect_fps):
        fresh_frames += 1
        for event in detector.update(
            temperatures[index], int(times_ns[index])
        ):
            events.append(event)
            logger.warning("HOTSPOT CONFIRMED: %s", event.describe())

    if not events:
        highest = float(np.max(temperatures))
        logger.info(
            "No hotspot confirmed. Highest recorded temperature: %.1f C "
            "(threshold %.1f C).",
            highest,
            config.threshold_c,
        )
    logger.info(
        "Replay finished: %d fresh frames, %d confirmed hotspot event(s).",
        fresh_frames,
        len(events),
    )
    return fresh_frames, len(temperatures), events


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "path",
        type=Path,
        help="Recording folder (containing temperatures-*.npz) or one .npz file.",
    )
    parser.add_argument(
        "--threshold",
        type=float,
        default=DEFAULT_THRESHOLD_C,
        metavar="C",
        help="Hotspot threshold in Celsius (default: %(default)s).",
    )
    parser.add_argument(
        "--min-area",
        type=int,
        default=DEFAULT_MIN_AREA_PX,
        metavar="PIXELS",
        help="Minimum connected region size in pixels (default: %(default)s).",
    )
    parser.add_argument(
        "--frames",
        type=int,
        default=DEFAULT_CONFIRM_FRAMES,
        metavar="N",
        help="Fresh frames required to confirm a hotspot (default: %(default)s).",
    )
    parser.add_argument(
        "--match-distance",
        type=float,
        default=DEFAULT_MATCH_DISTANCE_PX,
        metavar="PIXELS",
        help="Maximum centroid movement between frames (default: %(default)s).",
    )
    parser.add_argument(
        "--reacquire-seconds",
        type=float,
        default=DEFAULT_REACQUIRE_TIMEOUT_S,
        metavar="SECONDS",
        help="How long a reported hotspot may briefly disappear and still "
        "count as the same hotspot (default: %(default)s).",
    )
    parser.add_argument(
        "--detect-fps",
        type=float,
        default=DEFAULT_DETECT_FPS,
        help="Simulated detector rate in Hz (default: %(default)s).",
    )
    args = parser.parse_args(argv)
    if not math.isfinite(args.detect_fps) or args.detect_fps <= 0:
        parser.error("--detect-fps must be a positive number.")
    try:
        HotspotConfig(
            threshold_c=args.threshold,
            min_area_px=args.min_area,
            confirm_frames=args.frames,
            match_distance_px=args.match_distance,
            reacquire_timeout_s=args.reacquire_seconds,
        )
    except ValueError as error:
        parser.error(str(error))
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    logging.basicConfig(
        level=os.environ.get("LOGLEVEL", "INFO").upper(),
        format="%(asctime)s %(levelname)s: %(message)s",
        datefmt="%H:%M:%S",
    )
    try:
        config = HotspotConfig(
            threshold_c=args.threshold,
            min_area_px=args.min_area,
            confirm_frames=args.frames,
            match_distance_px=args.match_distance,
        )
        replay(args.path, config, args.detect_fps)
    except KeyboardInterrupt:
        logger.info("Replay interrupted.")
        return 130
    except (OSError, ValueError, RuntimeError) as error:
        logger.error("Hotspot replay failed: %s", error)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
