#!/usr/bin/env python3
"""Thermal camera feed: continuous capture, preview rendering, and detection.

This module owns the thermal threads but not the HTTP server or CLI:

    capture_loop()   reads every complete ThermalFrame into a LatestValue
    preview_loop()   turns the newest frame into a JPEG at the preview rate
    detector_loop()  feeds the newest unseen frame to HotspotDetector at 5 Hz

``camera_live.py`` wires these loops together with the RGB feed and server.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable, List

import cv2

from live_preview import LatestValue, LiveStats, PreviewImage
from record_thermal import ThermalRenderer
from thermal_camera import ThermalCamera
from thermal_hotspot import HotspotDetector, HotspotEvent

logger = logging.getLogger("thermal_feed")

BAD_FRAME_LIMIT = 25
JPEG_QUALITY = 80


def capture_loop(
    camera: ThermalCamera,
    frames: LatestValue,
    stats: LiveStats,
    stop_event: threading.Event,
    errors: List[BaseException],
) -> None:
    """Read every complete frame from the only thermal camera owner."""
    stats.capture_started_monotonic = time.monotonic()
    stats.capture_last_monotonic = stats.capture_started_monotonic
    consecutive_bad = 0
    try:
        while not stop_event.is_set():
            frame = camera.read()
            if frame is None:
                stats.capture_skipped += 1
                consecutive_bad += 1
                if consecutive_bad >= BAD_FRAME_LIMIT:
                    raise RuntimeError(
                        "The thermal camera did not return complete frames "
                        "for {} reads.".format(BAD_FRAME_LIMIT)
                    )
                continue
            consecutive_bad = 0
            stats.capture_frames += 1
            stats.capture_last_monotonic = time.monotonic()
            frames.publish(frame)
    except BaseException as error:
        errors.append(error)
        logger.error("Thermal capture stopped: %s", error)
        stop_event.set()


def preview_loop(
    frames: LatestValue,
    preview: LatestValue,
    renderer: ThermalRenderer,
    stats: LiveStats,
    stop_event: threading.Event,
    preview_fps: float,
) -> None:
    """Render the newest thermal frame at preview_fps, skipping frames."""
    interval = 1.0 / preview_fps
    next_tick = time.monotonic()
    last_sequence = 0
    try:
        while not stop_event.is_set():
            delay = next_tick - time.monotonic()
            if delay > 0 and stop_event.wait(delay):
                break

            sequence, frame = frames.snapshot()
            if frame is not None and sequence != last_sequence:
                last_sequence = sequence
                try:
                    bgr, low, high = renderer.render(frame.temperature_c)
                    ok, encoded = cv2.imencode(
                        ".jpg",
                        bgr,
                        [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY],
                    )
                    if not ok:
                        raise RuntimeError(
                            "OpenCV could not encode the thermal JPEG."
                        )
                    preview.publish(
                        PreviewImage(encoded.tobytes(), low, high)
                    )
                    stats.preview_frames += 1
                except Exception as error:
                    stats.preview_errors += 1
                    logger.warning(
                        "Could not render thermal preview frame: %s", error
                    )

            next_tick += interval
            now = time.monotonic()
            if next_tick < now:
                next_tick = now + interval
    finally:
        preview.close()


def detector_loop(
    frames: LatestValue,
    detector: HotspotDetector,
    on_event: Callable[[HotspotEvent], None],
    stats: LiveStats,
    stop_event: threading.Event,
    errors: List[BaseException],
    detect_fps: float,
) -> None:
    """Process the newest unseen thermal frame at each detector tick."""
    interval = 1.0 / detect_fps
    next_tick = time.monotonic()
    last_sequence = 0
    try:
        while not stop_event.is_set():
            delay = next_tick - time.monotonic()
            if delay > 0 and stop_event.wait(delay):
                break

            sequence, frame = frames.snapshot()
            if frame is not None and sequence != last_sequence:
                last_sequence = sequence
                stats.detect_frames += 1
                events = detector.update(
                    frame.temperature_c, frame.timestamp_ns
                )
                for event in events:
                    stats.hotspot_events += 1
                    try:
                        on_event(event)
                    except Exception as error:
                        logger.error(
                            "Hotspot event callback failed: %s", error
                        )

            stats.detect_ticks += 1
            next_tick += interval
            now = time.monotonic()
            if next_tick < now:
                next_tick = now + interval
    except BaseException as error:
        errors.append(error)
        logger.error("Hotspot detector stopped: %s", error)
        stop_event.set()
