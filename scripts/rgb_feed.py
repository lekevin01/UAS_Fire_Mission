#!/usr/bin/env python3
"""RGB camera feed: continuous capture and JPEG preview encoding.

This module owns the RGB capture/preview loops.  An RGB failure is contained:
it marks the RGB state as stopped and closes the RGB preview, while the
thermal feed and HTTP server continue running.
"""

from __future__ import annotations

import logging
import threading
import time

import cv2

from live_preview import LatestValue, LiveStats, PreviewImage
from rgb_camera import RgbCamera

logger = logging.getLogger("rgb_feed")

BAD_FRAME_LIMIT = 25
JPEG_QUALITY = 75


def capture_loop(
    camera: RgbCamera,
    frames: LatestValue,
    stats: LiveStats,
    stop_event: threading.Event,
) -> None:
    """Read RGB frames continuously; an RGB failure does not stop thermal."""
    stats.rgb_started_monotonic = time.monotonic()
    stats.rgb_last_monotonic = stats.rgb_started_monotonic
    consecutive_bad = 0
    try:
        while not stop_event.is_set():
            frame = camera.read()
            if frame is None:
                stats.rgb_skipped += 1
                consecutive_bad += 1
                if consecutive_bad >= BAD_FRAME_LIMIT:
                    raise RuntimeError(
                        "The RGB camera did not return frames for "
                        "{} reads.".format(BAD_FRAME_LIMIT)
                    )
                continue
            consecutive_bad = 0
            stats.rgb_frames += 1
            stats.rgb_last_monotonic = time.monotonic()
            frames.publish(frame)
    except BaseException as error:
        if not stop_event.is_set():
            stats.rgb_available = False
            stats.rgb_stopped = True
            stats.rgb_error = str(error)
            logger.error(
                "RGB capture stopped: %s; thermal capture continues.", error
            )
    finally:
        frames.close()
        try:
            camera.close()
        except Exception:
            pass


def preview_loop(
    frames: LatestValue,
    preview: LatestValue,
    stats: LiveStats,
    stop_event: threading.Event,
    preview_fps: float,
) -> None:
    """Encode the newest RGB frame as JPEG at preview_fps."""
    interval = 1.0 / preview_fps
    next_tick = time.monotonic()
    last_sequence = 0
    try:
        while not stop_event.is_set():
            delay = next_tick - time.monotonic()
            if delay > 0 and stop_event.wait(delay):
                break

            sequence, frame = frames.snapshot()
            if frames.closed and (frame is None or sequence == last_sequence):
                break
            if frame is not None and sequence != last_sequence:
                last_sequence = sequence
                try:
                    ok, encoded = cv2.imencode(
                        ".jpg",
                        frame.bgr,
                        [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY],
                    )
                    if not ok:
                        raise RuntimeError(
                            "OpenCV could not encode the RGB JPEG."
                        )
                    preview.publish(
                        PreviewImage(encoded.tobytes(), 0.0, 0.0)
                    )
                    stats.rgb_preview_frames += 1
                except Exception as error:
                    stats.rgb_preview_errors += 1
                    logger.warning(
                        "Could not render RGB preview frame: %s", error
                    )

            next_tick += interval
            now = time.monotonic()
            if next_tick < now:
                next_tick = now + interval
    finally:
        preview.close()
