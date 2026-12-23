#!/usr/bin/env python3
"""Combined live thermal + RGB preview app and CLI.

This is the only module that knows about both cameras.  It wires together:

    thermal_feed.py  thermal capture, ThermalRenderer JPEG preview, detector loop
    rgb_feed.py      RGB capture and JPEG preview
    live_preview.py  latest-frame mailboxes, MJPEG/HTTP server, browser page
    rgb_camera.py    UVC RGB driver (optional; auto-detected)
    thermal_camera/  thermal USB driver

Run on the Pi from the repository root (with the camera venv active):

    python3 scripts/thermal_live.py
    python3 scripts/camera_live.py --detect --hotspot-threshold 60

Open the URL printed at startup in the laptop browser.  The address is derived
from the Pi's current network address; no IP is stored in the code.  Closing
the browser tab only ends that MJPEG client; capture and detection continue.
Press Ctrl+C to stop; ``--seconds`` is an optional test timer.

The event callback in ``run()`` is the plug-in point for a laptop ROS 2 pause
bridge; this process stays ROS-agnostic.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import os
import signal
import sys
import threading
import time
from typing import List, Optional

from live_preview import (
    DEFAULT_HOST,
    DEFAULT_PORT,
    DEFAULT_PREVIEW_FPS,
    MAX_PREVIEW_FPS,
    LatestValue,
    LiveHTTPServer,
    LiveStats,
    advertised_url,
)
from record_thermal import DEFAULT_FPS, DEFAULT_PALETTE, ThermalRenderer
from rgb_camera import (
    DEFAULT_FPS as RGB_DEFAULT_FPS,
    DEFAULT_HEIGHT as RGB_DEFAULT_HEIGHT,
    DEFAULT_WIDTH as RGB_DEFAULT_WIDTH,
    RgbCamera,
)
from rgb_feed import (
    capture_loop as rgb_capture_loop,
    preview_loop as rgb_preview_loop,
)
from senxor.utils import get_colormap
from thermal_camera import BACKEND_NAME, BACKEND_VERSION, ThermalCamera
from thermal_feed import (
    capture_loop as thermal_capture_loop,
    detector_loop,
    preview_loop as thermal_preview_loop,
)
from thermal_hotspot import (
    DEFAULT_CONFIRM_FRAMES,
    DEFAULT_DETECT_FPS,
    DEFAULT_MATCH_DISTANCE_PX,
    DEFAULT_MIN_AREA_PX,
    DEFAULT_REACQUIRE_TIMEOUT_S,
    DEFAULT_THRESHOLD_C,
    HotspotConfig,
    HotspotDetector,
    HotspotEvent,
)

logger = logging.getLogger("camera_live")


def log_progress(stats: LiveStats, args) -> None:
    span = max(
        stats.capture_last_monotonic - stats.capture_started_monotonic, 1e-6
    )
    capture_fps = stats.capture_frames / span
    parts = [
        "Thermal capture: {} frames ({:.1f} fps), {} skipped".format(
            stats.capture_frames,
            capture_fps,
            stats.capture_skipped,
        ),
        "Thermal preview: {} JPEG frames, {} errors".format(
            stats.preview_frames,
            stats.preview_errors,
        ),
    ]
    if args.detect:
        parts.append(
            "Detection: {} fresh frames, {} events".format(
                stats.detect_frames,
                stats.hotspot_events,
            )
        )
    logger.info(" | ".join(parts))
    if stats.rgb_stopped:
        logger.warning(
            "RGB capture stopped: %s; thermal continues.",
            stats.rgb_error or "unknown error",
        )
    elif stats.rgb_started_monotonic > 0:
        rgb_span = max(
            stats.rgb_last_monotonic - stats.rgb_started_monotonic, 1e-6
        )
        rgb_fps = stats.rgb_frames / rgb_span
        logger.info(
            "RGB capture: %d frames (%.1f fps), %d skipped | "
            "RGB preview: %d JPEGs, %d errors",
            stats.rgb_frames,
            rgb_fps,
            stats.rgb_skipped,
            stats.rgb_preview_frames,
            stats.rgb_preview_errors,
        )
    elif stats.rgb_error:
        logger.warning("RGB camera unavailable: %s", stats.rgb_error)


def log_summary(stats: LiveStats, args) -> None:
    span = stats.capture_last_monotonic - stats.capture_started_monotonic
    if stats.capture_frames > 1 and span > 0:
        capture_fps = (stats.capture_frames - 1) / span
        fps_text = "{:.1f} fps".format(capture_fps)
    else:
        fps_text = "n/a"
    message = (
        "Summary: {} valid camera frames ({} measured), {} skipped; "
        "{} preview JPEG frames, {} render errors".format(
            stats.capture_frames,
            fps_text,
            stats.capture_skipped,
            stats.preview_frames,
            stats.preview_errors,
        )
    )
    if args.detect:
        message += (
            "; {} fresh detector frames, {} confirmed events".format(
                stats.detect_frames,
                stats.hotspot_events,
            )
        )
    logger.info("%s.", message)
    if stats.rgb_started_monotonic > 0:
        rgb_span = stats.rgb_last_monotonic - stats.rgb_started_monotonic
        if stats.rgb_frames > 1 and rgb_span > 0:
            rgb_fps = (stats.rgb_frames - 1) / rgb_span
            rgb_fps_text = "{:.1f} fps".format(rgb_fps)
        else:
            rgb_fps_text = "n/a"
        logger.info(
            "RGB summary: %d valid frames (%s measured), %d skipped; "
            "%d preview JPEGs, %d render errors.",
            stats.rgb_frames,
            rgb_fps_text,
            stats.rgb_skipped,
            stats.rgb_preview_frames,
            stats.rgb_preview_errors,
        )
    if stats.rgb_error:
        logger.warning("RGB camera: %s", stats.rgb_error)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--host",
        default=DEFAULT_HOST,
        help="HTTP bind address (default: %(default)s, reachable on the LAN).",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=DEFAULT_PORT,
        help="HTTP port (default: %(default)s).",
    )
    parser.add_argument(
        "--fps",
        type=float,
        default=DEFAULT_FPS,
        help="Requested thermal camera frame rate (default: %(default)s).",
    )
    parser.add_argument(
        "--preview-fps",
        type=float,
        default=DEFAULT_PREVIEW_FPS,
        help="MJPEG render and send rate (default: %(default)s; 5-10 is the "
        "intended range).",
    )
    parser.add_argument(
        "--no-rgb",
        action="store_true",
        help="Do not open or preview the RGB camera (default: auto-detect a "
        "UVC camera).",
    )
    parser.add_argument(
        "--rgb-device",
        default=None,
        metavar="DEVICE",
        help="RGB device such as /dev/video0 or index 0 (default: "
        "auto-detect a UVC camera).",
    )
    parser.add_argument(
        "--rgb-width",
        type=int,
        default=RGB_DEFAULT_WIDTH,
        metavar="PIXELS",
        help="Requested RGB width (default: %(default)s).",
    )
    parser.add_argument(
        "--rgb-height",
        type=int,
        default=RGB_DEFAULT_HEIGHT,
        metavar="PIXELS",
        help="Requested RGB height (default: %(default)s).",
    )
    parser.add_argument(
        "--rgb-fps",
        type=float,
        default=RGB_DEFAULT_FPS,
        help="Requested RGB capture rate (default: %(default)s).",
    )
    parser.add_argument(
        "--palette",
        default=DEFAULT_PALETTE,
        help="Thermal color palette (default: %(default)s).",
    )
    parser.add_argument(
        "--temp-range",
        nargs=2,
        type=float,
        metavar=("LOW", "HIGH"),
        help="Fixed thermal colour range in Celsius (default: rolling min/max).",
    )
    parser.add_argument(
        "--no-filter",
        action="store_true",
        help="Disable the thermal camera's temporal noise filter.",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=None,
        help="Stop after this many seconds (default: Ctrl+C).",
    )
    parser.add_argument(
        "--detect",
        action="store_true",
        help="Run hotspot detection at --detect-fps (default: off).",
    )
    parser.add_argument(
        "--detect-fps",
        type=float,
        default=DEFAULT_DETECT_FPS,
        help="Hotspot detector rate in Hz (default: %(default)s).",
    )
    parser.add_argument(
        "--hotspot-threshold",
        type=float,
        default=DEFAULT_THRESHOLD_C,
        metavar="C",
        help="Hotspot threshold in Celsius (default: %(default)s).",
    )
    parser.add_argument(
        "--hotspot-min-area",
        type=int,
        default=DEFAULT_MIN_AREA_PX,
        metavar="PIXELS",
        help="Minimum connected region size in pixels (default: %(default)s).",
    )
    parser.add_argument(
        "--hotspot-frames",
        type=int,
        default=DEFAULT_CONFIRM_FRAMES,
        metavar="N",
        help="Fresh frames required to confirm a hotspot (default: %(default)s).",
    )
    parser.add_argument(
        "--hotspot-match-distance",
        type=float,
        default=DEFAULT_MATCH_DISTANCE_PX,
        metavar="PIXELS",
        help="Maximum centroid movement between frames (default: %(default)s).",
    )
    parser.add_argument(
        "--hotspot-reacquire-seconds",
        type=float,
        default=DEFAULT_REACQUIRE_TIMEOUT_S,
        metavar="SECONDS",
        help="How long a reported hotspot may briefly disappear and still "
        "count as the same hotspot (default: %(default)s).",
    )
    args = parser.parse_args(argv)

    if not math.isfinite(args.fps) or args.fps <= 0:
        parser.error("--fps must be a positive number.")
    if (
        not math.isfinite(args.preview_fps)
        or args.preview_fps <= 0
        or args.preview_fps > MAX_PREVIEW_FPS
    ):
        parser.error(
            "--preview-fps must be greater than 0 and at most {}.".format(
                MAX_PREVIEW_FPS
            )
        )
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535.")
    if ":" in args.host:
        parser.error("--host supports IPv4 addresses only (default 0.0.0.0).")
    if args.no_rgb and args.rgb_device is not None:
        parser.error("--rgb-device cannot be combined with --no-rgb.")
    if args.rgb_width < 1 or args.rgb_height < 1:
        parser.error("--rgb-width and --rgb-height must be positive.")
    if not math.isfinite(args.rgb_fps) or args.rgb_fps <= 0:
        parser.error("--rgb-fps must be a positive number.")
    if args.seconds is not None and (
        not math.isfinite(args.seconds) or args.seconds <= 0
    ):
        parser.error("--seconds must be a positive number.")
    if args.temp_range is not None:
        low, high = args.temp_range
        if not math.isfinite(low) or not math.isfinite(high) or high <= low:
            parser.error("--temp-range needs finite LOW < HIGH in Celsius.")
    if not math.isfinite(args.detect_fps) or args.detect_fps <= 0:
        parser.error("--detect-fps must be a positive number.")
    try:
        HotspotConfig(
            threshold_c=args.hotspot_threshold,
            min_area_px=args.hotspot_min_area,
            confirm_frames=args.hotspot_frames,
            match_distance_px=args.hotspot_match_distance,
            reacquire_timeout_s=args.hotspot_reacquire_seconds,
        )
    except ValueError as error:
        parser.error(str(error))
    try:
        get_colormap(args.palette)
    except Exception:
        parser.error(
            "Unsupported palette {!r} (try inferno, ironbow, rainbow2, "
            "magma, turbo, jet or viridis).".format(args.palette)
        )
    return args


def run(args) -> int:
    stop_event = threading.Event()
    errors: List[BaseException] = []
    frames = LatestValue()
    preview = LatestValue()
    rgb_frames: Optional[LatestValue] = None
    rgb_preview: Optional[LatestValue] = None
    rgb_camera: Optional[RgbCamera] = None
    stats = LiveStats()
    camera = ThermalCamera(
        fps=args.fps,
        use_filter=not args.no_filter,
    )
    server: Optional[LiveHTTPServer] = None
    server_thread: Optional[threading.Thread] = None
    started_threads: List[threading.Thread] = []
    previous_sigterm = None
    interrupted = False
    error: Optional[BaseException] = None
    started = False

    def start_thread(thread: threading.Thread) -> None:
        thread.start()
        started_threads.append(thread)

    try:
        if threading.current_thread() is threading.main_thread():
            previous_sigterm = signal.getsignal(signal.SIGTERM)
            signal.signal(signal.SIGTERM, signal.default_int_handler)

        camera.open()
        logger.info(
            "Camera: %s %s on %s, %dx%d, requested %.2f fps, reported %.2f fps",
            BACKEND_NAME,
            BACKEND_VERSION,
            camera.port,
            camera.width,
            camera.height,
            camera.requested_fps,
            camera.fps,
        )
        renderer = ThermalRenderer(
            (camera.height, camera.width),
            tuple(args.temp_range) if args.temp_range is not None else None,
            args.palette,
        )
        detector = (
            HotspotDetector(
                HotspotConfig(
                    threshold_c=args.hotspot_threshold,
                    min_area_px=args.hotspot_min_area,
                    confirm_frames=args.hotspot_frames,
                    match_distance_px=args.hotspot_match_distance,
                    reacquire_timeout_s=args.hotspot_reacquire_seconds,
                )
            )
            if args.detect
            else None
        )

        server = LiveHTTPServer(
            (args.host, args.port),
            preview,
            stop_event,
            stats,
        )
        server_thread = threading.Thread(
            target=server.serve_forever,
            name="http",
            daemon=True,
        )
        server_thread.start()

        camera.start()

        def on_hotspot(event: HotspotEvent) -> None:
            event_id = server.events.publish(event.to_dict())
            logger.warning("HOTSPOT CONFIRMED: %s", event.describe())
            logger.debug(
                "Hotspot event #%d JSON: %s",
                event_id,
                json.dumps(event.to_dict()),
            )
            # Stage 3 plug-in point: send this event to a ROS 2 pause client
            # (for example, an HTTP POST to a small bridge on the laptop that
            # calls /mission/pause).  The callback runs in the detector thread,
            # so a slow or failed request cannot stall capture.

        capture_thread = threading.Thread(
            target=thermal_capture_loop,
            args=(camera, frames, stats, stop_event, errors),
            name="thermal-capture",
            daemon=True,
        )
        preview_thread = threading.Thread(
            target=thermal_preview_loop,
            args=(
                frames,
                preview,
                renderer,
                stats,
                stop_event,
                args.preview_fps,
            ),
            name="thermal-preview",
            daemon=True,
        )
        detector_thread = None
        if detector is not None:
            detector_thread = threading.Thread(
                target=detector_loop,
                args=(
                    frames,
                    detector,
                    on_hotspot,
                    stats,
                    stop_event,
                    errors,
                    args.detect_fps,
                ),
                name="detector",
                daemon=True,
            )

        start_thread(capture_thread)
        start_thread(preview_thread)
        if detector_thread is not None:
            start_thread(detector_thread)
        started = True

        url = advertised_url(args.host, args.port)
        logger.info("Open this URL in the laptop browser: %s", url)
        logger.info("Thermal endpoints: /, /stream (MJPEG), /snapshot.jpg")
        if args.detect:
            logger.info(
                "Hotspot detection: %.1f Hz, threshold %.1f C, min area %d px, "
                "persistence %d fresh frames, match distance %.1f px, "
                "reacquire timeout %.1f s.",
                args.detect_fps,
                args.hotspot_threshold,
                args.hotspot_min_area,
                args.hotspot_frames,
                args.hotspot_match_distance,
                args.hotspot_reacquire_seconds,
            )
        else:
            logger.info(
                "Hotspot detection: off (add --detect to enable it)."
            )
        logger.info("Press Ctrl+C to stop.")

        # Open RGB after thermal is already serving.  A slow RGB camera open
        # cannot block the thermal preview or the HTTP server.
        if args.no_rgb:
            logger.info("RGB preview: disabled (--no-rgb).")
        else:
            logger.info("Opening RGB camera...")
            candidate_rgb = RgbCamera(
                device=args.rgb_device,
                width=args.rgb_width,
                height=args.rgb_height,
                fps=args.rgb_fps,
            )
            rgb_camera = candidate_rgb
            try:
                candidate_rgb.open()
            except Exception as rgb_error:
                rgb_camera = None
                candidate_rgb.close()
                stats.rgb_available = False
                stats.rgb_error = str(rgb_error)
                logger.warning(
                    "RGB camera unavailable (%s); continuing with "
                    "thermal only.",
                    rgb_error,
                )
            else:
                rgb_frames = LatestValue()
                rgb_preview = LatestValue()
                server.rgb_preview = rgb_preview
                stats.rgb_available = True
                stats.rgb_error = ""
                rgb_capture_thread = threading.Thread(
                    target=rgb_capture_loop,
                    args=(rgb_camera, rgb_frames, stats, stop_event),
                    name="rgb-capture",
                    daemon=True,
                )
                rgb_preview_thread = threading.Thread(
                    target=rgb_preview_loop,
                    args=(
                        rgb_frames,
                        rgb_preview,
                        stats,
                        stop_event,
                        args.preview_fps,
                    ),
                    name="rgb-preview",
                    daemon=True,
                )
                start_thread(rgb_capture_thread)
                start_thread(rgb_preview_thread)
                logger.info(
                    "RGB preview ready: /rgb/stream (MJPEG), "
                    "/rgb/snapshot.jpg"
                )

        deadline = (
            time.monotonic() + args.seconds
            if args.seconds is not None
            else None
        )
        next_report = time.monotonic() + 5.0
        while True:
            if errors:
                raise errors[0]
            if deadline is not None and time.monotonic() >= deadline:
                logger.info("Stopping after %.1f seconds.", args.seconds)
                break
            if stop_event.wait(0.2):
                if errors:
                    raise errors[0]
                break
            if time.monotonic() >= next_report:
                log_progress(stats, args)
                next_report = time.monotonic() + 5.0

    except KeyboardInterrupt:
        interrupted = True
        logger.info("Stopping live preview...")
    except Exception as caught:
        error = caught
        logger.error("Live preview failed: %s", caught)
        logger.debug("Details", exc_info=True)
    finally:
        stop_event.set()
        frames.close()
        preview.close()
        if rgb_frames is not None:
            rgb_frames.close()
        if rgb_preview is not None:
            rgb_preview.close()
        if server_thread is not None and server_thread.is_alive():
            server.shutdown()
            server_thread.join(timeout=5.0)
        if server is not None:
            server.server_close()
        for thread in started_threads:
            try:
                thread.join(timeout=5.0)
                if thread.is_alive():
                    logger.warning(
                        "Thread %s did not stop within 5 seconds.",
                        thread.name,
                    )
            except Exception as join_error:
                logger.warning(
                    "Could not join thread %s: %s",
                    thread.name,
                    join_error,
                )
        try:
            camera.close()
        except Exception as close_error:
            logger.warning("Could not close camera cleanly: %s", close_error)
        if rgb_camera is not None:
            try:
                rgb_camera.close()
            except Exception as close_error:
                logger.warning(
                    "Could not close RGB camera cleanly: %s", close_error
                )
        if previous_sigterm is not None:
            signal.signal(signal.SIGTERM, previous_sigterm)
        if started:
            log_summary(stats, args)

    if error is not None:
        return 1
    if interrupted:
        return 130
    return 0


def main(argv=None) -> int:
    args = parse_args(argv)
    logging.basicConfig(
        level=os.environ.get("LOGLEVEL", "INFO").upper(),
        format="%(asctime)s %(levelname)s: %(message)s",
        datefmt="%H:%M:%S",
    )
    try:
        return run(args)
    except KeyboardInterrupt:
        logger.info("Live preview interrupted.")
        return 130


if __name__ == "__main__":
    sys.exit(main())
