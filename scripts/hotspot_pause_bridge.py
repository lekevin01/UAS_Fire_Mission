#!/usr/bin/env python3
"""Laptop ROS 2 bridge: watch Pi hotspot events and pause the mission.

The Pi runs the thermal camera and live preview; it has no ROS 2.  This bridge
watches the Pi's confirmed-event endpoint and calls the mission's
``/mission/pause`` service on the laptop:

    Pi:     python3 scripts/thermal_live.py --detect --hotspot-threshold 60
    Laptop: python3 scripts/hotspot_pause_bridge.py --pi-url http://PI_ADDRESS:8080

Run this on the laptop in a terminal with ROS 2 sourced:

    source /opt/ros/jazzy/setup.bash
    source ~/Workspace/UAS_Fire_Mission/install/setup.bash

By default the mission stays paused until you resume it (the mission
auto-lands after its 30-second pause limit).  Add ``--resume-after 5`` to
resume automatically after 5 seconds.  Only events confirmed after the bridge
starts are acted on; ``--include-existing`` is for testing events already
shown by the Pi.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
import urllib.request
from typing import Optional

try:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_srvs.srv import SetBool
except ImportError as error:
    raise SystemExit(
        "This bridge runs on the laptop and needs ROS 2. Run:\n"
        "  source /opt/ros/jazzy/setup.bash\n"
        "  source ~/Workspace/UAS_Fire_Mission/install/setup.bash\n"
        "then start the bridge again."
    ) from error


class HotspotPauseBridge(Node):
    """Poll Pi events and request mission pause/resume through ROS 2."""

    def __init__(
        self,
        pi_url: str,
        service_name: str,
        resume_after: float,
        include_existing: bool,
        poll_interval: float,
    ) -> None:
        super().__init__("hotspot_pause_bridge")
        self._pi_url = pi_url.rstrip("/")
        self._service_name = service_name
        self._resume_after = resume_after
        self._include_existing = include_existing
        self._poll_interval = poll_interval
        self._stop_event = threading.Event()
        self._client = self.create_client(SetBool, service_name)
        self._last_id = 0
        self._bootstrapped = False
        self._paused = False
        self._resume_at: Optional[float] = None
        self._connected: Optional[bool] = None
        resume_text = (
            "manual"
            if self._resume_after <= 0
            else "{:.1f}s".format(self._resume_after)
        )
        self.get_logger().info(
            f"Watching {self._pi_url}/events; service "
            f"{self._service_name}; resume_after={resume_text}"
        )

    def stop(self) -> None:
        self._stop_event.set()

    def _fetch_events(self, since: Optional[int]):
        url = self._pi_url + "/events"
        if since is not None:
            url += "?since={}".format(int(since))
        request = urllib.request.Request(
            url, headers={"Cache-Control": "no-store"}
        )
        try:
            with urllib.request.urlopen(request, timeout=2.0) as response:
                payload = json.load(response)
            latest = int(payload["latest_id"])
            events = payload["events"]
            if not isinstance(events, list):
                raise ValueError("events must be a list")
        except Exception as error:
            if self._connected is not False:
                self.get_logger().warning(
                    f"Cannot read {self._pi_url}/events ({error}); retrying..."
                )
                self._connected = False
            return None
        if self._connected is not True:
            self.get_logger().info(
                f"Connected to Pi live server at {self._pi_url}"
            )
            self._connected = True
        return latest, events

    def _bootstrap(self) -> None:
        payload = self._fetch_events(None)
        if payload is None:
            return
        latest, events = payload
        self._last_id = latest
        self._bootstrapped = True
        if self._include_existing:
            if events:
                self.get_logger().info(
                    f"Processing {len(events)} existing event(s) because "
                    "--include-existing is set."
                )
                self._handle_events(events)
            else:
                self.get_logger().info("No existing events to process.")
        elif latest:
            self.get_logger().info(
                f"Ignoring {latest} existing event(s); waiting for new "
                "hotspots."
            )
        else:
            self.get_logger().info("Waiting for a confirmed hotspot.")

    def _poll_once(self) -> None:
        payload = self._fetch_events(self._last_id)
        if payload is None:
            return
        latest, events = payload
        if latest < self._last_id:
            self.get_logger().warning(
                f"Pi event counter reset (was {self._last_id}, now {latest}); "
                "waiting for new events."
            )
            self._last_id = latest
            return
        if events:
            self._handle_events(events)
        self._last_id = max(self._last_id, latest)

    def _handle_events(self, events) -> None:
        for event in events:
            if not isinstance(event, dict):
                continue
            event_id = event.get("id", "?")
            self.get_logger().info(
                f"Hotspot event #{event_id}: {self._describe(event)}"
            )
            self._handle_hotspot()

    @staticmethod
    def _describe(event: dict) -> str:
        try:
            return (
                "peak {:.1f} C, area {} px, centre (x={:.1f}, y={:.1f})"
            ).format(
                float(event.get("peak_temperature_c", float("nan"))),
                int(event.get("area_px", -1)),
                float(event.get("center_x_px", float("nan"))),
                float(event.get("center_y_px", float("nan"))),
            )
        except (TypeError, ValueError):
            return "confirmed hotspot"

    def _handle_hotspot(self) -> None:
        if self._paused:
            # The mission is already holding for the current hotspot; keep the
            # existing resume timer instead of sending another pause request.
            self.get_logger().info(
                "Mission is already paused; ignoring new hotspot until resume."
            )
            return
        response = self._call_pause(True)
        if response is None:
            return
        if not response.success:
            self.get_logger().warning(f"Pause rejected: {response.message}")
            self._paused = False
            self._resume_at = None
            return
        self._paused = True
        if self._resume_after > 0:
            self._resume_at = time.monotonic() + self._resume_after
            self.get_logger().info(
                f"Mission paused; auto-resume in {self._resume_after:.1f} s."
            )
        else:
            self.get_logger().info(
                f"Mission paused; resume manually with: ros2 service call "
                f"{self._service_name} std_srvs/srv/SetBool "
                "\"{data: false}\""
            )

    def _maybe_resume(self) -> None:
        if (
            not self._paused
            or self._resume_at is None
            or time.monotonic() < self._resume_at
        ):
            return
        response = self._call_pause(False)
        if response is None:
            # Service unavailable: try again shortly, still within the
            # bridge's own retry loop.
            self._resume_at = time.monotonic() + 1.0
            return
        self._paused = False
        self._resume_at = None
        if response.success:
            self.get_logger().info("Mission resumed.")
        else:
            self.get_logger().warning(
                f"Resume rejected: {response.message}"
            )

    def _service_ready(self, timeout: float = 2.0) -> bool:
        deadline = time.monotonic() + timeout
        while not self._stop_event.is_set():
            if self._client.service_is_ready():
                return True
            if time.monotonic() >= deadline:
                break
            time.sleep(0.05)
        if not self._stop_event.is_set():
            self.get_logger().warning(
                f"Service {self._service_name} is not available; is the "
                "mission running?"
            )
        return False

    def _call_pause(self, paused: bool):
        if not self._service_ready():
            return None
        request = SetBool.Request()
        request.data = bool(paused)
        future = self._client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _future: done.set())
        if not done.wait(timeout=5.0):
            self.get_logger().warning(
                f"Timed out waiting for {self._service_name} response."
            )
            return None
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().warning(
                f"Service call to {self._service_name} failed: {error}"
            )
            return None
        if response is None:
            self.get_logger().warning(
                f"Service {self._service_name} returned no response."
            )
            return None
        action = "Pause" if paused else "Resume"
        self.get_logger().info(
            f"{action} requested: success={response.success} "
            f"message={response.message}"
        )
        return response

    def poll_loop(self) -> None:
        while not self._stop_event.is_set():
            if not self._bootstrapped:
                self._bootstrap()
            else:
                self._poll_once()
            self._maybe_resume()
            self._stop_event.wait(self._poll_interval)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--pi-url",
        required=True,
        help="Pi live-preview URL printed at startup (paste that URL; "
        "for example http://PI_ADDRESS:8080).",
    )
    parser.add_argument(
        "--service",
        default="/mission/pause",
        help="Mission pause service (default: %(default)s).",
    )
    parser.add_argument(
        "--resume-after",
        type=float,
        default=0.0,
        metavar="SECONDS",
        help="Resume automatically after this many seconds; 0 means resume "
        "manually (default: %(default)s).",
    )
    parser.add_argument(
        "--include-existing",
        action="store_true",
        help="Process hotspot events already on the Pi when the bridge starts "
        "(for testing).",
    )
    parser.add_argument(
        "--poll-interval",
        type=float,
        default=0.25,
        metavar="SECONDS",
        help="How often to check the Pi for new events (default: %(default)s).",
    )
    args = parser.parse_args(argv)

    args.pi_url = args.pi_url.strip().rstrip("/")
    if not args.pi_url.startswith(("http://", "https://")):
        parser.error("--pi-url must start with http:// or https://.")
    if not math.isfinite(args.resume_after) or args.resume_after < 0:
        parser.error("--resume-after must be zero or a positive number.")
    if not math.isfinite(args.poll_interval) or args.poll_interval <= 0:
        parser.error("--poll-interval must be a positive number.")
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    rclpy.init()
    node = HotspotPauseBridge(
        pi_url=args.pi_url,
        service_name=args.service,
        resume_after=args.resume_after,
        include_existing=args.include_existing,
        poll_interval=args.poll_interval,
    )
    poll_thread = threading.Thread(
        target=node.poll_loop,
        name="pi-events",
        daemon=True,
    )
    poll_thread.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        poll_thread.join(timeout=5.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
