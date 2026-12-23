#!/usr/bin/env python3
"""Tests for live preview state, RGB fallback, and HTTP routes.

These tests use fake preview buffers, not camera hardware.
"""

import json
import socket
import threading
import time
import unittest
import urllib.error
import urllib.request
from types import SimpleNamespace
from unittest import mock

import numpy as np

import camera_live
from live_preview import (
    EventLog,
    LatestValue,
    LiveHTTPServer,
    LiveStats,
    PreviewImage,
    build_index_html,
)
from rgb_camera import RgbCameraError
from rgb_feed import capture_loop as rgb_capture_loop


class LatestValueTests(unittest.TestCase):
    def test_latest_mailbox(self):
        mailbox = LatestValue()
        self.assertEqual(mailbox.snapshot(), (0, None))
        self.assertEqual(mailbox.publish("first"), 1)
        self.assertEqual(mailbox.publish("second"), 2)
        self.assertEqual(mailbox.snapshot(), (2, "second"))
        self.assertEqual(mailbox.wait_for_newer(1, timeout=0.01), (2, "second"))
        self.assertEqual(mailbox.wait_for_newer(2, timeout=0.01), (2, "second"))
        mailbox.close()
        self.assertTrue(mailbox.closed)
        self.assertEqual(mailbox.wait_for_newer(2, timeout=0.01), (2, "second"))


class EventLogTests(unittest.TestCase):
    def test_event_ids_and_since(self):
        events = EventLog(max_events=2)
        self.assertEqual(events.latest_id(), 0)
        self.assertEqual(events.publish({"a": 1}), 1)
        self.assertEqual(events.publish({"a": 2}), 2)
        self.assertEqual(events.publish({"a": 3}), 3)
        self.assertEqual(events.latest_id(), 3)
        self.assertEqual(
            [event["id"] for event in events.since(0)], [2, 3]
        )
        self.assertEqual(
            [event["id"] for event in events.since(2)], [3]
        )
        self.assertEqual(events.since(3), [])


class IndexHtmlTests(unittest.TestCase):
    def test_rgb_states(self):
        disabled = build_index_html(True, False, False, "")
        self.assertNotIn("/rgb/stream", disabled)
        self.assertIn('data-rgb-available="false"', disabled)

        available = build_index_html(False, True, False, "")
        self.assertIn('src="/rgb/stream"', available)
        self.assertIn('data-rgb-available="true"', available)

        unavailable = build_index_html(False, False, False, "boom <x>")
        self.assertIn("RGB camera unavailable: boom &lt;x&gt;", unavailable)
        self.assertNotIn('src="/rgb/stream"', unavailable)

        stopped = build_index_html(False, False, True, "read failed")
        self.assertIn("RGB camera stopped: read failed", stopped)
        self.assertNotIn('src="/rgb/stream"', stopped)


class LiveHttpTests(unittest.TestCase):
    def start_server(self, stats, rgb_preview=None):
        thermal = LatestValue()
        thermal.publish(PreviewImage(b"thermal-jpeg", 20.0, 40.0))
        rgb = rgb_preview
        if rgb is None and not stats.rgb_disabled:
            rgb = LatestValue()
            rgb.publish(PreviewImage(b"rgb-jpeg", 0.0, 0.0))
        stop_event = threading.Event()
        server = LiveHTTPServer(
            ("127.0.0.1", 0),
            thermal,
            stop_event,
            stats,
            rgb_preview=rgb,
        )
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        return thermal, rgb, stop_event, server, thread

    def stop_server(self, thermal, rgb, stop_event, server, thread):
        stop_event.set()
        thermal.close()
        if rgb is not None:
            rgb.close()
        server.shutdown()
        thread.join(timeout=2.0)
        server.server_close()

    def get(self, server, path):
        port = server.server_address[1]
        with urllib.request.urlopen(
            "http://127.0.0.1:{}{}".format(port, path), timeout=5.0
        ) as response:
            return response.status, response.read()

    def test_page_status_and_snapshots(self):
        stats = LiveStats(rgb_available=True)
        resources = self.start_server(stats)
        try:
            _, _, _, server, _ = resources
            status, body = self.get(server, "/status.json")
            self.assertEqual(status, 200)
            payload = json.loads(body)
            self.assertTrue(payload["rgb_available"])
            self.assertFalse(payload["rgb_disabled"])
            self.assertFalse(payload["rgb_stopped"])
            self.assertEqual(payload["rgb_error"], "")

            _, page = self.get(server, "/")
            self.assertIn(b'src="/rgb/stream"', page)
            self.assertIn(b'data-rgb-available="true"', page)

            _, thermal = self.get(server, "/snapshot.jpg")
            self.assertEqual(thermal, b"thermal-jpeg")
            _, rgb = self.get(server, "/rgb/snapshot.jpg")
            self.assertEqual(rgb, b"rgb-jpeg")
        finally:
            self.stop_server(*resources)

    def test_rgb_failure_returns_503_and_updates_page(self):
        stats = LiveStats(rgb_available=True)
        resources = self.start_server(stats)
        try:
            thermal, rgb, _, server, _ = resources
            stats.rgb_available = False
            stats.rgb_stopped = True
            stats.rgb_error = "fake failure"
            rgb.close()

            _, body = self.get(server, "/status.json")
            payload = json.loads(body)
            self.assertFalse(payload["rgb_available"])
            self.assertTrue(payload["rgb_stopped"])
            self.assertEqual(payload["rgb_error"], "fake failure")

            with self.assertRaises(urllib.error.HTTPError) as caught:
                self.get(server, "/rgb/snapshot.jpg")
            self.assertEqual(caught.exception.code, 503)
            caught.exception.close()

            _, page = self.get(server, "/")
            self.assertIn(b"RGB camera stopped: fake failure", page)
            self.assertNotIn(b'src="/rgb/stream"', page)

            _, snapshot = self.get(server, "/snapshot.jpg")
            self.assertEqual(snapshot, b"thermal-jpeg")
        finally:
            self.stop_server(*resources)

    def test_disabled_rgb_routes_return_404(self):
        stats = LiveStats(rgb_disabled=True)
        resources = self.start_server(stats)
        try:
            _, _, _, server, _ = resources
            _, page = self.get(server, "/")
            self.assertNotIn(b"/rgb/stream", page)
            for path in ("/rgb/stream", "/rgb/snapshot.jpg"):
                with self.assertRaises(urllib.error.HTTPError) as caught:
                    self.get(server, path)
                self.assertEqual(caught.exception.code, 404)
                caught.exception.close()
        finally:
            self.stop_server(*resources)

    def test_events_endpoint(self):
        stats = LiveStats(rgb_disabled=True)
        resources = self.start_server(stats)
        try:
            _, _, _, server, _ = resources
            first = server.events.publish(
                {"peak_temperature_c": 70.0, "area_px": 5}
            )
            second = server.events.publish(
                {"peak_temperature_c": 80.0, "area_px": 9}
            )
            self.assertNotEqual(first, second)

            _, body = self.get(server, "/events")
            payload = json.loads(body)
            self.assertEqual(payload["latest_id"], second)
            self.assertEqual(
                [event["id"] for event in payload["events"]],
                [first, second],
            )

            _, body = self.get(
                server, "/events?since={}".format(first)
            )
            payload = json.loads(body)
            self.assertEqual(
                [event["id"] for event in payload["events"]], [second]
            )

            with self.assertRaises(urllib.error.HTTPError) as caught:
                self.get(server, "/events?since=bad")
            self.assertEqual(caught.exception.code, 400)
            caught.exception.close()
        finally:
            self.stop_server(*resources)


class FailingRgbCamera:
    def __init__(self):
        self.closed = False

    def read(self):
        raise RuntimeError("boom")

    def close(self):
        self.closed = True


class RgbCaptureStateTests(unittest.TestCase):
    def test_rgb_capture_failure_marks_stopped(self):
        camera = FailingRgbCamera()
        frames = LatestValue()
        stats = LiveStats(rgb_available=True)
        rgb_capture_loop(
            camera, frames, stats, threading.Event()
        )
        self.assertFalse(stats.rgb_available)
        self.assertTrue(stats.rgb_stopped)
        self.assertEqual(stats.rgb_error, "boom")
        self.assertTrue(frames.closed)
        self.assertTrue(camera.closed)


class FakeThermalCamera:
    def __init__(self, **kwargs):
        self.port = "/dev/fake-thermal"
        self.width = 80
        self.height = 62
        self.requested_fps = 15.0
        self.fps = 15.0
        self.info = {}
        self.settings = {}
        self.closed = False

    def open(self):
        return self

    def start(self):
        return self

    def read(self):
        time.sleep(0.01)
        return SimpleNamespace(
            temperature_c=np.full((62, 80), 20.0, dtype=np.float32),
            timestamp_ns=time.time_ns(),
        )

    def close(self):
        self.closed = True


class SlowFailingRgbCamera:
    started = threading.Event()
    finished = threading.Event()

    def __init__(self, **kwargs):
        self.closed = False

    def open(self):
        self.started.set()
        time.sleep(1.5)
        self.finished.set()
        raise RgbCameraError("slow fake RGB failure")

    def close(self):
        self.closed = True


def _free_ipv4_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


class SlowRgbStartupTests(unittest.TestCase):
    def test_thermal_http_works_while_rgb_open_is_slow(self):
        port = _free_ipv4_port()
        SlowFailingRgbCamera.started.clear()
        SlowFailingRgbCamera.finished.clear()
        args = camera_live.parse_args(
            [
                "--host",
                "127.0.0.1",
                "--port",
                str(port),
                "--seconds",
                "0.5",
            ]
        )
        result = {}
        errors = []

        def target():
            try:
                result["rc"] = camera_live.run(args)
            except BaseException as error:
                errors.append(error)

        with mock.patch.object(
            camera_live, "ThermalCamera", FakeThermalCamera
        ), mock.patch.object(
            camera_live, "RgbCamera", SlowFailingRgbCamera
        ):
            thread = threading.Thread(target=target, daemon=True)
            thread.start()
            self.assertTrue(SlowFailingRgbCamera.started.wait(2.0))
            try:
                with urllib.request.urlopen(
                    "http://127.0.0.1:{}/snapshot.jpg".format(port),
                    timeout=5.0,
                ) as response:
                    self.assertEqual(response.status, 200)
                    self.assertTrue(response.read().startswith(b"\xff\xd8"))
                self.assertFalse(SlowFailingRgbCamera.finished.is_set())
            finally:
                thread.join(timeout=8.0)

        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(result.get("rc"), 0)


if __name__ == "__main__":
    unittest.main()
