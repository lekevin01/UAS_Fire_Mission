#!/usr/bin/env python3
"""Generic live-preview HTTP server, page, and latest-frame mailboxes.

This module does not know about thermal or RGB hardware.  Camera feed modules
publish JPEG previews into ``LatestValue`` mailboxes and this server exposes:

    /                 browser page (thermal, plus RGB when available)
    /stream           thermal MJPEG
    /snapshot.jpg     one thermal JPEG
    /rgb/stream       RGB MJPEG
    /rgb/snapshot.jpg one RGB JPEG
    /status.json      RGB state used by the page to refresh after failures
    /events           confirmed hotspot events for the laptop pause bridge

The browser is only a consumer: closing it never stops the capture threads.
"""

from __future__ import annotations

import html
import json
import logging
import socket
import threading
import time
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional, Tuple
from urllib.parse import parse_qs, urlsplit

logger = logging.getLogger("live_preview")

DEFAULT_HOST = "0.0.0.0"
DEFAULT_PORT = 8080
DEFAULT_PREVIEW_FPS = 8.0
MAX_PREVIEW_FPS = 15.0

INDEX_HTML_TEMPLATE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>UAS Fire Mission - Live Cameras</title>
<style>
  body { margin: 0; background: #111; color: #ddd;
         font-family: system-ui, sans-serif; text-align: center; }
  main { max-width: 1320px; margin: 0 auto; padding: 1.5rem; }
  h1 { font-size: 1.25rem; font-weight: 600; }
  .cameras { display: grid; justify-content: center; align-items: start;
             grid-template-columns: repeat(auto-fit, minmax(320px, 640px));
             gap: 1rem; }
  .camera h2 { font-size: 1rem; font-weight: 600; margin: 0 0 0.5rem; }
  .camera img { display: block; width: 100%; height: auto;
                border: 1px solid #444; background: #000; }
  .fault { color: #ffb4a8; }
  p { font-size: 0.9rem; color: #aaa; }
  a { color: #8ab4f8; }
</style>
</head>
<body>
<main>
  <h1>UAS Fire Mission &mdash; live cameras</h1>
  <div class="cameras">
    <section class="camera">
      <h2>Thermal</h2>
      <img src="/stream" alt="Live thermal video">
      <p><a href="/snapshot.jpg">thermal snapshot</a></p>
    </section>
    <!--RGB_PANEL-->
  </div>
  <p>MJPEG streams &middot; closing this tab stops the preview, not capture on the Pi.</p>
</main>
<script>
(function () {
  const available = document.body.dataset.rgbAvailable === "true";
  const error = document.body.dataset.rgbError || "";
  async function checkRgb() {
    try {
      const response = await fetch("/status.json", {cache: "no-store"});
      const status = await response.json();
      if (status.rgb_available !== available ||
          (status.rgb_error || "") !== error) {
        window.location.reload();
      }
    } catch (err) {
      /* Keep the current preview if the status check fails. */
    }
  }
  window.setInterval(checkRgb, 1500);
})();
</script>
</body>
</html>
"""

RGB_LIVE_PANEL = """<section class="camera" id="rgb-panel">
      <h2>RGB</h2>
      <img src="/rgb/stream" alt="Live RGB video">
      <p><a href="/rgb/snapshot.jpg">RGB snapshot</a></p>
    </section>"""


def build_index_html(
    rgb_disabled: bool,
    rgb_available: bool,
    rgb_stopped: bool,
    rgb_error: str,
) -> str:
    """Return the browser page for the current RGB camera state."""
    if rgb_disabled:
        panel = ""
    elif rgb_available:
        panel = RGB_LIVE_PANEL
    else:
        if rgb_error:
            state = "stopped" if rgb_stopped else "unavailable"
            message = "RGB camera {}: {}".format(
                state, html.escape(rgb_error)
            )
        else:
            message = "RGB camera starting..."
        panel = (
            '<section class="camera" id="rgb-panel">'
            "<h2>RGB</h2>"
            '<p class="fault">{}</p>'
            "<p>Thermal preview continues.</p>"
            "</section>"
        ).format(message)
    page = INDEX_HTML_TEMPLATE.replace("<!--RGB_PANEL-->", panel)
    return page.replace(
        "<body>",
        '<body data-rgb-available="{}" data-rgb-error="{}">'.format(
            "true" if rgb_available else "false",
            html.escape(rgb_error, quote=True),
        ),
    )


class LatestValue:
    """Thread-safe mailbox that keeps only the newest value.

    Producers never block waiting for consumers.  Each publish increments a
    sequence number, so a consumer can tell fresh data from a timeout or a
    duplicate.
    """

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._sequence = 0
        self._value = None
        self._closed = False

    def publish(self, value) -> int:
        with self._condition:
            self._sequence += 1
            self._value = value
            self._condition.notify_all()
            return self._sequence

    def snapshot(self):
        """Return (sequence, newest value) without waiting."""
        with self._condition:
            return self._sequence, self._value

    def wait_for_newer(self, sequence: int, timeout: float):
        """Wait for a value newer than ``sequence``.

        Returns the current (sequence, value).  The sequence equals ``sequence``
        if the wait timed out or the mailbox was closed.
        """
        with self._condition:
            self._condition.wait_for(
                lambda: self._sequence > sequence or self._closed,
                timeout,
            )
            return self._sequence, self._value

    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._condition.notify_all()

    @property
    def closed(self) -> bool:
        with self._condition:
            return self._closed


class EventLog:
    """Thread-safe ordered log of confirmed events for the pause bridge.

    Event IDs start at 1 and never repeat during this process.  Only the
    newest ``max_events`` entries are kept.
    """

    def __init__(self, max_events: int = 200) -> None:
        self._condition = threading.Condition()
        self._events = []
        self._next_id = 1
        self._max_events = max(1, int(max_events))

    def publish(self, payload: dict) -> int:
        with self._condition:
            event_id = self._next_id
            self._next_id += 1
            event = dict(payload)
            event["id"] = event_id
            self._events.append((event_id, event))
            if len(self._events) > self._max_events:
                del self._events[: -self._max_events]
            self._condition.notify_all()
            return event_id

    def latest_id(self) -> int:
        with self._condition:
            if not self._events:
                return 0
            return self._events[-1][0]

    def since(self, event_id: int) -> list:
        with self._condition:
            return [
                dict(event)
                for stored_id, event in self._events
                if stored_id > event_id
            ]


@dataclass(frozen=True)
class PreviewImage:
    """One rendered JPEG; low_c/high_c are used only for thermal frames."""

    jpeg: bytes
    low_c: float
    high_c: float


@dataclass
class LiveStats:
    """Counters shared by the feeds and server for status and shutdown reports."""

    started_monotonic: float = field(default_factory=time.monotonic)
    capture_started_monotonic: float = 0.0
    capture_last_monotonic: float = 0.0
    capture_frames: int = 0
    capture_skipped: int = 0
    preview_frames: int = 0
    preview_errors: int = 0
    detect_ticks: int = 0
    detect_frames: int = 0
    hotspot_events: int = 0
    rgb_started_monotonic: float = 0.0
    rgb_last_monotonic: float = 0.0
    rgb_frames: int = 0
    rgb_skipped: int = 0
    rgb_preview_frames: int = 0
    rgb_preview_errors: int = 0
    rgb_disabled: bool = False
    rgb_available: bool = False
    rgb_stopped: bool = False
    rgb_error: str = ""


class LiveHTTPRequestHandler(BaseHTTPRequestHandler):
    """Serve the preview page, MJPEG streams, snapshots, and RGB status."""

    def setup(self) -> None:
        super().setup()
        # Clean up a dead or stalled browser instead of keeping its thread.
        self.request.settimeout(10.0)

    def log_message(self, message_format, *args) -> None:
        logger.debug(
            "HTTP %s: %s",
            self.client_address[0],
            message_format % args,
        )

    def do_GET(self) -> None:
        path = urlsplit(self.path).path
        try:
            if path in ("/", "/index.html"):
                self._send_index()
            elif path == "/stream":
                self._stream_mjpeg(self.server.preview, "Thermal")
            elif path == "/snapshot.jpg":
                self._send_snapshot(self.server.preview, "thermal")
            elif path == "/status.json":
                self._send_status()
            elif path == "/events":
                self._send_events()
            elif path in ("/rgb/stream", "/rgb/snapshot.jpg"):
                stats = self.server.stats
                if stats.rgb_disabled:
                    self.send_error(404, "RGB camera is disabled.")
                elif (
                    self.server.rgb_preview is None
                    or not stats.rgb_available
                ):
                    self.send_error(503, "RGB camera is not running.")
                elif path == "/rgb/stream":
                    self._stream_mjpeg(self.server.rgb_preview, "RGB")
                else:
                    self._send_snapshot(self.server.rgb_preview, "RGB")
            else:
                self.send_error(404, "Not found")
        except (BrokenPipeError, ConnectionResetError):
            logger.debug("Client disconnected while reading %s.", path)
        except OSError as error:
            logger.debug("HTTP error for %s: %s", path, error)

    def _send_index(self) -> None:
        stats = self.server.stats
        body = build_index_html(
            rgb_disabled=stats.rgb_disabled,
            rgb_available=stats.rgb_available,
            rgb_stopped=stats.rgb_stopped,
            rgb_error=stats.rgb_error,
        ).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_status(self) -> None:
        stats = self.server.stats
        body = json.dumps(
            {
                "rgb_disabled": stats.rgb_disabled,
                "rgb_available": stats.rgb_available,
                "rgb_stopped": stats.rgb_stopped,
                "rgb_error": stats.rgb_error,
            }
        ).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_events(self) -> None:
        query = parse_qs(urlsplit(self.path).query)
        raw_since = query.get("since", ["0"])[0]
        try:
            since = int(raw_since)
        except ValueError:
            self.send_error(400, "since must be an integer.")
            return
        events = self.server.events.since(since)
        body = json.dumps(
            {
                "latest_id": self.server.events.latest_id(),
                "events": events,
            }
        ).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_snapshot(self, preview: LatestValue, label: str) -> None:
        _, image = preview.wait_for_newer(0, timeout=5.0)
        if image is None:
            self.send_error(
                503, "No {} frame available yet.".format(label)
            )
            return
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(image.jpeg)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(image.jpeg)

    def _stream_mjpeg(self, preview: LatestValue, label: str) -> None:
        stop_event = self.server.stop_event
        client = self.client_address[0]
        logger.info("%s preview client connected: %s", label, client)
        self.send_response(200)
        self.send_header(
            "Content-Type", "multipart/x-mixed-replace; boundary=frame"
        )
        self.send_header(
            "Cache-Control", "no-store, no-cache, must-revalidate"
        )
        self.send_header("Pragma", "no-cache")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True

        last_sequence = 0
        try:
            while not stop_event.is_set():
                sequence, image = preview.wait_for_newer(
                    last_sequence, timeout=1.0
                )
                if image is None or sequence == last_sequence:
                    if preview.closed:
                        break
                    continue
                last_sequence = sequence
                self.wfile.write(
                    b"--frame\r\nContent-Type: image/jpeg\r\n"
                    b"Content-Length: "
                    + str(len(image.jpeg)).encode("ascii")
                    + b"\r\n\r\n"
                )
                self.wfile.write(image.jpeg)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
        finally:
            logger.info("%s preview client disconnected: %s", label, client)


class LiveHTTPServer(ThreadingHTTPServer):
    """HTTP server carrying the preview mailboxes and shared state."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        address: Tuple[str, int],
        preview: LatestValue,
        stop_event: threading.Event,
        stats: LiveStats,
        rgb_preview: Optional[LatestValue] = None,
        events: Optional[EventLog] = None,
    ) -> None:
        super().__init__(address, LiveHTTPRequestHandler)
        self.preview = preview
        self.rgb_preview = rgb_preview
        self.stop_event = stop_event
        self.stats = stats
        self.events = events if events is not None else EventLog()


def _guess_lan_ip() -> Optional[str]:
    """Best-effort Pi address for the URL printed to the operator."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect(("8.8.8.8", 80))
            return sock.getsockname()[0]
    except OSError:
        try:
            return socket.gethostbyname(socket.gethostname())
        except OSError:
            return None


def advertised_url(host: str, port: int) -> str:
    """Return the URL to open from the laptop."""
    if host in ("0.0.0.0", ""):
        shown = _guess_lan_ip() or "<pi-address>"
    else:
        shown = host
    return "http://{}:{}/".format(shown, port)
