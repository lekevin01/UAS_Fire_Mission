#!/usr/bin/env python3
"""Driver for UVC RGB cameras such as the Waveshare OS02K10 USB Camera (A).

The camera is a standard USB Video Class (UVC) device, so OpenCV's V4L2
backend handles it; no vendor SDK is needed.  On the Pi, auto-detection ignores
the built-in PiSP video nodes and selects USB-attached video devices.

    from rgb_camera import RgbCamera

    with RgbCamera() as camera:
        frame = camera.read()       # RgbFrame with .bgr and .timestamp_ns

Use ``RgbCamera(device="/dev/video0")`` if auto-detection is ambiguous.
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Union

import cv2
import numpy as np

logger = logging.getLogger("rgb_camera")

DEFAULT_WIDTH = 1280
DEFAULT_HEIGHT = 720
DEFAULT_FPS = 30.0
DEFAULT_FOURCC = "MJPG"
SYSFS_VIDEO_ROOT = Path("/sys/class/video4linux")


class RgbCameraError(RuntimeError):
    """Base exception for the RGB camera driver."""


class RgbCameraNotFoundError(RgbCameraError):
    """No usable UVC RGB camera was found."""


@dataclass(frozen=True)
class RgbFrame:
    """One decoded RGB frame in OpenCV BGR order."""

    bgr: np.ndarray
    timestamp_ns: int
    frame_index: int = -1
    device: str = ""


@dataclass(frozen=True)
class VideoDevice:
    """A UVC video node found under sysfs."""

    path: str
    name: str
    resolved_device: str


def _video_number(path: str) -> int:
    name = Path(path).name
    if name.startswith("video") and name[5:].isdigit():
        return int(name[5:])
    return 0


def list_uvc_devices(root: Path = SYSFS_VIDEO_ROOT) -> List[VideoDevice]:
    """List video nodes that belong to USB devices (UVC), not Pi ISP nodes."""
    root = Path(root)
    if not root.is_dir():
        return []

    devices: List[VideoDevice] = []
    for entry in root.glob("video*"):
        if not entry.name[5:].isdigit():
            continue
        try:
            resolved = (entry / "device").resolve(strict=True)
        except OSError:
            continue
        if not any(part.startswith("usb") for part in resolved.parts):
            continue
        try:
            name = (entry / "name").read_text(encoding="utf-8").strip()
        except OSError:
            name = ""
        devices.append(
            VideoDevice(
                path="/dev/{}".format(entry.name),
                name=name,
                resolved_device=str(resolved),
            )
        )
    devices.sort(key=lambda device: _video_number(device.path))
    return devices


def _preferred_device_order(device: VideoDevice) -> tuple:
    """Prefer an OS02K10/WX-2MK10 or generic USB camera over other UVC nodes."""
    name = device.name.lower()
    if any(token in name for token in ("os02k10", "wx-2mk10")):
        priority = 0
    elif any(token in name for token in ("usb camera", "uvc")):
        priority = 1
    else:
        priority = 2
    return (priority, _video_number(device.path))


def _fourcc_text(value) -> str:
    try:
        code = int(value)
    except (TypeError, ValueError):
        return "?"
    text = "".join(chr((code >> (8 * i)) & 0xFF) for i in range(4))
    return text if all(32 <= ord(char) < 127 for char in text) else "?"


def _v4l2_index(device) -> Optional[int]:
    """Return the V4L2 index for /dev/videoN; V4L2 rejects paths by name."""
    if isinstance(device, int):
        return device
    text = str(device)
    prefix = "/dev/video"
    if text.startswith(prefix) and text[len(prefix) :].isdigit():
        return int(text[len(prefix) :])
    if text.isdigit():
        return int(text)
    return None


class RgbCamera:
    """Open and read one UVC RGB camera.

    Parameters
    ----------
    device:
        ``/dev/video0``, a V4L2 index, or ``None`` to auto-detect a UVC camera.
        A video file path is also accepted, which is useful for offline tests.
    width, height, fps:
        Requested capture mode.  The actual frame size is read back after opening.
    fourcc:
        Pixel format requested from V4L2; MJPG is required for 720p/1080p at
        30 FPS on USB 2.0 cameras such as the OS02K10.
    backend:
        Optional OpenCV backend override (normally V4L2 on Linux).
    """

    def __init__(
        self,
        device: Optional[Union[str, int]] = None,
        width: int = DEFAULT_WIDTH,
        height: int = DEFAULT_HEIGHT,
        fps: float = DEFAULT_FPS,
        fourcc: str = DEFAULT_FOURCC,
        backend: Optional[int] = None,
    ):
        self.requested_device = device
        self.device = device
        self.requested_width = int(width)
        self.requested_height = int(height)
        self.requested_fps = float(fps)
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self.fourcc = fourcc
        self.backend = backend
        self.info = {}
        self._capture = None
        self._pending_bgr: Optional[np.ndarray] = None
        self._frame_index = -1

    @property
    def is_open(self) -> bool:
        return self._capture is not None

    def open(self) -> "RgbCamera":
        if self._capture is not None:
            return self

        if self.device is not None:
            candidates = [self.device]
        else:
            found = list_uvc_devices()
            if not found:
                raise RgbCameraNotFoundError(
                    "No UVC RGB camera found. Check the USB cable and that "
                    "your user is in the 'video' group (run 'newgrp video' "
                    "or reconnect after adding the group)."
                )
            found.sort(key=_preferred_device_order)
            candidates = [item.path for item in found]

        errors = []
        for candidate in candidates:
            try:
                self._open_candidate(candidate)
                return self
            except RgbCameraError as error:
                errors.append(str(error))
                self._release()

        if self.device is not None:
            raise RgbCameraError(
                "Could not open RGB camera {}: {}. Check the USB cable and "
                "that your user is in the 'video' group (run 'newgrp video' "
                "or reconnect after adding the group).".format(
                    self.device, "; ".join(errors)
                )
            )
        raise RgbCameraNotFoundError(
            "Found UVC device(s) {}, but none could be opened: {}. Check "
            "that your user is in the 'video' group (run 'newgrp video' "
            "or reconnect after adding the group).".format(
                ", ".join(str(item) for item in candidates),
                "; ".join(errors),
            )
        )

    def _open_candidate(self, candidate) -> None:
        v4l2_index = _v4l2_index(candidate)
        if self.backend is not None:
            backend = self.backend
        elif v4l2_index is not None:
            backend = cv2.CAP_V4L2
        else:
            backend = cv2.CAP_ANY
        source = v4l2_index if v4l2_index is not None else candidate

        capture = cv2.VideoCapture(source, backend)
        if not capture.isOpened():
            capture.release()
            raise RgbCameraError(
                "OpenCV could not open {} with backend {}.".format(
                    candidate, backend
                )
            )

        try:
            capture.set(
                cv2.CAP_PROP_FOURCC,
                cv2.VideoWriter_fourcc(*self.fourcc),
            )
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.requested_width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.requested_height)
            capture.set(cv2.CAP_PROP_FPS, self.requested_fps)
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)

            # UVC cameras can need a few reads after configuration; this also
            # rejects metadata nodes that open but never return an image.
            first_frame = None
            for _ in range(10):
                ok, image = capture.read()
                if ok and image is not None:
                    first_frame = image
                    break
            if first_frame is None:
                raise RgbCameraError(
                    "{} opened but returned no frame.".format(candidate)
                )
        except cv2.error as error:
            capture.release()
            raise RgbCameraError(
                "OpenCV error while opening {}: {}".format(candidate, error)
            ) from error
        except RgbCameraError:
            capture.release()
            raise

        self._capture = capture
        self.device = candidate
        self._pending_bgr = first_frame
        self.height, self.width = first_frame.shape[:2]
        self.fps = self.requested_fps

        reported_fps = float(capture.get(cv2.CAP_PROP_FPS))
        actual_fourcc = _fourcc_text(capture.get(cv2.CAP_PROP_FOURCC))
        name = self._device_name(candidate)
        self.info = {
            "device": str(candidate),
            "name": name,
            "width": self.width,
            "height": self.height,
            "fourcc": actual_fourcc,
            "requested": {
                "width": self.requested_width,
                "height": self.requested_height,
                "fps": self.requested_fps,
                "fourcc": self.fourcc,
            },
            "driver_reported_fps": reported_fps,
            "backend": backend,
        }
        logger.info(
            "RGB camera opened on %s (%s, %dx%d, %s, requested %.2f fps)",
            candidate,
            name or "unknown",
            self.width,
            self.height,
            actual_fourcc,
            self.requested_fps,
        )
        if (self.width, self.height) != (
            self.requested_width,
            self.requested_height,
        ):
            logger.warning(
                "RGB camera size is %dx%d; requested %dx%d.",
                self.width,
                self.height,
                self.requested_width,
                self.requested_height,
            )
        if v4l2_index is not None and actual_fourcc != self.fourcc:
            logger.warning(
                "RGB camera delivered %s; requested %s. Frame rate may be "
                "lower or USB bandwidth higher than expected.",
                actual_fourcc,
                self.fourcc,
            )

    def _device_name(self, candidate) -> str:
        lookup = str(candidate)
        if lookup.isdigit():
            lookup = "/dev/video{}".format(lookup)
        for device in list_uvc_devices():
            if device.path == lookup:
                return device.name
        return ""

    def read(self) -> Optional[RgbFrame]:
        """Read one BGR frame, or ``None`` if the camera returned no frame."""
        if self._capture is None:
            raise RgbCameraError("Call open() before read().")

        if self._pending_bgr is not None:
            bgr = self._pending_bgr
            self._pending_bgr = None
        else:
            ok, bgr = self._capture.read()
            if not ok or bgr is None:
                return None

        self._frame_index += 1
        return RgbFrame(
            bgr=bgr,
            timestamp_ns=time.time_ns(),
            frame_index=self._frame_index,
            device=str(self.device),
        )

    def close(self) -> None:
        self._release()

    def _release(self) -> None:
        capture = self._capture
        self._capture = None
        self._pending_bgr = None
        if capture is not None:
            try:
                capture.release()
            except Exception:
                pass

    def __enter__(self) -> "RgbCamera":
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
