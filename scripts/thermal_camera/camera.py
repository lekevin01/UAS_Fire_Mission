"""Driver for the Waveshare Thermal USB Camera (B) / MI48.

The vendor SenXor SDK (Pysenxor) owns the USB protocol and register details.
This module adds the project-facing part:

    camera = ThermalCamera()     # choose the USB device and configure it
    camera.open()                # or use ``with ThermalCamera() as camera:``
    camera.start()
    frame = camera.read()        # ThermalFrame or None for a bad frame
    camera.close()

It deliberately has no OpenCV, video or ROS import, so a ROS 2 node only needs
the camera driver and the vendor SDK.
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from typing import List, Optional

import numpy as np
from serial import Serial
from serial.tools import list_ports

try:
    from senxor.interfaces import MI_PIDs, MI_VID, USB_Interface
    from senxor.mi48 import FPA_SHAPE, MI48, SENXOR_NAME
except ImportError as error:
    raise ImportError(
        "The vendor Pysenxor backend is not installed. On the Pi, activate the "
        "camera Python environment first: source ~/thermal-venv/bin/activate"
    ) from error

try:
    from importlib.metadata import version as _package_version

    BACKEND_VERSION = _package_version("pysenxor")
except Exception:
    BACKEND_VERSION = "unknown"

logger = logging.getLogger("thermal_camera")

BACKEND_NAME = "Pysenxor"
TESTED_BACKEND_VERSION = "1.4.1"
DEFAULT_FPS = 15.0


class ThermalCameraError(RuntimeError):
    """Base exception for this driver."""


class CameraNotFoundError(ThermalCameraError):
    """No compatible USB camera is connected."""


class _SerialPort(Serial):
    """Serial port that fails instead of hanging if the camera disappears."""

    def read(self, size=1):
        data = super().read(size)
        if len(data) != size:
            raise TimeoutError(
                "The thermal camera stopped responding on its USB serial port."
            )
        return data


@dataclass(frozen=True)
class ThermalFrame:
    """One complete radiometric frame in degrees Celsius."""

    temperature_c: np.ndarray
    timestamp_ns: int
    frame_counter: int = -1
    device_timestamp: int = -1
    sensor_temperature_c: float = float("nan")


def list_devices() -> List[str]:
    """Return the serial devices that look like a supported thermal camera."""
    return [
        port.device
        for port in list_ports.comports()
        if port.vid == MI_VID and port.pid in MI_PIDs
    ]


def _register_camera_types() -> None:
    """Fill gaps in the vendor's camera-type table.

    Pysenxor 1.4.1 only maps camera types 0-4.  The MI48x3 datasheet lists
    type 5 as MI0801M0GK1 (80x62); the project camera reports type 5.
    The dictionaries must be updated before MI48 reads the camera type.
    """
    SENXOR_NAME.setdefault(5, "MI0801M0GK1")
    FPA_SHAPE.setdefault(5, (80, 62))


class ThermalCamera:
    """Open, configure and read the USB thermal camera.

    Parameters
    ----------
    port:
        Serial device such as ``/dev/ttyACM0``.  ``None`` auto-detects it.
    fps:
        Requested frame rate.  The MI48 quantises this to its available
        frame-rate divisors; ``self.fps`` is updated after configuration.
    use_filter:
        Enable the camera-side temporal filter used by the official example
        (filter 1 at strength 85).  Set ``False`` for unfiltered frames.
    timeout:
        Serial read/write timeout in seconds.
    """

    def __init__(
        self,
        port: Optional[str] = None,
        fps: float = DEFAULT_FPS,
        use_filter: bool = True,
        timeout: float = 3.0,
    ):
        self.port = port
        self.requested_fps = float(fps)
        self.fps = float(fps)
        self.use_filter = bool(use_filter)
        self.timeout = float(timeout)
        self.info = {}
        self.settings = {}
        self.width = 0
        self.height = 0
        self._serial = None
        self._mi48 = None
        self._streaming = False

    @property
    def is_open(self) -> bool:
        return self._mi48 is not None

    @property
    def is_streaming(self) -> bool:
        return self._streaming

    def open(self) -> "ThermalCamera":
        """Open the camera, read its information, and apply its settings."""
        if self._mi48 is not None:
            return self

        device = self.port or self._find_device()
        serial_port = _SerialPort(
            device, timeout=self.timeout, write_timeout=self.timeout
        )
        try:
            usb = USB_Interface(serial_port)
            _register_camera_types()
            camera = MI48([usb, usb], read_raw=False)
        except Exception:
            serial_port.close()
            raise

        self.port = device
        self._serial = serial_port
        self._mi48 = camera
        try:
            self.width, self.height = (int(value) for value in camera.fpa_shape)
            self.info = dict(camera.camera_info)
            self._configure()
            self.info["Current FPS"] = self.fps
        except Exception:
            self.close()
            raise

        logger.info(
            "Camera opened on %s (%s %s, %dx%d, %.2f FPS)",
            device,
            BACKEND_NAME,
            BACKEND_VERSION,
            self.width,
            self.height,
            self.fps,
        )
        return self

    def _find_device(self) -> str:
        devices = list_devices()
        if not devices:
            raise CameraNotFoundError(
                "No Waveshare/SenXor USB camera found. Check the USB cable "
                "and the serial permissions."
            )
        if len(devices) > 1:
            raise CameraNotFoundError(
                "More than one compatible camera was found ({}). Use "
                "ThermalCamera(port=...).".format(", ".join(devices))
            )
        return devices[0]

    def _configure(self) -> None:
        """Apply the official stream_usb.py camera settings."""
        camera = self._mi48
        camera.set_fps(self.requested_fps)
        camera.disable_filter(f1=True, f2=True, f3=True)
        if self.use_filter:
            camera.set_filter_1(85)
            camera.enable_filter(f1=True, f2=False, f3=False, f3_ks_5=False)
        camera.set_offset_corr(0.0)
        camera.set_sens_factor(100)
        camera.get_sens_factor()
        emissivity = None
        try:
            emissivity = camera.get_emissivity()
        except Exception:
            pass

        self.fps = float(camera.get_fps())
        self.settings = {
            "filters": {"f1": self.use_filter, "f2": False, "f3": False},
            "filter_1": 85 if self.use_filter else None,
            "offset_correction_K": 0.0,
            "sens_factor_percent": 100,
            "emissivity_percent": emissivity,
        }

    def start(self) -> "ThermalCamera":
        """Start continuous frame capture."""
        if self._mi48 is None:
            raise ThermalCameraError("Call open() before start().")
        if not self._streaming:
            self._mi48.start(stream=True, with_header=True)
            self._streaming = True
        return self

    def read(self) -> Optional[ThermalFrame]:
        """Read one frame.

        Returns ``None`` if the camera returned an incomplete frame or a frame
        that failed its CRC check; just call ``read()`` again.  Serial and
        camera-communication errors are raised.
        """
        if self._mi48 is None or not self._streaming:
            raise ThermalCameraError("Call open() and start() before read().")

        data, header = self._mi48.read()
        if data is None or data.size != self.width * self.height:
            return None
        if self._mi48.crc_error:
            return None

        timestamp_ns = time.time_ns()
        # The vendor's data_to_frame(data, (width, height)) is the same as
        # reshaping to (height, width) in C order.  Do it here so the driver
        # does not need the vendor's OpenCV-dependent utility module.
        temperature_c = (
            np.asarray(data).reshape(self.height, self.width).copy()
        )
        if header is None:
            return ThermalFrame(temperature_c, timestamp_ns)
        return ThermalFrame(
            temperature_c,
            timestamp_ns,
            int(header.get("frame_counter", -1)),
            int(header.get("timestamp", -1)),
            float(header.get("senxor_temperature", float("nan"))),
        )

    def stop(self) -> None:
        """Stop streaming but leave the camera open for another start()."""
        if self._mi48 is None:
            return
        try:
            if self._streaming:
                self._mi48.stop_capture()
        finally:
            self._streaming = False

    def close(self) -> None:
        """Stop streaming and close the USB serial device."""
        camera = self._mi48
        self._streaming = False
        self._mi48 = None
        if camera is not None:
            try:
                camera.stop()
            except Exception as error:
                logger.debug("Could not close the camera cleanly: %s", error)
        serial_port = self._serial
        self._serial = None
        if serial_port is not None:
            try:
                serial_port.close()
            except Exception:
                pass

    def __enter__(self) -> "ThermalCamera":
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
