"""Project interface for the Waveshare Thermal USB Camera (B).

The low-level USB/MI48 handling comes from the vendor Pysenxor SDK.  This
package gives the project one small API to import, independent of video
recording and ROS 2.
"""

from .camera import (
    BACKEND_NAME,
    BACKEND_VERSION,
    TESTED_BACKEND_VERSION,
    CameraNotFoundError,
    ThermalCamera,
    ThermalCameraError,
    ThermalFrame,
    list_devices,
)

__version__ = "0.1.0"

__all__ = [
    "BACKEND_NAME",
    "BACKEND_VERSION",
    "TESTED_BACKEND_VERSION",
    "CameraNotFoundError",
    "ThermalCamera",
    "ThermalCameraError",
    "ThermalFrame",
    "list_devices",
    "__version__",
]
