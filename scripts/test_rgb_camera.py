#!/usr/bin/env python3
"""Unit tests for the UVC RGB camera driver (no camera hardware required)."""

import tempfile
import unittest
from pathlib import Path
from unittest import mock

import cv2
import numpy as np

import rgb_camera
from rgb_camera import (
    RgbCamera,
    RgbCameraNotFoundError,
    VideoDevice,
    _preferred_device_order,
    _v4l2_index,
    list_uvc_devices,
)


class RgbCameraTests(unittest.TestCase):
    def test_v4l2_path_is_converted_to_index(self):
        self.assertEqual(_v4l2_index("/dev/video0"), 0)
        self.assertEqual(_v4l2_index("/dev/video12"), 12)
        self.assertEqual(_v4l2_index(3), 3)
        self.assertEqual(_v4l2_index("0"), 0)
        self.assertEqual(_v4l2_index("12"), 12)
        self.assertIsNone(_v4l2_index("/tmp/test.avi"))

    def test_list_uvc_devices_ignores_platform_nodes(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary) / "video4linux"
            platform = Path(temporary) / "devices" / "platform" / "pisp"
            usb = Path(temporary) / "devices" / "usb2" / "2-1" / "2-1:1.0"
            platform.mkdir(parents=True)
            usb.mkdir(parents=True)
            for name, target, label in (
                ("video0", platform, "pispbe-input"),
                ("video1", usb, "WX-2MK10: WX-2MK10"),
                ("video2", usb, "WX-2MK10: WX-2MK10"),
            ):
                entry = root / name
                entry.mkdir(parents=True)
                (entry / "device").symlink_to(target)
                (entry / "name").write_text(label)

            devices = list_uvc_devices(root)

        self.assertEqual(
            [device.path for device in devices],
            ["/dev/video1", "/dev/video2"],
        )
        self.assertEqual(devices[0].name, "WX-2MK10: WX-2MK10")

    def test_preferred_device_order(self):
        other = VideoDevice("/dev/video0", "USB Camera", "")
        target = VideoDevice("/dev/video5", "WX-2MK10: WX-2MK10", "")
        devices = [other, target]
        devices.sort(key=_preferred_device_order)
        self.assertEqual([device.path for device in devices],
                         ["/dev/video5", "/dev/video0"])

    def test_missing_uvc_device_raises(self):
        with mock.patch.object(rgb_camera, "list_uvc_devices", return_value=[]):
            with self.assertRaises(RgbCameraNotFoundError):
                RgbCamera().open()

    def test_reads_frame_from_image_file(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "frame.png"
            image = np.zeros((48, 64, 3), dtype=np.uint8)
            image[:, :, 2] = 200  # red channel in BGR
            self.assertTrue(cv2.imwrite(str(path), image))

            camera = RgbCamera(
                device=str(path),
                width=64,
                height=48,
                fps=1.0,
            )
            camera.open()
            try:
                frame = camera.read()
                self.assertIsNotNone(frame)
                self.assertEqual(frame.bgr.shape, (48, 64, 3))
                self.assertEqual(frame.bgr.dtype, np.uint8)
                self.assertEqual(frame.frame_index, 0)
                self.assertGreater(frame.timestamp_ns, 0)
                self.assertEqual(camera.width, 64)
                self.assertEqual(camera.height, 48)
            finally:
                camera.close()
            self.assertFalse(camera.is_open)


if __name__ == "__main__":
    unittest.main()
