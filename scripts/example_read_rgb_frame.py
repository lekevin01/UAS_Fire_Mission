#!/usr/bin/env python3
"""Read one RGB frame to check the UVC camera driver."""

from rgb_camera import RgbCamera, list_uvc_devices


def main():
    devices = list_uvc_devices()
    print("USB video devices:")
    for device in devices:
        print("  {}  {}".format(device.path, device.name))
    if not devices:
        print("  (none)")

    with RgbCamera() as camera:
        frame = camera.read()
        if frame is None:
            raise SystemExit("No RGB frame received. Try running it again.")

    print("Camera:", camera.info)
    print("Frame shape:", frame.bgr.shape)
    print("Frame index:", frame.frame_index)
    print("Host timestamp (ns):", frame.timestamp_ns)


if __name__ == "__main__":
    main()
