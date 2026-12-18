#!/usr/bin/env python3
"""Read one radiometric frame to check the thermal camera driver."""

from thermal_camera import ThermalCamera


def main():
    with ThermalCamera() as camera:
        camera.start()
        frame = camera.read()
        if frame is None:
            raise SystemExit("No complete frame received. Run it again.")

    print("Camera:", camera.info)
    print("Frame shape:", frame.temperature_c.shape)
    print("Minimum temperature (C):", float(frame.temperature_c.min()))
    print("Maximum temperature (C):", float(frame.temperature_c.max()))
    print("Host timestamp (ns):", frame.timestamp_ns)
    print("Camera frame counter:", frame.frame_counter)


if __name__ == "__main__":
    main()
