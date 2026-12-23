#!/usr/bin/env python3
"""Unit tests for the hotspot detector.

Run from the repository root on the Pi:

    source ~/thermal-venv/bin/activate
    python3 -m unittest discover -s scripts -p 'test_*.py' -v
"""

import unittest

import numpy as np

from thermal_hotspot import HotspotConfig, HotspotDetector


def make_frame(hotspots=(), value=80.0, ambient=20.0):
    """Return a 62x80 frame with 4x4 hot blocks at (row, column) centres."""
    frame = np.full((62, 80), ambient, dtype=np.float32)
    for row, column in hotspots:
        frame[row - 2 : row + 2, column - 2 : column + 2] = value
    return frame


def make_config(**overrides):
    settings = {
        "threshold_c": 60.0,
        "min_area_px": 4,
        "confirm_frames": 3,
        "match_distance_px": 10.0,
    }
    settings.update(overrides)
    return HotspotConfig(**settings)


class HotspotDetectorTests(unittest.TestCase):
    def test_requires_three_consecutive_fresh_frames(self):
        detector = HotspotDetector(make_config())
        frame = make_frame([(30, 40)])

        self.assertEqual(detector.update(frame, 1_000_000_000), [])
        self.assertEqual(detector.update(frame, 2_000_000_000), [])
        events = detector.update(frame, 3_000_000_000)

        self.assertEqual(len(events), 1)
        event = events[0]
        self.assertEqual(event.frames_observed, 3)
        self.assertEqual(event.first_seen_ns, 1_000_000_000)
        self.assertEqual(event.timestamp_ns, 3_000_000_000)
        self.assertEqual(event.area_px, 16)
        self.assertEqual(event.peak_temperature_c, 80.0)
        self.assertAlmostEqual(event.center_x, 39.5)
        self.assertAlmostEqual(event.center_y, 29.5)
        self.assertEqual(event.threshold_c, 60.0)

        # A hotspot that stays hot is only reported once.
        self.assertEqual(detector.update(frame, 4_000_000_000), [])

    def test_transient_hotspot_is_not_confirmed(self):
        detector = HotspotDetector(make_config())
        hot = make_frame([(30, 40)])
        empty = make_frame()

        detector.update(hot, 1_000_000_000)
        detector.update(hot, 2_000_000_000)
        detector.update(empty, 3_000_000_000)
        detector.update(hot, 4_000_000_000)
        detector.update(hot, 5_000_000_000)

        self.assertEqual(detector.update(empty, 6_000_000_000), [])

    def test_new_event_after_hotspot_disappears(self):
        detector = HotspotDetector(make_config())
        hot = make_frame([(30, 40)])
        empty = make_frame()
        events = []

        for second in (1, 2, 3):
            events.extend(detector.update(hot, second * 1_000_000_000))
        # Absent longer than the 4 s reacquire timeout: a real disappearance.
        for second in (4, 5, 6, 7, 8):
            detector.update(empty, second * 1_000_000_000)
        for second in (9, 10, 11):
            events.extend(detector.update(hot, second * 1_000_000_000))

        self.assertEqual(len(events), 2)
        self.assertEqual(
            [event.first_seen_ns for event in events],
            [1_000_000_000, 9_000_000_000],
        )

    def test_brief_dropout_does_not_reemit_same_hotspot(self):
        detector = HotspotDetector(make_config())
        hot = make_frame([(30, 40)])
        empty = make_frame()
        events = []

        for second in (1, 2, 3):
            events.extend(detector.update(hot, second * 1_000_000_000))
        # A held hotspot can flicker for a frame or two; it is still the same one.
        detector.update(empty, 4_000_000_000)
        for second in (5, 6, 7):
            events.extend(detector.update(hot, second * 1_000_000_000))
        detector.update(empty, 8_000_000_000)
        for second in (9, 10, 11):
            events.extend(detector.update(hot, second * 1_000_000_000))

        self.assertEqual(len(events), 1)
        self.assertEqual(events[0].first_seen_ns, 1_000_000_000)

    def test_duplicate_timestamp_is_ignored(self):
        detector = HotspotDetector(make_config(confirm_frames=2))
        frame = make_frame([(30, 40)])

        self.assertEqual(detector.update(frame, 1_000_000_000), [])
        self.assertEqual(detector.update(frame, 1_000_000_000), [])
        events = detector.update(frame, 2_000_000_000)

        self.assertEqual(len(events), 1)
        self.assertEqual(events[0].frames_observed, 2)
        self.assertEqual(events[0].first_seen_ns, 1_000_000_000)

    def test_moving_hotspot_confirms_once(self):
        detector = HotspotDetector(make_config())
        events = []
        for step, second in enumerate((1, 2, 3, 4), start=1):
            frame = make_frame([(30, 20 + 2 * step)])
            events.extend(detector.update(frame, second * 1_000_000_000))

        self.assertEqual(len(events), 1)
        self.assertEqual(events[0].frames_observed, 3)
        self.assertAlmostEqual(events[0].center_x, 25.5)

    def test_two_persistent_hotspots_confirm_separately(self):
        detector = HotspotDetector(make_config())
        frame = make_frame([(30, 20), (30, 60)])
        events = []

        for second in (1, 2, 3):
            events.extend(detector.update(frame, second * 1_000_000_000))

        self.assertEqual(len(events), 2)
        self.assertEqual(
            sorted(round(event.center_x, 1) for event in events),
            [19.5, 59.5],
        )

    def test_min_area_and_threshold(self):
        detector = HotspotDetector(
            make_config(confirm_frames=1, threshold_c=60.0, min_area_px=4)
        )
        small = make_frame()
        small[30, 40:42] = 80.0
        self.assertEqual(detector.update(small, 1_000_000_000), [])

        detector.reset()
        below = make_frame([(30, 40)], value=59.9)
        self.assertEqual(detector.update(below, 1_000_000_000), [])

        detector.reset()
        at_threshold = make_frame([(30, 40)], value=60.0)
        events = detector.update(at_threshold, 1_000_000_000)
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0].peak_temperature_c, 60.0)

    def test_non_finite_pixels_are_ignored(self):
        detector = HotspotDetector(make_config(confirm_frames=1))
        frame = make_frame()
        frame[:] = np.nan
        self.assertEqual(detector.update(frame, 1_000_000_000), [])


if __name__ == "__main__":
    unittest.main()
