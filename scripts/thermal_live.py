#!/usr/bin/env python3
"""Compatibility wrapper for the combined live thermal + RGB preview.

The implementation is split across:

    camera_live.py   combined CLI and runner
    thermal_feed.py  thermal capture, preview, and detector loops
    rgb_feed.py      RGB capture and preview loops
    live_preview.py  generic MJPEG HTTP server, page, and mailboxes

This file keeps the documented ``python3 scripts/thermal_live.py`` command
working.  ``python3 scripts/camera_live.py`` runs the same program directly.
"""

import sys

from camera_live import main


if __name__ == "__main__":
    sys.exit(main())
