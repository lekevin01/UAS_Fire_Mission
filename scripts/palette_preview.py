#!/usr/bin/env python3
"""Create a picture showing the thermal color palettes.

Each row runs from the coldest color on the left to the hottest color on the
right.  The colors come from the vendor Pysenxor ``get_colormap`` function,
so they are the same palettes the recorder uses in the video.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np
import senxor.utils as vendor_utils
from senxor.utils import get_colormap


PALETTES = [
    "inferno",
    "ironbow",
    "magma",
    "rainbow2",
    "turbo",
    "jet",
    "viridis",
    "hot",
]

LABEL_WIDTH = 160
BAR_WIDTH = 800
BAR_HEIGHT = 64


def make_preview():
    gradient = np.arange(256, dtype=np.uint8).reshape(1, 256)
    rows = []

    header = np.zeros((44, LABEL_WIDTH + BAR_WIDTH, 3), dtype=np.uint8)
    cv2.putText(
        header,
        "cold",
        (LABEL_WIDTH + 10, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (220, 220, 220),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        header,
        "hot",
        (LABEL_WIDTH + BAR_WIDTH - 45, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (220, 220, 220),
        1,
        cv2.LINE_AA,
    )
    rows.append(header)

    for name in PALETTES:
        colored = cv2.applyColorMap(gradient, get_colormap(name))
        bar = cv2.resize(
            colored,
            (BAR_WIDTH, BAR_HEIGHT),
            interpolation=cv2.INTER_NEAREST,
        )
        row = np.zeros((BAR_HEIGHT, LABEL_WIDTH + BAR_WIDTH, 3), dtype=np.uint8)
        row[:, :LABEL_WIDTH] = (25, 25, 25)
        row[:, LABEL_WIDTH:] = bar
        cv2.putText(
            row,
            name,
            (10, BAR_HEIGHT // 2 + 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
        rows.append(row)

    return np.vstack(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path.home() / "Downloads" / "thermal-palettes.png",
        help="PNG file to write (default: ~/Downloads/thermal-palettes.png).",
    )
    args = parser.parse_args()

    image = make_preview()
    args.output = args.output.expanduser()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(args.output), image):
        raise SystemExit("Could not write {}".format(args.output))
    print("Wrote", args.output)
    print("Palette source:", vendor_utils.__file__)


if __name__ == "__main__":
    main()
