#!/usr/bin/env python3
"""Read and limit the binary fire/no-fire manifest.

The manifest is JSON Lines (one JSON object per line).  Each record has:

    path       absolute path to an image file
    label      1 = fire/smoke present, 0 = no fire/smoke
    split      train, val, or test
    source     dfire (or another dataset name)

The file is produced by ``prepare_dataset.py``.  Keeping it as plain JSON
makes the train/val/test decision easy to inspect before training.
"""

from __future__ import annotations

import json
import random
from pathlib import Path
from typing import Dict, List, Optional


def load_manifest(path, split: Optional[str] = None) -> List[dict]:
    """Load manifest records, optionally keeping only one split."""
    manifest_path = Path(path)
    if not manifest_path.is_file():
        raise FileNotFoundError(
            "Manifest not found: {}. Run prepare_dataset.py first.".format(
                manifest_path
            )
        )

    records: List[dict] = []
    with manifest_path.open(encoding="utf-8") as handle:
        for line_number, line in enumerate(handle, start=1):
            line = line.strip()
            if not line:
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError as error:
                raise ValueError(
                    "{}:{}: invalid JSON ({})".format(
                        manifest_path, line_number, error
                    )
                ) from error
            for key in ("path", "label", "split", "source"):
                if key not in record:
                    raise ValueError(
                        "{}:{}: missing '{}'".format(
                            manifest_path, line_number, key
                        )
                    )
            if record["label"] not in (0, 1):
                raise ValueError(
                    "{}:{}: label must be 0 or 1".format(
                        manifest_path, line_number
                    )
                )
            if split is not None and record["split"] != split:
                continue
            records.append(record)
    return records


def limit_per_class(
    records: List[dict], limit: Optional[int], seed: int
) -> List[dict]:
    """Cap each label to ``limit`` images, keeping the selection reproducible.

    This exists so the first training run can be a quick smoke test.  A limit
    of 0 or None means "use every image".
    """
    if not limit or limit <= 0:
        return list(records)

    by_label: Dict[int, List[dict]] = {}
    for record in records:
        by_label.setdefault(record["label"], []).append(record)

    rng = random.Random(seed)
    selected: List[dict] = []
    for label in sorted(by_label):
        group = sorted(by_label[label], key=lambda item: item["path"])
        if len(group) > limit:
            group = rng.sample(group, limit)
        selected.extend(group)
    selected.sort(key=lambda item: (item["label"], item["path"]))
    return selected


def count_labels(records: List[dict]) -> Dict[str, int]:
    """Return fire/no_fire counts for a list of manifest records."""
    return {
        "fire": sum(1 for record in records if record["label"] == 1),
        "no_fire": sum(1 for record in records if record["label"] == 0),
    }
