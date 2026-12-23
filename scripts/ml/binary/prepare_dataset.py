#!/usr/bin/env python3
"""Build the binary RGB fire/no-fire manifest from D-Fire.

D-Fire is an official, peer-reviewed fire/smoke detection dataset.  This
baseline uses only D-Fire, so positives and negatives come from the same
well-known source:

    positive (label 1): the YOLO label file has at least one fire or smoke box
    negative (label 0): the YOLO label file is empty

Images are not copied; the manifest stores their original paths.  The test
split is never sampled into training or validation.

Split handling:
    * Dataset train/val/test folders are used when present.
    * D-Fire normally has train and test only, so ``--val-fraction`` of the
      training pool becomes validation.
    * If a test folder is missing, ``--test-fraction`` of train becomes test.
    * Negatives are sampled per split to match the number of positives
      (``--neg-per-pos``), so the baseline is balanced.

Run from the repository root:

    python3 scripts/ml/binary/prepare_dataset.py \
        --dfire-root .ml/data/raw/dfire \
        --out .ml/data/processed/binary/manifest.jsonl
"""

from __future__ import annotations

import argparse
import json
import random
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Set

IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
SPLIT_NAMES = {
    "train": "train",
    "training": "train",
    "val": "val",
    "valid": "val",
    "validation": "val",
    "test": "test",
    "testing": "test",
}
SPLIT_ORDER = ("train", "val", "test")


@dataclass(frozen=True)
class ImageEntry:
    """One image that passed the label check."""

    path: Path
    split: Optional[str]


def _iter_images(root: Path) -> Iterable[Path]:
    for path in sorted(root.rglob("*")):
        if not path.is_file() or path.suffix.lower() not in IMAGE_SUFFIXES:
            continue
        relative = path.relative_to(root)
        if any(part.startswith(".") for part in relative.parts):
            continue
        yield path


def _label_for(image_path: Path) -> Optional[Path]:
    """Find the YOLO label file for an image (``images`` -> ``labels``)."""
    parts = image_path.parts
    for index in range(len(parts) - 1, -1, -1):
        if parts[index].lower() != "images":
            continue
        image_root = Path(*parts[: index + 1])
        relative = image_path.relative_to(image_root)
        candidate = Path(*parts[:index]) / "labels" / relative.with_suffix(
            ".txt"
        )
        if candidate.is_file():
            return candidate
    candidate = image_path.with_suffix(".txt")
    if candidate.is_file():
        return candidate
    return None


def _split_from_path(image_path: Path, root: Path) -> Optional[str]:
    relative = image_path.relative_to(root)
    for part in relative.parts[:-1]:
        split = SPLIT_NAMES.get(part.lower())
        if split is not None:
            return split
    return None


def _read_label(label_path: Path) -> Optional[Set[int]]:
    """Return the set of YOLO class ids in a label file.

    ``None`` means the file could not be read or contained a malformed line,
    so the image is skipped rather than given a possibly wrong label.  An
    empty set means the image has no annotated objects.
    """
    classes: Set[int] = set()
    try:
        lines = label_path.read_text(encoding="utf-8").splitlines()
    except (OSError, UnicodeDecodeError):
        return None

    for line in lines:
        tokens = line.split()
        if not tokens:
            continue
        if len(tokens) < 5:
            return None
        try:
            class_id = int(tokens[0])
            for token in tokens[1:5]:
                float(token)
        except ValueError:
            return None
        classes.add(class_id)
    return classes


def _carve(
    pool: List[Path], fraction: float, rng: random.Random
) -> List[Path]:
    if not pool or fraction <= 0:
        return []
    count = int(round(len(pool) * fraction))
    if count <= 0:
        return []
    return rng.sample(pool, count)


def _resolve_splits(
    entries: List[ImageEntry],
    args,
    warnings: List[str],
) -> Dict[str, List[Path]]:
    """Use dataset split folders, then fill gaps with a seeded subset."""
    buckets: Dict[str, List[Path]] = defaultdict(list)
    unknown: List[Path] = []
    for entry in entries:
        if entry.split in SPLIT_ORDER:
            buckets[entry.split].append(entry.path)
        else:
            unknown.append(entry.path)

    explicit = any(buckets.values())
    if not explicit:
        paths = sorted(unknown)
        rng = random.Random("{}:dfire:split".format(args.seed))
        rng.shuffle(paths)
        count = len(paths)
        test_count = int(round(count * args.test_fraction))
        val_count = int(round(count * args.val_fraction))
        if test_count + val_count > count:
            val_count = max(0, count - test_count)
        buckets["test"] = paths[:test_count]
        buckets["val"] = paths[test_count : test_count + val_count]
        buckets["train"] = paths[test_count + val_count :]
        warnings.append(
            "D-Fire: no train/val/test folders found; created a seeded random "
            "split ({} train, {} val, {} test).".format(
                len(buckets["train"]),
                len(buckets["val"]),
                len(buckets["test"]),
            )
        )
        return {split: sorted(buckets[split]) for split in SPLIT_ORDER}

    if unknown:
        warnings.append(
            "D-Fire: {} image(s) had no train/val/test folder and were treated "
            "as train.".format(len(unknown))
        )
        buckets["train"].extend(unknown)

    if not buckets["val"]:
        rng = random.Random("{}:dfire:val".format(args.seed))
        selected = _carve(buckets["train"], args.val_fraction, rng)
        selected_set = set(selected)
        buckets["train"] = [
            path for path in buckets["train"] if path not in selected_set
        ]
        buckets["val"] = selected
        if selected:
            warnings.append(
                "D-Fire: no val folder; held out {} training image(s) for "
                "validation.".format(len(selected))
            )

    if not buckets["test"]:
        rng = random.Random("{}:dfire:test".format(args.seed))
        selected = _carve(buckets["train"], args.test_fraction, rng)
        selected_set = set(selected)
        buckets["train"] = [
            path for path in buckets["train"] if path not in selected_set
        ]
        buckets["test"] = selected
        if selected:
            warnings.append(
                "D-Fire: no test folder; held out {} training image(s) for "
                "testing.".format(len(selected))
            )

    return {split: sorted(buckets[split]) for split in SPLIT_ORDER}


def _scan_dfire(root: Path) -> tuple:
    """Split D-Fire images into positives (any box) and negatives (no boxes)."""
    positives: List[ImageEntry] = []
    negatives: List[ImageEntry] = []
    stats = {
        "images": 0,
        "missing_label": 0,
        "malformed_label": 0,
        "positive_images": 0,
        "empty_label_images": 0,
    }
    for image_path in _iter_images(root):
        stats["images"] += 1
        label_path = _label_for(image_path)
        if label_path is None:
            stats["missing_label"] += 1
            continue
        classes = _read_label(label_path)
        if classes is None:
            stats["malformed_label"] += 1
            continue
        entry = ImageEntry(
            path=image_path,
            split=_split_from_path(image_path, root),
        )
        if classes:
            positives.append(entry)
            stats["positive_images"] += 1
        else:
            negatives.append(entry)
            stats["empty_label_images"] += 1
    return positives, negatives, stats


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--dfire-root",
        required=True,
        help="Directory containing the extracted official D-Fire dataset.",
    )
    parser.add_argument(
        "--out",
        default=".ml/data/processed/binary/manifest.jsonl",
        help="Output manifest (default: %(default)s).",
    )
    parser.add_argument(
        "--neg-per-pos",
        type=float,
        default=1.0,
        help="Negatives per positive image, per split (default: %(default)s).",
    )
    parser.add_argument(
        "--val-fraction",
        type=float,
        default=0.15,
        help="Fraction of the training pool held out for validation when "
        "D-Fire has no val folder (default: %(default)s).",
    )
    parser.add_argument(
        "--test-fraction",
        type=float,
        default=0.15,
        help="Fraction of the training pool held out for testing when "
        "D-Fire has no test folder (default: %(default)s).",
    )
    parser.add_argument(
        "--seed", type=int, default=42, help="Random seed (default: 42)."
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print the plan without writing the manifest.",
    )
    args = parser.parse_args(argv)
    if args.neg_per_pos <= 0:
        parser.error("--neg-per-pos must be positive.")
    if not (0 <= args.val_fraction < 1) or not (0 <= args.test_fraction < 1):
        parser.error("--val-fraction and --test-fraction must be in [0, 1).")
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    dfire_root = Path(args.dfire_root).expanduser().resolve()
    if not dfire_root.is_dir():
        raise SystemExit("D-Fire directory not found: {}".format(dfire_root))

    warnings: List[str] = []
    positives, negatives, scan = _scan_dfire(dfire_root)
    if not positives:
        raise SystemExit(
            "No D-Fire images with fire/smoke boxes found under {}. Check "
            "that images/ and labels/ were extracted together.".format(
                dfire_root
            )
        )
    if not negatives:
        raise SystemExit(
            "No D-Fire images with empty label files found under {}. Check "
            "that images/ and labels/ were extracted together.".format(
                dfire_root
            )
        )

    positive_splits = _resolve_splits(positives, args, warnings)
    negative_splits = _resolve_splits(negatives, args, warnings)
    warnings = list(dict.fromkeys(warnings))

    records: List[dict] = []
    selected_counts: Dict[str, Dict[str, int]] = {}
    for split in SPLIT_ORDER:
        split_positives = positive_splits[split]
        split_negatives = negative_splits[split]
        target = int(round(args.neg_per_pos * len(split_positives)))
        target = min(target, len(split_negatives))
        rng = random.Random("{}:{}:sample".format(args.seed, split))
        chosen = (
            rng.sample(sorted(split_negatives), target) if target else []
        )
        for path in split_positives:
            records.append(
                {
                    "path": str(path),
                    "label": 1,
                    "split": split,
                    "source": "dfire",
                }
            )
        for path in chosen:
            records.append(
                {
                    "path": str(path),
                    "label": 0,
                    "split": split,
                    "source": "dfire",
                }
            )
        selected_counts[split] = {
            "fire": len(split_positives),
            "no_fire": len(chosen),
        }
        if len(chosen) < int(round(args.neg_per_pos * len(split_positives))):
            warnings.append(
                "{}: wanted {} negatives, D-Fire provided {}.".format(
                    split,
                    int(round(args.neg_per_pos * len(split_positives))),
                    len(split_negatives),
                )
            )

    if (
        selected_counts["train"]["fire"] == 0
        or selected_counts["train"]["no_fire"] == 0
    ):
        raise SystemExit(
            "Training split must contain both fire and no-fire images; got "
            "{}. Check the split folders and manifest inputs.".format(
                selected_counts["train"]
            )
        )
    if (
        selected_counts["val"]["fire"] == 0
        or selected_counts["val"]["no_fire"] == 0
    ):
        raise SystemExit(
            "Validation split must contain both fire and no-fire images; got "
            "{}. Increase --val-fraction or check the split folders.".format(
                selected_counts["val"]
            )
        )
    if (
        selected_counts["test"]["fire"] == 0
        or selected_counts["test"]["no_fire"] == 0
    ):
        warnings.append(
            "test: one class is missing ({}). Test evaluation will be "
            "incomplete.".format(selected_counts["test"])
        )

    stats = {
        "seed": args.seed,
        "neg_per_pos": args.neg_per_pos,
        "val_fraction": args.val_fraction,
        "test_fraction": args.test_fraction,
        "dfire_root": str(dfire_root),
        "dfire_scan": scan,
        "selected": selected_counts,
        "warnings": warnings,
    }

    print(
        "D-Fire scan: {images} images, {positive_images} with fire/smoke "
        "boxes, {empty_label_images} with empty labels, {missing_label} "
        "missing labels, {malformed_label} malformed labels".format(**scan)
    )
    for split in SPLIT_ORDER:
        counts = selected_counts[split]
        print(
            "{}: {} fire, {} no-fire".format(
                split, counts["fire"], counts["no_fire"]
            )
        )
    for warning in warnings:
        print("Warning: {}".format(warning))

    if args.dry_run:
        print("Dry run: manifest not written.")
        return 0

    out_path = Path(args.out).expanduser()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8") as handle:
        for record in records:
            handle.write(json.dumps(record, ensure_ascii=True) + "\n")
    stats_path = out_path.with_suffix(".stats.json")
    stats_path.write_text(
        json.dumps(stats, indent=2, ensure_ascii=True) + "\n",
        encoding="utf-8",
    )
    print("Wrote {} ({} records)".format(out_path, len(records)))
    print("Wrote {}".format(stats_path))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
