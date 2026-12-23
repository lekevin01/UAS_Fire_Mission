#!/usr/bin/env python3
"""Evaluate a trained binary fire/no-fire checkpoint on one manifest split.

By default the probability threshold stored in the checkpoint is used.  That
threshold was chosen on the validation split; the test split is for reporting,
not for tuning.

Run from the repository root:

    python3 scripts/ml/binary/evaluate.py \
        --checkpoint .ml/runs/binary/baseline/best.pt \
        --split test
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from torch.utils.data import DataLoader

from common import (
    FireBinaryDataset,
    PROJECT_ROOT,
    binary_metrics,
    fire_index_from_checkpoint,
    load_checkpoint,
    model_from_checkpoint,
    pick_device,
    predict_probabilities,
)
from manifest import count_labels, load_manifest

SWEEP_THRESHOLDS = [step * 0.05 for step in range(2, 20)]


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--checkpoint",
        required=True,
        help="Path to best.pt from train.py.",
    )
    parser.add_argument(
        "--manifest",
        default=None,
        help="Manifest path; default: the one recorded during training.",
    )
    parser.add_argument(
        "--split",
        choices=("train", "val", "test"),
        default="test",
        help="Manifest split to evaluate (default: %(default)s).",
    )
    parser.add_argument(
        "--threshold",
        type=float,
        default=None,
        help="Fire probability threshold; default: the checkpoint value.",
    )
    parser.add_argument(
        "--batch-size",
        type=int,
        default=32,
        help="Images per batch (default: %(default)s).",
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=2,
        help="DataLoader worker processes (default: %(default)s).",
    )
    parser.add_argument(
        "--device",
        default="auto",
        help="cpu, cuda, or auto (default: %(default)s).",
    )
    parser.add_argument(
        "--sweep",
        action="store_true",
        help="Also print metrics for thresholds 0.10 to 0.95. Use this on "
        "validation, not to choose a threshold on test.",
    )
    parser.add_argument(
        "--out",
        default=None,
        help="JSON report path; default: eval_<split>.json next to the "
        "checkpoint.",
    )
    args = parser.parse_args(argv)
    if args.threshold is not None and not (0.0 <= args.threshold <= 1.0):
        parser.error("--threshold must be between 0 and 1.")
    if args.batch_size < 1:
        parser.error("--batch-size must be at least 1.")
    if args.workers < 0:
        parser.error("--workers cannot be negative.")
    return args


def _resolve_path(value, base: Path) -> Path:
    path = Path(value).expanduser()
    if not path.is_absolute() and not path.exists():
        path = base / path
    return path


def _print_metric_line(title: str, metrics: dict) -> None:
    print(
        "{} | precision {:.3f}, recall {:.3f}, F1 {:.3f}, "
        "specificity {:.3f}, FPR {:.3f}".format(
            title,
            metrics["precision"],
            metrics["recall"],
            metrics["f1"],
            metrics["specificity"],
            metrics["false_positive_rate"],
        )
    )


def _source_summaries(records, labels, probabilities, threshold: float):
    """Per-source counts and only the rates each source can actually measure."""
    summaries = {}
    for source in sorted({record["source"] for record in records}):
        mask = np.array(
            [record["source"] == source for record in records], dtype=bool
        )
        source_labels = labels[mask]
        source_probabilities = probabilities[mask]
        predicted = source_probabilities >= threshold
        positive = source_labels == 1
        tp = int(np.sum(predicted & positive))
        fp = int(np.sum(predicted & ~positive))
        tn = int(np.sum(~predicted & ~positive))
        fn = int(np.sum(~predicted & positive))
        summary = {
            "samples": int(source_labels.size),
            "fire": int(np.sum(positive)),
            "no_fire": int(np.sum(~positive)),
            "tp": tp,
            "fp": fp,
            "tn": tn,
            "fn": fn,
        }
        if tp + fn:
            summary["fire_recall"] = float(tp / (tp + fn))
        if tn + fp:
            summary["specificity"] = float(tn / (tn + fp))
            summary["false_positive_rate"] = float(fp / (tn + fp))
        if (tp + fp) and (tp + fn) and (tn + fp):
            summary["fire_precision"] = float(tp / (tp + fp))
        summaries[source] = summary
    return summaries


def main(argv=None) -> int:
    args = parse_args(argv)
    device = pick_device(args.device)
    checkpoint_path = _resolve_path(args.checkpoint, PROJECT_ROOT)
    checkpoint = load_checkpoint(checkpoint_path, device)

    manifest_value = args.manifest
    if manifest_value is None:
        manifest_value = checkpoint.get("train_args", {}).get("manifest")
    if not manifest_value:
        raise SystemExit(
            "No manifest path found; pass --manifest explicitly."
        )
    manifest_path = _resolve_path(manifest_value, PROJECT_ROOT)
    records = load_manifest(manifest_path, args.split)
    if not records:
        raise SystemExit(
            "No records for split {!r} in {}".format(args.split, manifest_path)
        )

    counts = count_labels(records)
    threshold = (
        float(args.threshold)
        if args.threshold is not None
        else float(checkpoint.get("threshold", 0.5))
    )
    threshold_source = (
        "command line"
        if args.threshold is not None
        else "checkpoint (selected on validation)"
    )

    image_size = int(checkpoint.get("image_size", 224))
    dataset = FireBinaryDataset(records, image_size, train=False)
    loader = DataLoader(
        dataset,
        batch_size=args.batch_size,
        shuffle=False,
        num_workers=args.workers,
        pin_memory=(device.type == "cuda"),
    )
    model = model_from_checkpoint(checkpoint, device)
    fire_index = fire_index_from_checkpoint(checkpoint)
    labels, probabilities = predict_probabilities(
        model, loader, device, fire_index
    )
    if labels.size != len(records):
        raise SystemExit("Prediction count does not match the manifest.")

    metrics = binary_metrics(labels, probabilities, threshold)
    by_source = _source_summaries(records, labels, probabilities, threshold)

    sweep_rows = []
    if args.sweep:
        for sweep_threshold in SWEEP_THRESHOLDS:
            sweep_metrics = binary_metrics(
                labels, probabilities, sweep_threshold
            )
            sweep_rows.append(
                {
                    "threshold": float(sweep_threshold),
                    "precision": sweep_metrics["precision"],
                    "recall": sweep_metrics["recall"],
                    "f1": sweep_metrics["f1"],
                    "false_positive_rate": sweep_metrics[
                        "false_positive_rate"
                    ],
                }
            )

    print("Checkpoint: {}".format(checkpoint_path))
    print("Manifest: {}".format(manifest_path))
    print(
        "Split: {} | {} images ({} fire, {} no-fire)".format(
            args.split,
            len(records),
            counts["fire"],
            counts["no_fire"],
        )
    )
    print("Threshold: {:.2f} ({})".format(threshold, threshold_source))
    if counts["fire"] == 0 or counts["no_fire"] == 0:
        print(
            "Warning: this split is missing a class (fire={}, no_fire={}); "
            "the overall metrics are incomplete.".format(
                counts["fire"], counts["no_fire"]
            )
        )
    print("Accuracy: {:.3f}".format(metrics["accuracy"]))
    _print_metric_line("Fire", metrics)
    print(
        "Confusion matrix: TP={} FP={} TN={} FN={}".format(
            metrics["tp"],
            metrics["fp"],
            metrics["tn"],
            metrics["fn"],
        )
    )

    print("By source (metrics that need a missing class are omitted):")
    for source, summary in by_source.items():
        parts = [
            "n={}".format(summary["samples"]),
            "fire={}".format(summary["fire"]),
            "no_fire={}".format(summary["no_fire"]),
        ]
        if "fire_recall" in summary:
            parts.append(
                "fire_recall={:.3f}".format(summary["fire_recall"])
            )
        if "specificity" in summary:
            parts.append(
                "specificity={:.3f}".format(summary["specificity"])
            )
        if "false_positive_rate" in summary:
            parts.append("FPR={:.3f}".format(summary["false_positive_rate"]))
        if "fire_precision" in summary:
            parts.append(
                "fire_precision={:.3f}".format(summary["fire_precision"])
            )
        print("  {}: {}".format(source, ", ".join(parts)))

    if args.sweep:
        print("Threshold sweep (inspection only; choose on validation):")
        print("  threshold  precision  recall   F1     FPR")
        for row in sweep_rows:
            print(
                "  {:.2f}       {:.3f}      {:.3f}    {:.3f}  {:.3f}".format(
                    row["threshold"],
                    row["precision"],
                    row["recall"],
                    row["f1"],
                    row["false_positive_rate"],
                )
            )

    report = {
        "checkpoint": str(checkpoint_path),
        "manifest": str(manifest_path),
        "split": args.split,
        "threshold": float(threshold),
        "threshold_source": threshold_source,
        "metrics": metrics,
        "by_source": by_source,
        "sweep": sweep_rows,
    }
    out_path = (
        Path(args.out).expanduser()
        if args.out is not None
        else checkpoint_path.parent / "eval_{}.json".format(args.split)
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8"
    )
    print("Wrote {}".format(out_path))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
