#!/usr/bin/env python3
"""Train the binary RGB fire/no-fire classifier.

The dataset comes from the manifest made by prepare_dataset.py.  The best
epoch is selected by validation F1 at probability 0.5; after training, a
probability threshold is chosen on validation data by F1 and saved in the
checkpoint.  The test split is not touched here.

Run from the repository root:

    python3 scripts/ml/binary/train.py \
        --manifest .ml/data/processed/binary/manifest.jsonl \
        --run-dir .ml/runs/binary/baseline
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import torch
import torchvision
from torch.utils.data import DataLoader

from common import (
    CLASS_NAMES,
    FIRE_INDEX,
    MODEL_ARCHES,
    FireBinaryDataset,
    binary_metrics,
    build_model,
    configure_torch_home,
    find_best_threshold,
    load_checkpoint,
    model_from_checkpoint,
    pick_device,
    predict_probabilities,
    seed_everything,
)
from manifest import count_labels, limit_per_class, load_manifest


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--manifest",
        default=".ml/data/processed/binary/manifest.jsonl",
        help="Manifest from prepare_dataset.py (default: %(default)s).",
    )
    parser.add_argument(
        "--run-dir",
        required=True,
        help="Directory for config.json, history.json, and best.pt.",
    )
    parser.add_argument(
        "--arch",
        choices=MODEL_ARCHES,
        default="mobilenet_v3_small",
        help="Classifier architecture (default: %(default)s).",
    )
    parser.add_argument(
        "--epochs", type=int, default=5, help="Training epochs (default: 5)."
    )
    parser.add_argument(
        "--batch-size",
        type=int,
        default=32,
        help="Images per training batch (default: %(default)s).",
    )
    parser.add_argument(
        "--image-size",
        type=int,
        default=224,
        help="Square input size in pixels (default: %(default)s).",
    )
    parser.add_argument(
        "--lr", type=float, default=3e-4, help="AdamW learning rate."
    )
    parser.add_argument(
        "--weight-decay", type=float, default=1e-4, help="AdamW weight decay."
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=2,
        help="DataLoader worker processes (default: %(default)s).",
    )
    parser.add_argument(
        "--seed", type=int, default=42, help="Random seed (default: 42)."
    )
    parser.add_argument(
        "--device",
        default="auto",
        help="cpu, cuda, or auto (default: %(default)s).",
    )
    parser.add_argument(
        "--no-pretrained",
        action="store_true",
        help="Do not download/use ImageNet weights; train from scratch.",
    )
    parser.add_argument(
        "--limit-train",
        type=int,
        default=0,
        metavar="N",
        help="Use at most N images per class for training (0 = all). "
        "Useful for a quick smoke test.",
    )
    parser.add_argument(
        "--limit-val",
        type=int,
        default=0,
        metavar="N",
        help="Use at most N images per class for validation (0 = all).",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Allow writing into a non-empty run directory.",
    )
    args = parser.parse_args(argv)
    if args.epochs < 1:
        parser.error("--epochs must be at least 1.")
    if args.batch_size < 1:
        parser.error("--batch-size must be at least 1.")
    if args.image_size < 32:
        parser.error("--image-size must be at least 32.")
    if args.workers < 0:
        parser.error("--workers cannot be negative.")
    if args.lr <= 0 or args.weight_decay < 0:
        parser.error("--lr must be positive and --weight-decay non-negative.")
    if args.limit_train < 0 or args.limit_val < 0:
        parser.error("--limit-train and --limit-val cannot be negative.")
    return args


def train_one_epoch(model, loader, criterion, optimizer, device):
    model.train()
    total_loss = 0.0
    correct = 0
    total = 0
    for images, labels in loader:
        images = images.to(device)
        labels = labels.to(device)
        optimizer.zero_grad(set_to_none=True)
        logits = model(images)
        loss = criterion(logits, labels)
        loss.backward()
        optimizer.step()
        total_loss += float(loss.item()) * images.size(0)
        correct += int(
            (logits.argmax(dim=1) == labels).sum().item()
        )
        total += images.size(0)
    return total_loss / total if total else 0.0, (
        correct / total if total else 0.0
    )


def main(argv=None) -> int:
    args = parse_args(argv)
    configure_torch_home()
    seed_everything(args.seed)
    device = pick_device(args.device)

    manifest_path = Path(args.manifest).expanduser()
    train_records = load_manifest(manifest_path, "train")
    val_records = load_manifest(manifest_path, "val")
    train_records = limit_per_class(
        train_records, args.limit_train, args.seed
    )
    val_records = limit_per_class(val_records, args.limit_val, args.seed)

    for name, records in (("train", train_records), ("val", val_records)):
        counts = count_labels(records)
        if counts["fire"] == 0 or counts["no_fire"] == 0:
            raise SystemExit(
                "The {} split needs both classes; got {}. Check the manifest "
                "or remove --limit-* for this run.".format(name, counts)
            )

    run_dir = Path(args.run_dir).expanduser()
    if run_dir.exists() and any(run_dir.iterdir()) and not args.overwrite:
        raise SystemExit(
            "Run directory is not empty: {}\nUse a new directory or pass "
            "--overwrite.".format(run_dir)
        )
    run_dir.mkdir(parents=True, exist_ok=True)

    config = vars(args).copy()
    config.update(
        {
            "started": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "torch_version": torch.__version__,
            "torchvision_version": torchvision.__version__,
            "cuda_available": torch.cuda.is_available(),
        }
    )
    (run_dir / "config.json").write_text(
        json.dumps(config, indent=2) + "\n", encoding="utf-8"
    )

    train_dataset = FireBinaryDataset(
        train_records, args.image_size, train=True
    )
    val_dataset = FireBinaryDataset(
        val_records, args.image_size, train=False
    )
    train_loader = DataLoader(
        train_dataset,
        batch_size=args.batch_size,
        shuffle=True,
        num_workers=args.workers,
        pin_memory=(device.type == "cuda"),
    )
    val_loader = DataLoader(
        val_dataset,
        batch_size=args.batch_size,
        shuffle=False,
        num_workers=args.workers,
        pin_memory=(device.type == "cuda"),
    )

    print("Device: {}".format(device))
    print(
        "Train: {} fire, {} no-fire; Val: {} fire, {} no-fire".format(
            count_labels(train_records)["fire"],
            count_labels(train_records)["no_fire"],
            count_labels(val_records)["fire"],
            count_labels(val_records)["no_fire"],
        )
    )
    print("Run directory: {}".format(run_dir))
    print(
        "Model: {} ({})".format(
            args.arch,
            "from scratch"
            if args.no_pretrained
            else "ImageNet pretrained weights",
        )
    )

    model = build_model(
        arch=args.arch,
        num_classes=2,
        pretrained=not args.no_pretrained,
    ).to(device)
    criterion = torch.nn.CrossEntropyLoss()
    optimizer = torch.optim.AdamW(
        model.parameters(), lr=args.lr, weight_decay=args.weight_decay
    )
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(
        optimizer, T_max=max(1, args.epochs)
    )

    history = []
    best_f1 = -1.0
    best_epoch = 0
    best_path = run_dir / "best.pt"

    for epoch in range(1, args.epochs + 1):
        train_loss, train_accuracy = train_one_epoch(
            model, train_loader, criterion, optimizer, device
        )
        scheduler.step()
        val_labels, val_probabilities = predict_probabilities(
            model, val_loader, device, FIRE_INDEX
        )
        val_metrics = binary_metrics(val_labels, val_probabilities, 0.5)
        history.append(
            {
                "epoch": epoch,
                "train_loss": train_loss,
                "train_accuracy": train_accuracy,
                "val": val_metrics,
            }
        )
        print(
            "Epoch {}/{} | train loss {:.4f}, acc {:.3f} | "
            "val acc {:.3f}, fire precision {:.3f}, recall {:.3f}, "
            "F1 {:.3f}".format(
                epoch,
                args.epochs,
                train_loss,
                train_accuracy,
                val_metrics["accuracy"],
                val_metrics["precision"],
                val_metrics["recall"],
                val_metrics["f1"],
            )
        )
        if val_metrics["f1"] > best_f1:
            best_f1 = val_metrics["f1"]
            best_epoch = epoch
            torch.save(
                {
                    "arch": args.arch,
                    "class_names": list(CLASS_NAMES),
                    "num_classes": 2,
                    "image_size": args.image_size,
                    "seed": args.seed,
                    "threshold": 0.5,
                    "epoch": epoch,
                    "val_metrics_at_0_5": val_metrics,
                    "state_dict": model.state_dict(),
                    "train_args": vars(args),
                },
                best_path,
            )

    checkpoint = load_checkpoint(best_path, device)
    best_model = model_from_checkpoint(checkpoint, device)
    val_labels, val_probabilities = predict_probabilities(
        best_model, val_loader, device, FIRE_INDEX
    )
    threshold, tuned_metrics = find_best_threshold(
        val_labels, val_probabilities
    )
    checkpoint["threshold"] = float(threshold)
    checkpoint["val_metrics_at_threshold"] = tuned_metrics
    torch.save(checkpoint, best_path)

    (run_dir / "history.json").write_text(
        json.dumps(history, indent=2) + "\n", encoding="utf-8"
    )

    print(
        "Best epoch: {} (val F1 at 0.5: {:.3f})".format(
            best_epoch, best_f1
        )
    )
    print(
        "Chosen threshold from validation: {:.2f} | "
        "precision {:.3f}, recall {:.3f}, F1 {:.3f}".format(
            threshold,
            tuned_metrics["precision"],
            tuned_metrics["recall"],
            tuned_metrics["f1"],
        )
    )
    print("Checkpoint: {}".format(best_path.resolve()))
    print(
        "Next: python3 scripts/ml/binary/evaluate.py "
        "--checkpoint {} --split test".format(best_path)
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
