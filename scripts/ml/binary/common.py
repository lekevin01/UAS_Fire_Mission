#!/usr/bin/env python3
"""Shared PyTorch code for the binary RGB fire/no-fire baseline."""

from __future__ import annotations

import os
import random
from pathlib import Path
from typing import Any, Dict, List, Sequence, Tuple

import numpy as np
import torch
from PIL import Image
from torch.utils.data import Dataset
from torchvision import models, transforms

# scripts/ml/binary/common.py -> repository root
PROJECT_ROOT = Path(__file__).resolve().parents[3]
ARTIFACT_ROOT = PROJECT_ROOT / ".ml"
TORCH_HOME = ARTIFACT_ROOT / "models" / "torch"

MODEL_ARCHES = ("mobilenet_v3_small", "resnet18")
CLASS_NAMES = ("no_fire", "fire")
FIRE_INDEX = 1

IMAGENET_MEAN = [0.485, 0.456, 0.406]
IMAGENET_STD = [0.229, 0.224, 0.225]


def configure_torch_home() -> None:
    """Keep downloaded ImageNet weights inside .ml/, not ~/.cache/torch."""
    os.environ["TORCH_HOME"] = str(TORCH_HOME)


def seed_everything(seed: int) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)


def pick_device(value: str) -> torch.device:
    if value == "auto":
        return torch.device("cuda" if torch.cuda.is_available() else "cpu")
    device = torch.device(value)
    if device.type == "cuda" and not torch.cuda.is_available():
        raise SystemExit(
            "CUDA is not available on this machine. Use --device cpu "
            "(or omit --device)."
        )
    return device


def build_model(
    arch: str = "mobilenet_v3_small",
    num_classes: int = 2,
    pretrained: bool = False,
):
    """Create the classifier; the last layer outputs ``num_classes`` logits."""
    if arch == "mobilenet_v3_small":
        weights = (
            models.MobileNet_V3_Small_Weights.DEFAULT if pretrained else None
        )
        model = models.mobilenet_v3_small(weights=weights)
        model.classifier[-1] = torch.nn.Linear(
            model.classifier[-1].in_features, num_classes
        )
    elif arch == "resnet18":
        weights = models.ResNet18_Weights.DEFAULT if pretrained else None
        model = models.resnet18(weights=weights)
        model.fc = torch.nn.Linear(model.fc.in_features, num_classes)
    else:
        raise ValueError(
            "Unknown model architecture: {!r}".format(arch)
        )
    return model


def build_transform(image_size: int, train: bool) -> transforms.Compose:
    """Preprocess RGB frames for the classifier.

    The whole frame is resized to a square.  Aspect ratio is not preserved in
    this first baseline; keeping the whole frame avoids accidentally cropping
    out a small fire during evaluation.
    """
    steps = [transforms.Resize((image_size, image_size))]
    if train:
        steps.extend(
            [
                transforms.RandomHorizontalFlip(p=0.5),
                transforms.ColorJitter(
                    brightness=0.2,
                    contrast=0.2,
                    saturation=0.2,
                    hue=0.02,
                ),
            ]
        )
    steps.extend(
        [
            transforms.ToTensor(),
            transforms.Normalize(IMAGENET_MEAN, IMAGENET_STD),
        ]
    )
    return transforms.Compose(steps)


class FireBinaryDataset(Dataset):
    """Images from manifest records, with binary labels 0/1."""

    def __init__(self, records: Sequence[dict], image_size: int, train: bool):
        self.records = list(records)
        self.transform = build_transform(image_size, train)

    def __len__(self) -> int:
        return len(self.records)

    def __getitem__(self, index: int):
        record = self.records[index]
        path = record["path"]
        try:
            with Image.open(path) as image:
                image = image.convert("RGB")
                tensor = self.transform(image)
        except Exception as error:
            raise RuntimeError(
                "Could not read image {}: {}".format(path, error)
            ) from error
        return tensor, int(record["label"])


def binary_metrics(labels, probabilities, threshold: float) -> Dict[str, Any]:
    """Metrics for fire (positive class = 1) at one probability threshold."""
    labels_array = np.asarray(labels, dtype=np.int64)
    probabilities_array = np.asarray(probabilities, dtype=np.float64)
    if labels_array.shape != probabilities_array.shape:
        raise ValueError("labels and probabilities must have the same shape.")
    samples = int(labels_array.size)
    predicted = probabilities_array >= float(threshold)
    positive = labels_array == 1

    tp = int(np.sum(predicted & positive))
    fp = int(np.sum(predicted & ~positive))
    tn = int(np.sum(~predicted & ~positive))
    fn = int(np.sum(~predicted & positive))

    precision = tp / (tp + fp) if (tp + fp) else 0.0
    recall = tp / (tp + fn) if (tp + fn) else 0.0
    specificity = tn / (tn + fp) if (tn + fp) else 0.0
    accuracy = (tp + tn) / samples if samples else 0.0
    f1 = (
        2.0 * precision * recall / (precision + recall)
        if (precision + recall)
        else 0.0
    )
    return {
        "threshold": float(threshold),
        "samples": samples,
        "tp": tp,
        "fp": fp,
        "tn": tn,
        "fn": fn,
        "accuracy": float(accuracy),
        "precision": float(precision),
        "recall": float(recall),
        "f1": float(f1),
        "specificity": float(specificity),
        "false_positive_rate": float(1.0 - specificity),
        "false_negative_rate": float(1.0 - recall),
        "balanced_accuracy": float((recall + specificity) / 2.0),
    }


def find_best_threshold(labels, probabilities) -> Tuple[float, Dict[str, Any]]:
    """Choose a threshold on validation data by F1, then precision, then value.

    The 0.05 steps and the tie-breaking are deterministic.  Use validation data
    for this choice; do not tune the threshold on the test split.
    """
    best_threshold = 0.5
    best_metrics = binary_metrics(labels, probabilities, best_threshold)
    best_key = (-1.0, -1.0, -1.0)
    for step in range(1, 20):
        threshold = step * 0.05
        metrics = binary_metrics(labels, probabilities, threshold)
        key = (metrics["f1"], metrics["precision"], threshold)
        if key > best_key:
            best_key = key
            best_threshold = threshold
            best_metrics = metrics
    return best_threshold, best_metrics


@torch.no_grad()
def predict_probabilities(
    model,
    loader,
    device: torch.device,
    fire_index: int = FIRE_INDEX,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return (labels, fire probabilities) for every batch in a DataLoader."""
    model.eval()
    labels_out: List[np.ndarray] = []
    probabilities_out: List[np.ndarray] = []
    for images, labels in loader:
        images = images.to(device)
        logits = model(images)
        probabilities = torch.softmax(logits, dim=1)[:, fire_index]
        labels_out.append(labels.numpy())
        probabilities_out.append(probabilities.detach().cpu().numpy())
    if not labels_out:
        return (
            np.empty((0,), dtype=np.int64),
            np.empty((0,), dtype=np.float64),
        )
    return np.concatenate(labels_out), np.concatenate(probabilities_out)


def load_checkpoint(path, device: torch.device) -> Dict[str, Any]:
    checkpoint_path = Path(path)
    if not checkpoint_path.is_file():
        raise FileNotFoundError(
            "Checkpoint not found: {}".format(checkpoint_path)
        )
    return torch.load(
        checkpoint_path, map_location=device, weights_only=True
    )


def model_from_checkpoint(checkpoint: Dict[str, Any], device: torch.device):
    model = build_model(
        arch=checkpoint.get("arch", "mobilenet_v3_small"),
        num_classes=int(checkpoint.get("num_classes", 2)),
        pretrained=False,
    )
    model.load_state_dict(checkpoint["state_dict"])
    model.to(device)
    model.eval()
    return model


def fire_index_from_checkpoint(checkpoint: Dict[str, Any]) -> int:
    class_names = list(checkpoint.get("class_names", CLASS_NAMES))
    try:
        return class_names.index("fire")
    except ValueError as error:
        raise SystemExit(
            "Checkpoint class names {} contain no 'fire' class.".format(
                class_names
            )
        ) from error
