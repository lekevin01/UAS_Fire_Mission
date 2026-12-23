# RGB fire confirmation

The thermal detector finds a hot region. The RGB classifier answers the next
question: is there visible fire or smoke? This document sets up phase 1, a
binary fire/no-fire RGB baseline trained from **D-Fire** only.

D-Fire is a well-known, peer-reviewed fire/smoke detection dataset with both
annotated fire/smoke images and no-fire images, so the first baseline does not
need a second dataset or an indoor repack. Not connected yet: the mission, the
hotspot pause bridge, and the launcher still use thermal events only. This
phase has no bounding boxes, tracking, or localization yet.

## Where everything lives

Run commands from `~/Workspace/UAS_Fire_Mission`. All local ML files live under
`.ml/`, which `.gitignore` excludes:

```text
.ml/
  venv/       Python environment for this project
  cache/pip/  pip download cache (kept out of ~/.cache)
  data/
    raw/
      dfire/    extracted official D-Fire images and labels
    processed/  binary manifest and stats
  models/torch/ downloaded ImageNet weights
  runs/binary/ one folder per training run
```

Tracked code is in `scripts/ml/binary/`:

- `requirements.txt` — pinned CPU-only PyTorch and torchvision.
- `prepare_dataset.py` — scans D-Fire labels and writes the manifest.
- `train.py` — trains the classifier and selects a validation threshold.
- `evaluate.py` — reports metrics for a split.
- `common.py`, `manifest.py` — shared helpers.

The manifest stores paths to the extracted D-Fire images. Do not move or
delete `.ml/data/raw/dfire/` after building it.

## 1. Create the environment (one time)

```bash
cd ~/Workspace/UAS_Fire_Mission
python3 -m venv .ml/venv
source .ml/venv/bin/activate
mkdir -p .ml/cache/pip
export PIP_CACHE_DIR="$PWD/.ml/cache/pip"
python -m pip install --upgrade pip
python -m pip install -r scripts/ml/binary/requirements.txt
python -c "import torch, torchvision; print(torch.__version__, torchvision.__version__, 'cuda', torch.cuda.is_available())"
python -m pip freeze > .ml/requirements.lock
```

- A **venv** is a private folder of Python packages for this project. `source`
  runs the activation script in *this terminal*, so `python` and `pip` use
  `.ml/venv` instead of the system Python. The prompt changes to show
  `(.ml/venv)`. Run the `cd` and `source` lines again in every new terminal;
  `deactivate` leaves the venv.
- `-r` tells pip to read the exact package versions from
  `scripts/ml/binary/requirements.txt` (CPU-only `torch` and `torchvision`).
- The check should print versions ending in `+cpu` and `cuda False`. This
  laptop has no NVIDIA GPU, so CPU is expected.
- `pip freeze` records every installed version in `.ml/requirements.lock`.
- Nothing here uses `sudo`. If `python3 -m venv` says the venv module or
  ensurepip is missing, install `python3-venv` with apt and rerun the command.

## 2. Download D-Fire (one time)

Use only the **official D-Fire repository**:
https://github.com/gaia-solutions-on-demand/DFireDataset

Open its Download links section and download the images-and-labels archive
(or the official pre-split training/validation/test version). Do not use
Hugging Face mirrors, repacks, or random re-uploads. The official archive is
large (about 3 GB); verify the download finished before extracting.

Put the downloaded archive under `.ml/data/raw/dfire/`:

```bash
mkdir -p .ml/data/raw/dfire
```

After the browser download finishes, extract whatever archive is in that
folder:

```bash
for archive in .ml/data/raw/dfire/*.zip; do unzip -q "$archive" -d .ml/data/raw/dfire; done
```

- The official repository also has a training/validation/test link. Use that
  version if convenient: the preparation step uses dataset split folders when
  they exist.
- D-Fire normally has train and test only. If there is no `val` folder,
  `prepare_dataset.py` holds out 15% of the training pool for validation.
- `unzip -q` hides the file list and `-d` chooses the output folder.
- Read the repository's licensing section before use: the dataset record lists
  CC0 1.0, while images compiled from third-party public sources keep their
  original terms. Cite the authors (see the end of this file).

Check the extracted folder shapes:

```bash
find .ml/data/raw/dfire -maxdepth 3 -type d
```

Expected: `images/` and `labels/` folders for train (and test), with one image
and one matching `.txt` label file per image.

The next dataset, **FLAME 3**, is for the later paired RGB + radiometric
thermal stage. Use only its official IEEE Dataport page (see the end of this
file); do not download it for this first baseline.

## 3. Build the manifest

First scan the labels without writing anything:

```bash
python3 scripts/ml/binary/prepare_dataset.py \
  --dfire-root .ml/data/raw/dfire \
  --out .ml/data/processed/binary/manifest.jsonl \
  --dry-run
```

The baseline labels are:

- **positive (`label=1`)**: the YOLO label file contains at least one box
  (fire or smoke);
- **negative (`label=0`)**: the YOLO label file is empty.

The scan printout should show:

- a positive number of images with fire/smoke boxes,
- a positive number of empty-label images,
- `0 missing labels` (if images and labels were extracted together),
- both fire and no-fire counts for train and validation. D-Fire normally has
  no validation folder, so 15% of its training images are held out for that.

If the counts look wrong, fix the extraction before continuing. If those look
right, run the same command without `--dry-run`:

```bash
python3 scripts/ml/binary/prepare_dataset.py \
  --dfire-root .ml/data/raw/dfire \
  --out .ml/data/processed/binary/manifest.jsonl
```

This writes `manifest.jsonl` plus `manifest.stats.json`. Negatives are sampled
per split to match the number of positives, so the baseline is balanced.
Images are not copied.

Useful options:

| Option | Meaning |
| --- | --- |
| `--neg-per-pos N` | Negatives per positive image, per split; default 1.0. |
| `--val-fraction N` | Portion of train held out for validation when D-Fire has no val folder; default 0.15. |
| `--test-fraction N` | Portion of train held out for test when D-Fire has no test folder; default 0.15. |
| `--seed N` | Seed for held-out splits and negative sampling; default 42. |
| `--dry-run` | Print counts and warnings without writing files. |

## 4. Train the classifier

`train.py` reads `.ml/data/processed/binary/manifest.jsonl` by default;
`evaluate.py` reuses the manifest path recorded in the checkpoint.

First do a small smoke run. This checks that images load, the model builds, and
a checkpoint is saved:

```bash
python3 scripts/ml/binary/train.py \
  --run-dir .ml/runs/binary/smoke \
  --epochs 1 --limit-train 100 --limit-val 50 --image-size 160
```

The first training run downloads MobileNetV3-Small ImageNet weights (about
10 MB) into `.ml/models/torch/`. Add `--no-pretrained` to skip that download
and train from scratch.

Then run the baseline:

```bash
python3 scripts/ml/binary/train.py \
  --run-dir .ml/runs/binary/baseline \
  --epochs 5 --image-size 224 --batch-size 32
```

- `--limit-train` and `--limit-val` cap each class, not the total. Use them
  only for smoke tests.
- Training is CPU-only and the full run can take a while. Start with the smoke
  run. A run directory must be new or empty; use a new name or add
  `--overwrite` to reuse one.
- The model is MobileNetV3-Small with its final layer replaced by two outputs
  (`no_fire`, `fire`). Training resizes the whole frame, uses horizontal flips
  and mild color jitter, and minimizes cross-entropy.
- The best epoch is selected by validation F1 at probability 0.5. After
  training, the threshold with the best validation F1 is saved in `best.pt`.
  The test split is not used for either choice.
- Each run writes `config.json`, `history.json`, and `best.pt`.

Useful options:

| Option | Meaning |
| --- | --- |
| `--epochs N` | Training epochs; default 5. |
| `--image-size N` | Square model input; default 224. |
| `--batch-size N` | Images per batch; default 32. |
| `--lr X` | AdamW learning rate; default 0.0003. |
| `--arch NAME` | `mobilenet_v3_small` (default) or `resnet18`. |
| `--no-pretrained` | Do not use/download ImageNet weights. |
| `--device auto\|cpu\|cuda` | Device; `auto` uses CUDA only if available. |

## 5. Evaluate

```bash
python3 scripts/ml/binary/evaluate.py \
  --checkpoint .ml/runs/binary/baseline/best.pt \
  --split test
```

This prints accuracy, fire precision, fire recall, F1, specificity, false
positive/negative rates, the confusion matrix, and a per-source breakdown. It
writes `eval_test.json` next to `best.pt`.

To inspect how the threshold trades false alarms against missed fire, look at
validation only:

```bash
python3 scripts/ml/binary/evaluate.py \
  --checkpoint .ml/runs/binary/baseline/best.pt \
  --split val --sweep
```

Fire/smoke is the positive class. Of the frames called fire, precision is the
fraction that really had fire/smoke; recall is the fraction of real fire/smoke
frames that were called fire. A higher threshold usually lowers false alarms
and recall. The checkpoint threshold was chosen on validation, so do not tune
it on test.

## What this baseline can and cannot tell you

This is a pipeline check, not field performance:

- Both classes come from D-Fire, but D-Fire contains varied real scenes (its
  own surveillance cameras, web images, and third-party public data). The
  model can still learn scene/source cues instead of fire; a single random
  split does not prove it will work in your room.
- Positive images include smoke-only images as well as flames. The binary
  result is therefore "fire/smoke" versus "no fire/smoke"; separate fire-only
  and smoke-only metrics come later.
- The whole frame is resized to a square. A small flame may be lost; bounding
  boxes and crop-based confirmation come with the YOLO/tracking phase.
- There is no fire location, multi-fire ID, or geographic/local position yet.
- Add a **local room test set** (including warm objects, lamps, screens, red
  objects, and people) before trusting the classifier.

## Next stages

1. Review baseline numbers and add a cross-dataset check with **FLAME 3**
   (official IEEE Dataport; RGB and paired radiometric thermal) and with local
   room negatives.
2. Fine-tune a YOLO detector (requires the `ultralytics` package; ask before
   installing it) for fire/smoke boxes and multiple fires.
3. Track boxes across frames (for example ByteTrack) and assign persistent
   fire IDs for multi-fire logging.
4. Localize detections: requires RGB camera intrinsics/mounting calibration,
   vehicle pose and altitude, and thermal-to-RGB association. Then log one
   record per fire.
5. Connect the thermal event to an RGB confirmation result and only then to
   the mission/launcher.

## Data sources and licenses

- **D-Fire**: Venâncio, P. V. A. B., Lisboa, A. C., & Barbosa, A. V. (2022).
  An automatic fire detection system based on deep convolutional neural
  networks for low-power, resource-constrained devices. *Neural Computing and
  Applications*. Dataset repository:
  https://github.com/gaia-solutions-on-demand/DFireDataset. Cite the dataset
  paper and follow the repository's licensing/attribution notes, including
  third-party image terms.
- **FLAME 3** (later stage only): *FLAME 3: Radiometric Thermal UAV Imagery
  for Wildfire Management*. Official dataset page:
  https://ieee-dataport.org/open-access/flame-3-radiometric-thermal-uav-imagery-wildfire-management
  Paper: https://arxiv.org/abs/2412.02831. Check the official page for the
  current license/size before downloading.

No unofficial mirrors or repacked datasets are used in this phase.
