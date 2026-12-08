# Teacher-first training

These October 2026 commands use `dtr train-teacher` for teacher training.
Unlike the legacy `dtr train`, it never starts distillation, exports INT8, or
evaluates the test split on its own.
All commands below run from the project root in the installed Python 3.11 environment.

## Data

Update 2026-10-03: we have authorized Roboflow V10/V11 exports. V10 was audited and
prepared into `data/roboflow-dtr-v10-grouped/{balloon,goal}/manifest.json`, and both tasks
have all configured classes in every split. See [sources](DATA_SOURCES.md). The upstream random frame splits were replaced by inferred
filename groups/time blocks, a temporal guard and cross-split duplicate filtering. These are
NOT verified independent recording sessions. Representative target and background crops were
visually reviewed, not every annotation. Difficult real camera proposals and separately
recorded Pi footage still need to be added before qualification.

Rules: every configured class must occur in train, val and test. Keep recording sessions
disjoint. Don't tune on the test set. Synthetic data requires `--smoke` and only tests the
software. Crop accuracy alone cannot show full-frame proposal recall or tracking quality.

The EngDes2 `IMG_` filename family is not a training source. It is held out in
`configs/engdes2-development-family.json` for development evaluation. The frozen
v1.0.0 students (goal Context-16K FP32, 16,183 parameters; balloon Tiny-6K INT8,
6,131 parameters, green/purple classes) stay in `models/v1.0.0/`. New training
writes a new run directory. It does not overwrite those files.

## Current real-data teacher commands

```bash
dtr validate --config configs/balloon.json --manifest data/roboflow-dtr-v10-grouped/balloon/manifest.json
dtr train-teacher --config configs/balloon.json \
  --manifest data/roboflow-dtr-v10-grouped/balloon/manifest.json \
  --pretrained artifacts/pretrained/mobilenetv4_conv_small.keras \
  --output runs/balloon-dtr-v10-20261003

dtr validate --config configs/goal.json --manifest data/roboflow-dtr-v10-grouped/goal/manifest.json
dtr train-teacher --config configs/goal.json \
  --manifest data/roboflow-dtr-v10-grouped/goal/manifest.json \
  --pretrained artifacts/pretrained/mobilenetv4_conv_small.keras \
  --output runs/goal-dtr-v10-20261003
```

The verified ImageNet V4 backbone gets a new task head. Defaults: RGB 96x96, head Adam 1e-3
for up to 5 epochs, backbone Adam 1e-5 for up to 15 epochs, batch 16, BatchNorm frozen,
early-stopping patience 5. The config can override `head_lr`, `finetune_lr`, `patience` and
`min_delta`. These are starting settings; nobody has shown they are optimal. The final model
is the one with the lowest validation loss across both phases, which can be the head-only
model if fine-tuning is worse. Threshold 0.8 is provisional and not calibrated.

Use a new output directory for each experiment. The pretrained `.keras` needs its matching
parity/checksum `.json`. Training runs on the local Mac, not the Pi or a cloud GPU.

## Proposal adaptation (2026-10-05)

`--initial-teacher` warm-starts the complete existing teacher, including its learned
classifier. It can't be combined with `--pretrained`, which imports only a backbone and
creates a new classifier. The initial teacher's checksum, task, class order and input size
must match. Both paths keep epoch-boundary resume.

The reviewed adaptation manifests are
`data/dtr-proposals-reviewed-20261005/{balloon,goal}/manifest.json`.
Do not train on the raw `data/dtr-proposals-20261005/` candidates. Missing upstream
annotations make some of the supposed background crops actual targets, so those manifests
are quarantined. Automated visual review admitted only 161 balloon-task and 176 goal-task hard
negatives out of 256 inspected candidates per task. Each admitted negative gets four training
entries (oversampling, not four independent images). New positives use upstream IoU>=0.5
labels with representative visual inspection, not a complete human audit. One conflicting
goal training source was excluded. The original validation and test crop records are unchanged.

```bash
dtr train-teacher --config configs/balloon-proposals.json \
  --manifest data/dtr-proposals-reviewed-20261005/balloon/manifest.json \
  --initial-teacher runs/balloon-dtr-v10-20261003/teacher.keras \
  --output runs/balloon-proposals-20261005
dtr train-teacher --config configs/goal-proposals.json \
  --manifest data/dtr-proposals-reviewed-20261005/goal/manifest.json \
  --initial-teacher runs/goal-dtr-v10-20261003/teacher.keras \
  --output runs/goal-proposals-20261005
```

The fixed adaptation settings are two head-only epochs at 1e-4, up to four backbone epochs
at 5e-6, batch 32, frozen BatchNorm and patience three. Checkpoints are still picked by the
original crop-validation loss. Promotion also requires a full-frame validation comparison
with unchanged proposals and threshold; crop accuracy does not decide it. Repeating a run
needs a fresh output directory. There is no test inference or distillation in this step.

## Pause and resume

Add `--epoch-budget 1` to stop after one completed epoch for a first controlled check.
Resume with the same config, manifest, output directory and smoke flag (if it was used):

```bash
dtr train-teacher --config configs/balloon.json \
  --manifest data/roboflow-dtr-v10-grouped/balloon/manifest.json \
  --output runs/balloon-dtr-v10-20261003 --resume
```

Each completed epoch saves the model and optimizer, then atomically updates its state
pointer. Resume restores the last committed epoch, not a partial interrupted one. Optimizer
state is restored within a phase; switching phases deliberately creates a new optimizer.
The RNG/augmentation stream position is not restored, so a resumed run is not bitwise
identical to an uninterrupted one. Config, manifest checksum, TensorFlow/Keras versions and
checkpoint checksum must all match. Until the first checkpoint exists, the original
pretrained path is still needed. Completed runs can't be resumed, and concurrent writers to
the same run are refused.

A checkpoint is kept for every epoch, so leave disk space for several full models plus
optimizer states. `state.json` is the source of truth for checkpoint selection; an
interrupted CSV/TensorBoard update can lag behind it. To move a resumable run, copy the
whole run directory.

## Inspect and evaluate

`report.json` records completion and validation metrics. `validation.json` records per-crop
predictions, the confusion matrix, per-class precision/recall/F1, accepted errors and a
validation threshold sweep. Zero accepted predictions does not mean perfect accepted
precision. `teacher.keras` plus `teacher.json` are the inference pair.

```bash
dtr evaluate-teacher --run runs/balloon-dtr-v10-20261003 --split val \
  --output runs/balloon-dtr-v10-20261003/validation-review.json
```

Once the model and settings are chosen on validation only, run a separate held-out test:

```bash
dtr evaluate-teacher --run runs/balloon-dtr-v10-20261003 --split test \
  --output runs/balloon-dtr-v10-20261003/test-final.json
```

Evaluation refuses to overwrite its output. On another machine, pass `--manifest` with the
relocated manifest (same file checksum). The training report's `test_evaluated: false`
describes training itself; explicit evaluation writes a separate report and leaves it alone.
Neither evaluation nor a successful training run authorizes deployment or starts distillation.

## Visual inspection before distillation

[Current visual testing](TESTING.md) covers saved-image testing and full-frame comparisons.
The defaults now point to the proposal-adapted teachers; explicit original paths still work.

```bash
python webcam_app.py --allow-unvalidated \
  --balloon-model runs/balloon-proposals-20261005/teacher.keras \
  --goal-model runs/goal-proposals-20261005/teacher.keras
```

Open the local viewer, pick a task, and use Demo or explicitly start the camera. The header
identifies the V4 teacher. Boxes come from OpenCV candidates; the teacher classifies crops,
not the full image. IDs are simple display tracking, not flight navigation. The viewer does
not save footage or labels. The teacher in these commands runs on the development Mac.

Proposal coverage on the V10 validation frames still misses targets, especially
orange goals. The viewer is a debugging aid and does not show that training crop
accuracy carries over to full-frame detection. Distilling a classifier is no substitute for
fixing candidate coverage and collecting real proposal hard negatives.

## Synthetic smoke run (2026-09-29)

`runs/balloon-teacher-smoke-20260929` ran one head epoch, paused, resumed, then ran one
fine-tuning epoch. `runs/goal-teacher-smoke-20260929` ran both phases. Both used the actual
pretrained V4 implementation with synthetic fixture manifests, and neither started
distillation. They show the code runs, not useful DTR accuracy. Use their paths in the viewer
only for software inspection. They predate the real-data runs above.
