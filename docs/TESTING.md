# Visual testing (updated 2026-10-05)

The notes below are the October 2026 laptop viewer record. The flight computer
is a Raspberry Pi Zero 2 W (`arm64`) running `dtr-camera-lab.service`. Where a
paragraph names the original Pi Zero W, that measurement was on the ARMv6 board.

## Shape known, color unknown

The crop viewer keeps strong shape-only evidence on screen in purple, labeled
`square, color ?` (or circle/triangle), and counts it separately as "Tentative shape-only".
The observations table has separate columns for joint prediction, shape evidence, color
evidence and status. A tentative result is not accepted, and an unknown color is never
assumed to be orange. Duplicate suppression and model thresholds still apply. Stop clears the
tentative count. Refresh an open viewer tab to pick up the interface. The teacher checkpoints
and the 12-candidate processing budget did not change for this viewer pass.

## Local viewer with included models

Run `make webcam` from the repository root to launch `webcam_app.py` with the
committed `models/v1.1.0/{goal,balloon}/student.float.tflite` flight pair. The
examples below document an older teacher-backed viewer that needs local research
outputs and are not a fresh-clone default. Keep the service bound to localhost and
use your browser's camera permission on the same computer. The former private proxy
setup is not a public access route and is omitted from this guide.

## Current state and how to launch

Both orange and yellow goals are required. The small-region follow-up was
rejected because of triangle regressions. It does not change the viewer and
does not fix orange detection.

The follow-up goal-stage audit found that small-target localization is the main
reason orange goals fail in that study. The experimental changes from that
audit were rejected, and the viewer described below is unchanged by them.

As of the latest 2026-10-05 update, the viewer defaults to the balloon component filter, with the
same teachers, HSV ranges, 12-candidate budgets and duplicate suppression. Balloon
precision/recall is now 77.8%/81.8%, and goal is 72.3%/54.6%. The history below keeps the
earlier stages. The rejected orange-mask and rim experiments are not defaults.

We are keeping OpenCV for now. It gives cheap color segmentation and candidate boxes, while
MobileNetV4 is a crop classifier and cannot find full-frame targets on its own. What changed is
our proposal algorithm. We did not switch to a detector that has never been measured on the
original Pi Zero W. This architecture still needs a localization step in front
of the crop classifier.

From the project root, in the installed environment:

```bash
.venv/bin/python webcam_app.py --allow-unvalidated
```

Open http://127.0.0.1:8765 on the computer running the server. The defaults now load both real
proposal-adapted V10 `.keras` teachers, not the older synthetic students. To use your conda
installation, activate its compatible project environment and run
`python webcam_app.py --allow-unvalidated`. That computer needs the code and both
`runs/{balloon,goal}-proposals-20261005/teacher.{keras,json}` pairs. Nothing was synced to the
MacBook or installed on the Pi as part of this change.

1. Select Balloon or Goal.
2. Test image → Choose File accepts JPEG/PNG/WebP up to 15 MB. It analyzes the image once and
   needs no camera permission. Use a train/validation arena image, not the reserved Highbay test
   images.
3. Change the task and click Analyze image to rerun on the same image.
4. Or click Start camera, grant permission yourself, and hold up a real balloon or goal.
5. Check the colored boxes, class scores, mask, table and processing time. Stop releases the
   camera and clears the frame. Images stay in memory and the viewer does not record them.
6. Before pressing Stop, click Download annotated image (below the main view) or Download color
   mask (below the mask). These save PNGs on your device (960x720 annotated, 320x240 mask) named
   with the task, source mode, UTC timestamp and frame number. A still-image pair shares the same
   filename prefix. During live updates each click saves whatever result is on screen at that
   moment, so clicks at different times can capture different frames. Downloads do not add any
   server-side recording. Stop or a task change clears the result and disables downloads.

Download regression check: six PNGs from the goal and balloon image flows on desktop and mobile
matched the displayed canvas/mask bytes and dimensions exactly. The disabled states before a
result, after task changes and after Stop all behaved correctly, with no console errors or
viewport overflow. This used saved validation images, not a physical camera, and is not an
accuracy test.

The synthetic Demo only exercises the UI plumbing. A class score above 0.8 is not a calibrated
probability, a confirmed target, or permission to fly. IDs are still simple IoU display tracks.

## Changes

- Widened the blue-purple and reflective green ranges and added reddish-orange hue wraparound.
- Removed the destructive opening step so thin rims and small targets survive; proposals use both
  raw and closed masks.
- Split color groups, ranked compact contours, and shared the budget across colors.
- Up to 12 candidates, up from 3. This is an offboard research budget, not Pi timing.
- Detection boxes stay tight. Classification crops separately get 12% context padding.
- All teacher crops in a frame run in one bounded batch. The student fallback still predicts
  serially.
- The viewer accepts still images, defaults to the real teachers, and shows the current candidate
  budget.

Opening erodes and then dilates; closing does the reverse. See the
[OpenCV reference](https://docs.opencv.org/4.x/d9/d61/tutorial_py_morphological_ops.html).

## Proposal coverage

This table measures whether a proposal box lands on the target, not end-to-end detection
accuracy. It uses the same 595 validation frames and IoU>=0.5. The data is the public arena set,
not independent Pi recordings. We used the validation set during development, so these are
development numbers; the test set was not touched. The comparison changes both the algorithm and
the budget, and separates boxes from crop padding, so it is not a same-compute comparison. The
final 3-candidate receipts are kept as well.

| Target | Previous, 3 candidates | Revised, 12 candidates |
|---|---:|---:|
| Green balloon | 49.2% | 79.5% |
| Purple balloon | 21.5% | 96.3% |
| Orange circle | 0.0% | 30.4% |
| Orange square | 1.5% | 27.5% |
| Orange triangle | 0.0% | 49.3% |
| Yellow circle | 23.3% | 98.7% |
| Yellow square | 75.3% | 94.5% |
| Yellow triangle | 0.0% | 89.1% |

## Full-frame check

We ran the two unchanged real-data teachers on the proposals from all 595 validation frames.
A detection is accepted at threshold 0.8 and matched one-to-one to a same-class box at IoU>=0.5.
Duplicates and wrong locations or classes count as false positives. Predictions overlapping the
generic uncolored Balloon annotations are ignored when scoring balloons. Missing upstream labels
may also inflate the false-positive count. This is not mAP and not an independent final test.

| Task | True detections | False detections | Precision | Recall |
|---|---:|---:|---:|---:|
| Balloon | 529 | 1,474 | 26.4% | 81.6% |
| Goal | 578 | 1,025 | 36.1% | 48.7% |

Correction (2026-10-05): the earlier text and table added up the goal true detections as 678.
The per-class receipt totals 578. The underlying results did not change.

False positives are still frequent. High accuracy on annotated crops did not carry over to
arbitrary proposals, so these models should not be distilled or deployed as an autonomous capture
system. The proposal-adaptation work below addresses some of these errors. Keep the held-out test
separate until the choices are fixed.

On the local M4 Max with Metal, median/p95 processing was 61/100 ms for balloon and 39/67 ms for
goal. These include warmup, exclude camera and transport, and were measured with other local
processes running. They say nothing about the Pi or the MacBook and are not a controlled latency
measurement. No flight commands were sent.

Receipts are under `data/roboflow-dtr-v10-grouped/`:

- `proposal-validation.json`: original baseline.
- `proposal-v2-final-validation-{3,12}.json`: final candidate coverage at each budget.
- `full-frame-validation-v2.json`: per-class metrics and per-frame accepted detections.
- The intermediate proposal receipts are development attempts, not final results.

To reproduce that October 2026 baseline from a `v1.0.0` tag checkout (with the
grouped Roboflow V10 dataset under `data/roboflow-dtr-v10-grouped/coco`), using
fresh output names:

```bash
.venv/bin/python scripts/evaluate_dtr_proposals.py \
  --source data/roboflow-dtr-v10-grouped/coco --limit 12 --output /tmp/dtr-proposals.json
.venv/bin/python scripts/evaluate_dtr_frames.py --output /tmp/dtr-frames.json
make test
```

## Verification

### Proposal-adapted teachers (2026-10-05)

Both teachers were warm-started from the original real-data models, learned heads included. The
new training examples match the crop geometry the runtime produces from proposals. See
[training and label-review policy](TRAINING.md#proposal-adaptation-2026-10-05). For this
comparison we did not change the proposals, the 0.8 acceptance threshold, the frame resolution or
the validation labels. Full-frame metrics use the same 595 frames and the one-to-one IoU>=0.5 rule.

| Task | Precision before → after | Recall before → after | F1 before → after | False detections before → after |
|---|---:|---:|---:|---:|
| Balloon | 26.4% → 42.6% | 81.6% → 81.8% | 39.9% → 56.0% | 1,474 → 715 |
| Goal | 36.1% → 48.0% | 48.7% → 54.8% | 41.4% → 51.2% | 1,025 → 706 |

We selected these for offboard research testing only, not deployment. The overall gains are not
uniform across classes. Orange-circle recall fell from 22.0% to 17.2% and yellow-square recall
from 91.4% to 88.2%. Yellow-circle precision fell from 54.0% to 46.5%. Yellow-triangle recall rose
from 35.3% to 88.2%, but its precision dropped from 79.2% to 41.2%. Missing or wrong upstream
labels and repeated arena views limit how far these development numbers can be trusted.

After adaptation, accuracy on the original crop-validation set is 99.660% for balloon and 95.206%
for goal, against 99.915% and 96.447% before. Clean-crop accuracy went down slightly while
full-frame results improved, which is why clean-crop accuracy alone is not enough. Balloon picked
fine-tune epoch 2 and goal picked epoch 1. All six scheduled epochs ran for each task, and the
checkpoint with the lowest crop-validation loss was kept. No distillation or reserved-test
inference was run. Both original models can still be loaded with explicit viewer flags.

Receipts:

- `runs/{balloon,goal}-proposals-20261005/{report,provenance,teacher}.json`
- `data/dtr-proposals-reviewed-20261005/{balloon,goal}/review-receipt.json`
- `data/dtr-proposals-reviewed-20261005/full-frame-validation.json`
- `data/dtr-proposals-reviewed-20261005/comparison.json`
- `configs/proposal-negative-review-20261005.json` ties the automated review decisions to the
  review-queue checksums.

To reproduce that October 2026 teacher comparison from a `v1.0.0` tag checkout (with
local teacher checkpoints under `runs/` and grouped V10 data under `data/`):

```bash
.venv/bin/python scripts/evaluate_dtr_frames.py \
  --balloon-model runs/balloon-proposals-20261005/teacher.keras \
  --goal-model runs/goal-proposals-20261005/teacher.keras \
  --output /tmp/dtr-adapted-frames.json
.venv/bin/python scripts/compare_dtr_frames.py \
  --before data/roboflow-dtr-v10-grouped/full-frame-validation-v2.json \
  --after /tmp/dtr-adapted-frames.json --output /tmp/dtr-adapted-comparison.json
```

Next: improve orange-goal proposal coverage, look at the remaining full-frame false positives and
duplicates, and record real Pi-camera footage separately before distilling. On
2026-10-05 this viewer pass had not remeasured the original Pi Zero W (ARMv6),
live camera timing, or tracking. The later flight computer is the Zero 2 W.

Checks on 2026-10-05: Ruff and 41 tests passed (with the four existing TFLite warnings).
Playwright's command wrapper was not available, so we ran `scripts/check_viewer.mjs` with the
browser library that was already installed, without installing anything. Chromium confirmed both
selected checkpoint hashes through `/api/config`, real saved-image analysis for both tasks, masks,
observations, Stop and reanalysis on mobile. There were no console errors, no viewport overflow and
no camera activation, and responses kept `flight_commands: null` and deployment approval false. We
looked at the screenshots. Dense overlay labels still overlap around clusters of proposals; the
observation table is the readable view. This checks that the viewer works. It does not cover the
live camera, visual polish or tracking accuracy.

Browser evidence is in `output/playwright/viewer-1791177838422/` (report plus desktop and mobile
images). The new inference timings overlapped crop validation on this Mac, so they are not a
controlled speed comparison. No laptop sync, Pi installation, camera recording or flight commands.

### Duplicate suppression (2026-10-05)

The current viewer default is `v2` proposals, a 12-candidate budget, the same adapted teacher
weights, threshold 0.8 and the `nested` duplicate policy. No extra neural inference or retraining
was added. The "before" column is the proposal-adapted result above, not the original teachers.

| Task | Precision before → after | Recall before → after | F1 before → after | False detections before → after |
|---|---:|---:|---:|---:|
| Balloon | 42.6% → 44.4% | 81.8% → 81.8% | 56.0% → 57.6% | 715 → 663 |
| Goal | 48.0% → 72.3% | 54.8% → 54.6% | 51.2% → 62.2% | 706 → 249 |

This uses the same 595 development-validation frames, fixed teacher checksums, a fixed threshold
and the same target annotations. Goal true positives went from 651 to 649, losing one yellow
circle and one yellow square. All other per-class true-positive counts are unchanged. Upstream
labeling errors and correlated footage still limit these scores; they do not prove anything about
the competition.

How it works: among accepted predictions of the same class, if two boxes are nearly concentric,
the larger box is kept when the smaller one's area is at least 35% of the larger's and the smaller
is at least 90% contained. The centers must be within 15% of the larger box's width/height. Any
remaining same-class boxes go through confidence-ordered IoU>0.5 suppression. This keeps the outer
extent of a hoop instead of a high-confidence box on the inner rim. Real overlapping targets can
still get merged, and the heuristic does not give instance separation or usable goal-opening
geometry.

Every proposal is still auditable. `raw_accepted`, `suppressed`, `suppressed_by` (observation
index) and `rejection_reason` tell a duplicate rejection apart from a classifier rejection.
Suppression references always point to a final surviving candidate. The viewer table shows
"Duplicate suppressed", and the inspector counts accepted and suppressed boxes. Rejected boxes get
short IDs on the image to cut label clutter; the table keeps their full class and score. Display
tracks still follow candidate identities, not validated physical targets.

We tried orange-filter changes on training frames only. Across 208 sampled orange targets, the
original mask covers 151 at IoU>=0.5 with 12 candidates. Widening orange hue to 0–23 and lowering
minimum saturation to 25 covers only 7, because targets merge with warm-colored background
structures. Lowering saturation alone, with hue kept at 0–12, covers 151, with class tradeoffs and
no net gain. Both experimental profiles stay as opt-in audit settings and are not viewer defaults.
Their diagnostic 64-candidate results are not a deployment budget. Orange-goal coverage is not
fixed.

Retained evidence:

- `data/proposal-audit-20261005/report.json` and `missed-*.jpg`: original train audit.
- `data/proposal-audit-orange-{v3,low-sat}-20261005/report.json`: rejected mask experiments.
- `data/proposal-audit-20261005/full-frame-final.json` and `.vision.py`: final results and exact source snapshot.
- `data/proposal-audit-20261005/final-comparison.json`: fixed-teacher before/after comparison.
- `output/playwright/viewer-1791178826526/`: final desktop/mobile screenshots and browser receipt.

Ruff and 47 tests passed, with the four existing TFLite warnings. Browser checks used the
installed Playwright library because the CLI wrapper was not on PATH. We
confirmed both model hashes and the current profile/policy, plus visible suppression reasons,
masks, saved-image reanalysis and Stop, with no console errors, viewport overflow or camera
activation. We looked at the screenshots. That visual check caught rejected IDs covering accepted
labels, so accepted labels are now drawn last. That pass did not exercise a physical
camera or the Pi.

To reproduce that October 2026 duplicate-suppression ablation from a `v1.0.0` tag
checkout (with local teacher checkpoints under `runs/` and grouped V10 data):

```bash
.venv/bin/python scripts/evaluate_dtr_frames.py \
  --balloon-model runs/balloon-proposals-20261005/teacher.keras \
  --goal-model runs/goal-proposals-20261005/teacher.keras \
  --profile v2 --duplicate-policy nested --output /tmp/dtr-deduplicated.json
.venv/bin/python scripts/compare_dtr_frames.py \
  --before data/dtr-proposals-reviewed-20261005/full-frame-validation.json \
  --after /tmp/dtr-deduplicated.json --allow-vision-change \
  --output /tmp/dtr-deduplicated-comparison.json
```

For these ablations the comparison needs an explicit `--allow-vision-change`, and it still rejects
changed teacher hashes. Default comparisons require the vision source, profile and policy to be
unchanged. The reserved test, distillation, camera access, Pi installation and flight control were
not touched.

### Earlier viewer verification (2026-10-04)

- Ruff and 31 tests passed, with the four existing TFLite warnings. The tests cover thin rims,
  blue-purple balloons, color balancing, box/crop bounds, batch parity and limits, and the absence
  of flight commands.
- Browser QA ran in Chromium through the installed Playwright, at desktop 1440x1050 and mobile
  390x844. The browser plugin was unavailable and the bundled CLI wrapper failed
  (`playwright-cli: command not found`), so we used the installed Playwright library without
  installing browser dependencies.
- Flow: real teacher metadata → Goal → real image → masks/boxes/table → Balloon reanalysis →
  Stop → mobile image analysis. Page identity, nonblank UI, no error overlay, console health,
  screenshots and interactions all passed, with no viewport overflow. The physical camera was not
  activated.
- Temporary QA evidence: `/tmp/dtr-vision-qa.json`, `/tmp/dtr-vision-desktop.png`,
  `/tmp/dtr-vision-mobile.png`. The warmup frame is visibly slower than later frames.

## Resolution and FPS controls

The macOS web viewer asks for a 2592 × 1944 camera source and the selected FPS, but only as
preferences. The browser and camera can settle on a different mode, so check "Source dimensions"
and "Camera-reported FPS" rather than the requested values.

Uploaded images and webcam frames both go through an aspect-preserving ceiling of 2592 × 1944. A
5184 × 3888 source becomes exactly 2592 × 1944, and a 3840 × 2160 source becomes 2592 × 1458.
Smaller sources keep their size, since upscaling cannot create real 5 MP detail. This intermediate
image is then letterboxed into the existing 320 × 240 frame used for proposals and model-sized
crops. This change does not add a full-resolution proposal search. Letterboxing replaces the old
stretching for non-4:3 inputs, so earlier viewer results on those inputs are not directly
comparable.

Set "Processing FPS cap" while stopped: default 5, range 0.2–30. It limits how often frames are
sampled, not how long the model takes. Each tick waits for its response and rendering, waits out
whatever is left of the frame budget, and then samples the current source. There is no frame queue
and no catch-up batch. "Delivered FPS" is measured over recent result intervals (up to 20 results),
and individual intervals can vary with processing jitter. Still images are analyzed once and have
no FPS measurement.

The web viewer keeps using its selected checkpoints and simple IoU tracker. Setting an FPS does not
make it the Pi temporal runtime and does not simulate Pi latency, optics, exposure, sensor readout,
thermal conditions or power draw. Capture can run faster than processing. Track expiry is still
0.75 seconds, so very low FPS settings can lose IDs. No flight commands are emitted.

Validation for this change (2026-10-05):

- 210 Python tests passed and two were skipped; four Node frame-policy tests passed; Ruff passed.
- Playwright (Browser plugin unavailable), 1440 × 1050 desktop and 390 × 844 mobile: correct page,
  meaningful content, no framework overlay or app console errors, no mobile overflow.
- Large generated image: 5184 × 3888 → 2592 × 1944 → 320 × 240, with real server inference.
- Public validation image: 640 × 640 kept as is and letterboxed for real inference.
- Synthetic 1280 × 720 canvas camera: requested 2592 × 1944 at 3 FPS; the source stayed
  1280 × 720 and reported 30 FPS, with processing paced separately. The black letterbox bars were
  confirmed.
- Slow-response simulation: at 10 FPS selected with a 350 ms response delay, it delivered about
  2.72 FPS, with a minimum request interval of 363 ms and at most one request in flight. Stop
  prevented further requests. This tests the scheduler, not model or device performance.
- Physical webcam permission and mode negotiation, Safari, and Pi performance were not tested.

Run the policy checks with `make test-web-policy` (Node is only needed for these tests). The
optional `scripts/check_viewer.mjs` checks real-image UI and download behavior using an existing
Playwright installation. Browser screenshots from this change are in the temporary files
`/tmp/dtr-frame-budget-desktop.png` and `/tmp/dtr-frame-budget-mobile.png`.
