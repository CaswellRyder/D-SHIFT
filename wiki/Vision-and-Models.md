# Vision and Models

The Pi has to find two kinds of targets in a well-lit high-bay arena: green and purple
game balloons, and orange and yellow goals (circle, square and point-down triangle
hoops). It has one Zero 2 W and no accelerator, so the detector is a hybrid: cheap
color geometry finds candidate regions, and very small neural classifiers decide what
each region is. A per-frame color tracker keeps the target position current between
the slower neural searches.

Source: `src/dtr/flight.py`, `src/dtr/flight_pipeline.py`, `src/dtr/search_worker.py`,
`src/dtr/vision.py`, `src/dtr/goal_square.py`, `src/dtr/runtime.py`,
`src/dtr/native_tflite.py`.

## Camera input

| Setting | Value |
| --- | --- |
| Sensor mode | 1296x972, 2x2 binned (keeps the full field of view) |
| Processing size | 320x240 RGB |
| Frame rate | 20 FPS |
| Rotation | 180 degrees (camera is mounted upside down) |
| Lens | 120 degree diagonal fisheye (about 96 x 72 degrees at 4:3) |

The binned mode was picked after a mode study on the Pi: the full sensor mode tops out
at 15 FPS, and the 640x480 mode crops the field of view and has jittery frame timing.

## Detection pipeline

```mermaid
flowchart TB
    F["320x240 frame"] --> T["ColorTracker.update<br/>HSV window around each track<br/>every frame"]
    F --> S{"SearchWorker idle?"}
    S -- yes --> W["Child process (nice)<br/>1. HSV masks and contour proposals<br/>2. 64x64 crops<br/>3. TFLite classifier, threshold 0.8"]
    W -- "detections + capture time<br/>(about 0.4 to 0.8 s later)" --> M["ColorTracker.merge<br/>match by where each track was<br/>at the frame's capture time"]
    T --> MI["Mission.step"]
    M --> MI
    MI --> OUT["Guidance message<br/>cmd, phase, target vector"]
```

### 1. Region proposals (OpenCV)

`vision.proposals()` and `goal_square.find_goals()` build HSV masks for the colors that
matter in the current phase, use both the raw and morphologically closed mask so thin
goal rims survive, and rank compact contours. Goal proposals are also tested for shape:
corner count, fill ratio, circularity, parallel edges, and fit inside the smallest
enclosing triangle (point-down triangles often lose their tips to blur at range).

Proposals are ranked so the most useful ones are classified first. Goals are ranked
by estimated range using the known outer size of each hoop. The flight search sends at
most **4 crops** per phase to the classifier (`DEFAULT_BALLOON_LIMIT = 4`,
`DEFAULT_MAX_CROPS = 4`).

### 2. Crop classifiers (TFLite)

Each crop is resized to **64x64 RGB** (Pillow bilinear stretch) and classified. A
detection is kept at softmax score **0.8** or higher, then duplicate and nested-rim
suppression removes repeats.

| Model | Release | Classes | Format | Size | Parameters |
| --- | --- | --- | --- | ---: | ---: |
| Balloon student (flight default) | `v1.1.0` | background, green_balloon, purple_balloon | float32 (also INT8 `21,888 B`) | 66,000 bytes | 15,667 |
| Goal student (flight default) | `v1.1.0` / `v1.0.0` | background + 6 orange/yellow hoop shapes | float32 (also INT8 `22,512 B`) | 68,064 bytes | 16,183 |
| Balloon student (initial baseline) | `v1.0.0` | background, green_balloon, purple_balloon | INT8 (integer-only verified) | 10,640 bytes | 6,131 |

The December Pi Zero 2 W flight pair (also used by `make webcam`) is the `v1.1.0`
Context-16K float32 pair (`66,000 B` balloon + `68,064 B` goal).

Both students were trained by **knowledge distillation**. A teacher built on the
pretrained MobileNetV4 Conv-Small backbone was fine-tuned at 96x96 on reviewed arena
crops, and the tiny student was fitted to the teacher's outputs and exported to
TFLite. The INT8 balloon model was calibrated on 500 training crops.

### 3. ColorTracker

Running the neural search on every frame is not possible, so `ColorTracker` updates
each track every frame by searching a window around its predicted position (velocity
times elapsed time) in the HSV mask for that label. Key rules:

- A track that misses more than 4 frames, or goes 2.5 s without a full-search
  confirmation, is dropped.
- A box that grows more than 1.6x in one hit is treated as clutter, not approach.
- A hit far from the prediction (more than half a target size) keeps tracking but
  requires a fresh full-search confirmation before the mission trusts it again.
- At most 6 tracks are kept.

When a late search result arrives, `merge()` matches each detection against the box
the track had **at the frame's capture time** (`Track.box_at`), not where it is now.
This is what lets a 0.5 s-old result update a target that has since moved.

### 4. SearchWorker subprocess and sparse-frame / multi-resolution design

Running full-frame detection on every frame does not fit on a Pi Zero. D-SHIFT varies
both **spatial resolution** (across a 35,000x pixel range) and **temporal sampling
density** so every stage processes only the pixels it needs:

| Stage | Resolution / pixels | Rate | Role |
| --- | --- | --- | --- |
| OV5647 sensor readout | `1296x972` 2x2 binned (`1.26M px`, vs `5.04M` full) | 20 FPS | Full 120 deg FOV without starving CPU (`40 FPS` nearly doubled search cost) |
| Search stream | `320x240` RGB (`76.8K px`) | Sparse async | ISP downscale; active mission phase only (balloon or goal) |
| Paired-res detail crops (`detail_vision.py`) | `320x240` scan -> `640x480` source crop (`307K px`) | Opt-in research | Preserves high-detail crop pixels without 4x search cost |
| Stride-2 sparse search (`recovery` / `pixel2`) | `160x120` effective (`19.2K px`, `rgb[::2, ::2]`) | Oct 12 stepping stone | Cut live search from `173 ms` to `27.4 ms` (`3.30 -> 5.01 -> 6.65 FPS`) |
| CNN crop classifier | `64x64` RGB (`4.1K px`, max 4 ranked crops) | Sparse async | Frozen TFLite CNN (`23.6 ms` ARMv6 -> `1.62 ms` ARM64 1-thread) |
| Adaptive local ROI tracker (`ColorTracker`) | `~48x48` window (`~2.3K px`, `2.5x` target, expands on misses) | Every frame (20 Hz) | `~1.5 ms/frame` predicted-position HSV tracking with `<=1.6x` clutter cap |
| Temporal signature (`TemporalVision`) | `12x12` RGB L1 patch (`144 px`, `cv2.NORM_L1`) | Earlier scheduler | Change detection + half-res template tracking; cut neural calls 80.9% |

`SearchWorker` runs the sparse full-frame proposal and classifier step in a separate
process so the per-frame ROI tracker never waits:

- The latest frame is copied into a zero-copy `SharedMemory` buffer (`240 x 320 x 3`
  bytes); intermediate frames while the worker is busy are dropped (no backlog queue).
- The child runs at reduced priority (`nice 19` by default; the Zero 2 W service uses
  `--search-niceness 10`). The kernel preempts it whenever the tracker has a frame.
- `submit()` refuses while the child is busy and `poll()` never blocks.
- Late search results fuse into each track's 40-frame ring buffer via
  `Track.box_at(frame_time)` (IoU `>= 0.3`, size ratio `<= 1.5x`), so a result that
  arrives 68-770 ms after capture updates the right moving object without overwriting
  newer state. `FAN_ON` and `ENTER` enforce `age_ms < 800 ms` and size continuity.
- The child loads and warms up both interpreters before reporting ready (cold start on
  single-core Zero W dropped from ~5 s to 0.9 s). On Linux it launches from a
  `forkserver`, never a plain `fork`, because the parent already runs OpenCV, libcamera
  and HTTP threads. If the child dies, `poll()` restarts it in the background.

![Sparse-frame and multi-resolution vision pipeline](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/sparse-multires-pipeline.png)

The flight service pins threads to keep the Zero 2 W predictable:
`DTR_CV_THREADS=1`, `DTR_TFLITE_THREADS=1`, `OMP_NUM_THREADS=1`,
`OPENBLAS_NUM_THREADS=1`, `MALLOC_ARENA_MAX=2`.

### Measured throughput

On the original single-core Pi Zero W (Oct 15, 3-shape goal search, 4 balloon crops,
I2C sending on):

| Board and phase | Tracker rate | Full search latency | Max frame gap |
| --- | ---: | ---: | ---: |
| Pi Zero W (ARMv6), goal | 19.7 FPS | 360 ms median / 500 ms p90 | 95 ms |
| Pi Zero W (ARMv6), balloon (4 crops) | 19.9 FPS | 800 ms median / 820 ms p90 | 103 ms |
| Pi Zero 2 W (ARM64), 595-image goal replay | 20.0 FPS live | 33.1 ms median / 45.6 ms p95 | n/a |
| Pi Zero 2 W (ARM64), 595-image balloon replay | 20.0 FPS live | 48.2 ms median / 60.5 ms p95 | n/a |
| Pi Zero 2 W (ARM64), 10-min live soak (8,654 searches) | 20.02 FPS median | 68.4 ms median / 99.9 ms max refresh | 68.7 ms |

Moving the search into its own process cut the longest gap between tracker updates on
the single-core Zero W from about 650 ms to under 105 ms. Moving to the quad-core
Zero 2 W with the custom ARM64 TFLite library dropped single-crop latency from
63.82 ms (stock ARMv6) and 23.64 ms (rebuilt ARMv6) down to **1.62 ms** on 1 thread
(1 thread beat 2-4 threads by ~35% because thread sync cost outweighs a 16K CNN). See
[[Semester Evolution and Performance|Semester-Evolution-and-Performance]] for the full
progression and use `scripts/pi_zero2_resource_probe.py` to re-measure on your board.

![Onboard inference and search latency progression from Oct to Dec 2026](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/semester-inference-latency.png)

## Model releases: `models/v1.1.0/` and `models/v1.0.0/`

All 30 committed files under `models/v1.0.0/` remain byte-for-byte identical to the
original `v1.0.0` Git tag (`git diff v1.0.0 HEAD -- models/v1.0.0/` is empty).
`models/v1.1.0/` ships the exact model pair deployed on the Raspberry Pi Zero 2 W in
December 2026: the October 12 Context-16K FP32/INT8 green/purple balloon classifier
(`3339fd68...`, trained with EngDes2 red/blue drone crops as background hard negatives,
**99.59%** crop validation accuracy across 1,478 crops) alongside the byte-identical
`v1.0.0` Context-16K goal classifier (`147671bb...`, **98.31%** crop validation
accuracy across 1,773 crops).

Full releases including the 96x96 MobileNetV4-Conv-Small Keras teacher checkpoints,
cross-compiled ARMv6 and ARM64 TensorFlow Lite `v2.20.0` C libraries, and the cleaned
CC BY 4.0 grouped dataset are published on Hugging Face Hub:

- **Models & runtimes:** [CaswellRyder/d-shift-models](https://huggingface.co/CaswellRyder/d-shift-models)
- **Cleaned grouped dataset:** [CaswellRyder/d-shift-dtr-vision](https://huggingface.co/datasets/CaswellRyder/d-shift-dtr-vision)

| File | Purpose |
| --- | --- |
| `manifest.json` | SHA-256 and byte count for every model and evidence file, plus SHA-256 of the 105 source files that produced them |
| `lineage.json` | Training lineage from teacher to student |
| `balloon/`, `goal/` | `student.*.tflite`, the matching `.json` metadata, `student.keras`, `epochs.csv`, `report.json`, `provenance.json` |
| `evidence/` | Installed vs rebuilt crop and replay comparisons, camera and paced comparisons, runtime build record |

Each model's `.json` metadata records input size, color order, pixel range,
normalization, quantization parameters, output type, threshold, checksum, teacher
checksum and training manifest checksum. `src/dtr/runtime.py` always verifies the
file SHA-256 and metadata schema; `--allow-unvalidated` bypasses only the
`deployment_approved: false` gate.

Validation results from `report.json`:

| Model | Release | Validation samples | Accuracy (float) | Accuracy (INT8) |
| --- | --- | ---: | ---: | ---: |
| Balloon (Context-16K, red/blue drone negatives) | `v1.1.0` | 1,478 crops | 99.59% | 99.59% |
| Goal (Context-16K) | `v1.1.0` / `v1.0.0` | 1,773 crops | 98.31% | 98.31% |
| Balloon (Tiny-6K initial baseline) | `v1.0.0` | 1,178 crops | 99.41% | 99.41% |

These are crop-level numbers on a validation split we also used during development.
They are not full-frame detection rates and not a held-out field test. Both reports
are marked `INTEGRATION_CANDIDATE_UNVALIDATED`.

![Goal accuracy progression and shipped v1.0.0 distillation learning curves](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/semester-model-accuracy.png)

Check the release before deploying:

```sh
python3 scripts/verify_current_models.py
uv run --locked python scripts/verify_current_models.py --smoke
```

### Runtime on the Pi

The Pi does not install Python TensorFlow. `src/dtr/runtime.py` tries `tflite_runtime`,
then TensorFlow, then `native_tflite`, a small ctypes adapter for the TensorFlow Lite C
library pointed to by `DTR_TFLITE_LIBRARY`. The arm64 library is built from TensorFlow
v2.20.0 with `scripts/tflite_rebuild/build-arm64.sh`, and
`scripts/tflite_rebuild/verify_parity.py` checks that its outputs match the reference
build.

## Monocular geometry

The target vector sent to the ESP32 (`yaw_deg`, `elev_m`, `travel_m`) comes from a single
camera, a lens model and the known physical size of each target.

### Target sizes (`configs/target_sizes.json`)

| Label | Width (m) | Height (m) | Shape |
| --- | --- | --- | --- |
| `green_balloon`, `purple_balloon` | 0.406 | 0.457 | round |
| `orange_circle`, `yellow_circle` | 1.130 | 1.130 | circle |
| `orange_square`, `yellow_square` | 1.168 | 1.168 | square |
| `orange_triangle`, `yellow_triangle` | 1.613 | 1.397 | triangle |

Range comes from the ratio of physical size to pixel size. For goals,
`relative_range()` uses the less foreshortened axis so a hoop seen at an angle does not
look farther away than it is. For balloons, a specular highlight on top often drops out
of the color mask, so the code takes the larger of the box height and the width scaled
by the balloon's known aspect ratio.

### Lens model (`src/dtr/lens.py`)

- **Default:** `LensModel.ideal_equidistant()`, an equidistant fisheye with 120 degrees
  across the diagonal. Telemetry marks this as `ideal_equidistant_estimate`.
- **Calibrated:** pass `--lens-calibration` with a JSON produced by
  `scripts/calibrate_lens.py` (OpenCV fisheye model). The reference fit used 234
  checkerboard views (7 x 4 inner corners, 30.75 mm squares) at 320x240 with two
  distortion terms:

  | Parameter | Value |
  | --- | --- |
  | RMS reprojection error | 0.139 px |
  | fx, fy | 144.60, 144.72 |
  | cx, cy | 155.82, 119.94 |
  | D | [0.2294, 0.2053, 0, 0] |

  The tool refuses to write a candidate unless all 76,800 pixel centers invert with
  under 1e-5 px roundtrip error and the radial curve is strictly increasing.

### Camera mounts

`configs/camera_mount.json` is the identity mount. The two Split-Deck layouts have their
own files with the lens position relative to the capture funnel datum, in metres:

| File | Layout | Translation `[x, y, z]` |
| --- | --- | --- |
| `camera_mount_split_d_45mm.json` | D: stock 45 mm ribbon, deck camera | `[-0.0865, -0.016, -0.1125]` |
| `camera_mount_split_e_150mm.json` | E: 150 mm ribbon, nose camera | `[0.007, 0.0, -0.108]` |

Both are marked `pose_estimated: true, calibrated: false`: they come from the CAD, not
from a measured survey. When a mount is configured, the mission checks that the target
falls inside the funnel envelope (half width 0.18 m, from -0.080 m to +0.156 m
vertically) instead of using a simple centered-in-frame test.

![Synthetic camera views across mount placements and target classes](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/sim3d-vision-frames.png)

## Dataset boundary: EngDes2 `IMG_` family

The EngDes2 red/blue export contains a family of files named `IMG_*`. That entire
family (every split and every augmentation variant) is **reserved for development
evaluation** and must stay out of training, calibration and hard-negative mining. The
rule is recorded in `configs/engdes2-development-family.json`:

- Up to 16 unique `IMG_####` groups from the upstream validation split, chosen by even
  lexical spacing before any predictions were made.
- Close perceptual matches to existing training photos are rejected.
- It is a development check, not the final flight-qualification test, which is kept
  separately.

Red and blue objects in the arena are the other teams' vehicles, not game balloons.
Outside the reserved `IMG_` family, red and blue examples are used only as hard
negatives.

## Related pages

- [[Autonomous Flight Control|Autonomous-Flight-Control]] for how detections become
  mission commands.
- [[Bench Testing and Verification|Bench-Testing-and-Verification]] for model
  verification and simulator runs.
