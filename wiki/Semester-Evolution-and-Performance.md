# Semester Evolution and Performance

This page tracks how D-SHIFT moved from an offboard ImageNet MobileNetV4 prototype at
1.31 FPS on a single-core Raspberry Pi Zero W (September 28, 2026) to a sustained
20.02 FPS autonomous four-fan blimp stack on a quad-core Raspberry Pi Zero 2 W, XIAO
ESP32-S3, BNO055 UART IMU, Go ground link and screwless Split-Deck CAD mount
(December 7, 2026).

Every figure below comes from retained hardware measurements, model reports, or
reproducible simulation runs. Where a workload is a replay or simulation rather than a
live arena flight, the table says so explicitly.

## Start of semester vs final system

| Metric | Early semester (Oct 5, Pi Zero W) | Final system (Dec 6, Pi Zero 2 W) | Change |
| --- | ---: | ---: | ---: |
| Single 64x64 CNN crop latency (Context-16K FP32) | 63.82 ms mean (85.77 ms INT8) | 1.62 ms med (1 thread, ARM64) | ~39x faster (~53x vs INT8) |
| Full-frame goal search (595 dev images) | 761.4 ms mean (8-ep INT8) | 33.1 ms med / 45.6 ms p95 | ~23x faster (mean vs med) |
| Full-frame balloon search (595 dev images) | 609-761 ms mean range | 48.2 ms med / 60.5 ms p95 | >12x faster |
| Live vision loop rate | 1.31 FPS stateless / 2.85 FPS live | 20.02 FPS median (600 s soak) | 7.0x live / 15.3x stateless |
| Worst-case camera frame gap | ~650 ms (blocking search) | 68.7 ms (600 s live soak) | 9.5x smoother |
| Background neural search refresh | 382-761 ms blocking | 68.4 ms med / 99.9 ms max (14.4/s) | ~10x fresher |
| Yellow goal localization F1 (595 dev images) | 7.78% RGB blobs / 46.48% first CNN | 89.71% (254/256 target frames, Oct 6 ARMv6 replay; 595/595 identical on Zero 2 W) | +43.2 pts over first CNN |
| Six-class full-frame goal F1 (595 dev images) | 51.57% (Tiny-6K 25-ep) | 63.23% (Context-16K distilled) | +11.7 pts |
| Balloon full-frame precision (no retrain) | 42.6% (663 FP, 81.8% recall) | 77.8% (151 FP, 81.8% recall) | -77.2% false positives |
| Simulated yaw settling (+8/-8 deg, 3D ESC) | 6.30-7.02 deg overshoot, 15.9-16.7 s dwell | 0.00 deg overshoot, 2.95-3.07 s dwell (BNO055) | 5.2-5.7x faster, 0 overshoot |
| Physical Pi-to-XIAO I2C link (5 min, 20 Hz) | No controller link | 301/301 polls, 6,000 E1 acks, 0 bus errors | Verified end-to-end |
| Printed mount hardware | Tape / ad-hoc bench mockups | 0 screws, 32.66 g PETG, 0 slicer warnings | Reproducible CAD kit |

![Onboard inference and search latency progression from Oct to Dec 2026](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/semester-inference-latency.png)

## How we got there

### 1. Sept 28 to Oct 3: Offboard teacher and dataset hygiene

The semester started with two practical realities:

1. **The first Pi was an ARMv6 Zero W, not a Zero 2 W.** Inspecting the actual board
   showed a single-core Raspberry Pi Zero W Rev 1.1 (`armv6l`). Running a full
   MobileNetV4 backbone on ARMv6 was not viable, so we split the problem: train
   MobileNetV4-Conv-Small offboard on a Mac and distill it into tiny 64x64 crop CNNs
   for the Pi.
2. **Numeric verification came first.** We ported `timm/mobilenetv4_conv_small.e2400_r224_in1k`
   natively into Keras across 93 layers and verified three deterministic 96x96 inputs to
   within `6.87e-5` max logit error (tolerance `5e-4`).

After rejecting small public photo scrapes (Matterport balloons, burned-in demo video
frames), we acquired Cheese's *Cats-and-Dogs* DTR Roboflow V10 export (640x640, CC BY
4.0). Rather than trusting upstream frame-level splits that leak adjacent frames across
train and test, we rebuilt grouped splits by filename family and time block, stripped
688 duplicates and conflicts, and locked 1,946 frames into a reserved test split that
was never opened during development:

| Retained split | Frames | Role |
| --- | ---: | --- |
| Training | 2,951 | Teacher and student fitting, reviewed negative mining |
| Development validation | 595 | Shared benchmark across all October-December comparisons |
| Reserved test | 1,946 | Kept untouched throughout development |

Fine-tuning the MobileNetV4 teachers gave **99.92%** balloon crop accuracy
(1,177/1,178) and **96.45%** goal crop accuracy (1,710/1,773). Running them on full
frames immediately revealed the real bottleneck: the original 3-candidate OpenCV
proposal stage covered only **49.2%** of green balloons, **21.5%** of purple balloons,
and almost no small orange goals. Finding a good bounding box was far harder than
classifying one already cropped.

### 2. Oct 5: Component filtering, distillation, and the INT8 surprise

Before changing model architectures, we fixed two proposal-stage failure modes without
retraining:

- **Nested same-class duplicate suppression** lifted goal full-frame precision from
  **48.0%** to **72.3%** at ~54.6% recall.
- **Balloon component filtering** stopped treating specular reflections and holes
  inside a balloon as separate detections while preserving foreground islands inside
  goal hoops. Balloon false positives dropped from **663 to 151** (precision
  **42.6% -> 77.8%**) while keeping all 530 true detections (**81.8%** recall).

Next, we distilled the frozen teachers (temperature `T = 4`, 50/50 hard-label CE and
KL divergence) into tiny 64x64 crop CNNs and ran the first head-to-head benchmark on
the real Pi Zero W against the team's original RGB blob script (`demo.py`):

- **First 8-epoch INT8 student (6,263 params, 10.9 KiB):** raised yellow-goal
  localization F1 from **7.78%** (uncalibrated RGB baseline) to **46.48%**, but took
  **761.43 ms/frame** (1.31 FPS), about **10.7x slower** than the pixel baseline.
- **FP32 beat INT8 on ARMv6:** measuring the exact same 8-epoch weights on the Pi
  showed **40.31 ms/crop in FP32** vs **54.68 ms/crop in INT8**. On scalar ARMv6
  without NEON, quantization dequantize/requantize overhead outweighed smaller weights.
  Choosing formats by measurement instead of folklore immediately unlocked a free speed
  win.
- **25-epoch retraining + `TemporalVision`:** training the 6K goal student for 25
  epochs jumped crop accuracy from **80.60% -> 93.97%** and full-frame yellow F1 from
  **46.48% -> 83.77%**. Adding bounded 4-crop temporal tracking cut neural calls by
  **80.9%** (2,592 -> 496) on controlled replay, pushing replay from 1.78 to 5.92 FPS
  (live camera: **2.85 FPS**).
- **Context-16K architecture:** global average pooling threw away edge layout needed
  to tell circles, squares and triangles apart. Adding one 32-channel 3x3 conv and a
  2x2 spatial layout head (`16,183` params, `68,064` bytes FP32) raised crop accuracy
  to **98.31%**, six-class full-frame F1 to **63.23%**, and yellow-goal localization F1
  to **89.71%** (hitting at least one correct yellow goal on **254 of 256**
  target-containing frames, **99.22%**).

![Goal accuracy progression and shipped v1.0.0 distillation learning curves](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/semester-model-accuracy.png)

### 3. Oct 6: Rebuilding TensorFlow Lite for ARMv6 (2.70x faster, zero retraining)

Context-16K was accurate, but at **63.82 ms/crop** on the stock Pi TFLite binary it
dragged whole-pipeline replay down to 5.42 FPS. Rather than accepting the weaker
depthwise-separable student (which caused orange-square false positives to jump from
28 to 150), we cross-compiled TensorFlow Lite `v2.20.0` from source on macOS using
Zig 0.14.1 / Clang 19.1.7 targeting `-mcpu=arm1176jzf_s -O3` with VFPv2 hard-float and
unused delegates stripped.

| Model (Pi Zero W, 1 thread) | Stock TFLite | Rebuilt ARMv6 `-O3` | Speedup |
| --- | ---: | ---: | ---: |
| Context-16K FP32 (shipped goal model) | 63.82 ms | 23.64 ms | **2.70x** |
| Context-16K INT8 | 85.77 ms | 51.13 ms | 1.68x |
| Warm separable FP32 | 43.47 ms | 17.68 ms | 2.46x |

Every reference label matched across alternating runs (max FP32 score delta `9.54e-7`).
Whole-pipeline replay rose **67%** from **5.42 -> 9.03 processing FPS** (7.93 FPS
paced delivered). In a live camera comparison against the team's updated hollow-pixel
detector, Context-16K + rebuilt ARMv6 delivered **3.31 FPS** vs the pixel detector's
**2.59 FPS** (at each method's native camera configuration) while lifting static
320x240 yellow F1 from **18.24%** to **89.71%**.

### 4. Oct 12 to Oct 15: Sparse frames, varying resolution, and breaking 20 FPS on a single-core Pi Zero W

Even at 23.6 ms/crop, running full-frame search inline blocked the camera loop for
~340-650 ms every time a scan fired. Rather than shrinking or replacing the frozen
`v1.0.0` goal weights, we engineered a **sparse-frame and multi-resolution pipeline**
that matches spatial and temporal resolution to each subtask (a 35,000x pixel ladder
from `5.04M px` full sensor down to `144 px` change signatures):

> We did not make the search faster. We took it off the frame path and only spent
> pixels where they mattered.

Before settling on the final async architecture, we tested each sparse-frame and
multi-resolution stepping stone directly on the live Pi Zero W:

| Strategy (live Pi camera) | Resolution / schedule | Search time | Live FPS | Worst gap |
| --- | --- | ---: | ---: | ---: |
| Full MSER every frame (Oct 12) | `2592x1944 -> 320x240`, every frame | 171-175 ms | 3.30 FPS | ~380 ms |
| Sparse `recovery` (Oct 12) | Full search 1 frame in 3 (~35%), stride-2 `pixel2` between | 75-77 ms | 4.92-5.10 FPS | ~350 ms |
| Pure stride-2 `pixel2` (Oct 12) | Subsampled `rgb[::2, ::2]` (`160x120` effective) | 27.4 ms | 6.65 FPS | ~340 ms |
| Blocking 1-in-5 / 1-in-10 (Oct 12) | `1296x972` binned; track between blocking scans | ~340 ms | 8.6 / 12.9 FPS | 450-600 ms |
| Slicing search across frames (Oct 12) | Cooperative `yield` slices on main loop | ~340 ms | 9-11 FPS | n/a |
| **Async `nice 19` child + adaptive ROI (Oct 15, Zero W)** | **`1296x972` 2x2 binned @ 20 FPS + `~48x48` ROI + sparse `320x240` worker** | **210-770 ms async** | **20.0 FPS** | **72-103 ms** |
| **Async ARM64 child + adaptive ROI (Dec 6, Zero 2 W)** | **Same architecture, 1-thread ARM64 TFLite (600 s soak)** | **68.4 ms med (14.4/s)** | **20.02 FPS** | **68.7 ms** |

Four mechanisms make the final dual-rate design work reliably:

1. **Hardware 2x2 sensor binning (`1296x972 @ 20 FPS`):** Full `2592x1944` capped at
   15 FPS, `640x480` cropped the fisheye FOV, and running binned capture at 40 FPS
   starved the single core (pushing search from 340 ms to 630 ms). Locking 2x2 binned
   capture at **20 FPS** preserved the full 120 deg FOV. We also built opt-in
   paired-resolution crop extraction (`src/dtr/detail_vision.py`, searching `320x240`
   while cropping from `640x480` source pixels) and probed hardware `ScalerCrop` zoom
   latency (`pi_fps_bench.py`).
2. **Dense per-frame adaptive ROI window (`~1.5 ms/frame`):** Instead of scanning all
   76,800 pixels every frame, `ColorTracker` (`src/dtr/flight.py`) predicts each
   track's motion and thresholds HSV only inside a `2.5x` target window (`min 24 px`),
   widening by `1 + 0.5*misses` during brief dropouts while rejecting `>1.6x` single-frame
   size jumps onto background clutter.
3. **Sparse zero-copy background worker (`search_worker.py`):** Full-frame proposals +
   top-4 ranked `64x64` TFLite crops run in a `nice` child process over `SharedMemory`
   (`240x320x3`), dropping intermediate frames whenever busy (zero queue lag) and
   searching only the active mission phase. Linux always preempts the child for the
   20 Hz tracker, avoiding Python's GIL and isolating crashes.
4. **History-aligned late fusion (`Track.box_at`):** Each track retains a 40-frame
   `(timestamp, box)` ring buffer. When a sparse search finishes 68-770 ms later,
   `merge()` matches detections against where each track was at `frame_time` (requiring
   IoU `>= 0.3` and size ratio `<= 1.5x`), never lets older results overwrite newer
   ones, and tags every message with `age_ms` (`FAN_ON` and `ENTER` require `< 800 ms`).

![Sparse-frame and multi-resolution vision pipeline](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/sparse-multires-pipeline.png)

![Vision loop throughput and frame-gap evolution from Oct to Dec 2026](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/semester-throughput-evolution.png)

### 5. Oct 26 to Nov 9: Go ground link, Wi-Fi hotspot fix, and ESP32 bring-up

With vision running at 20 Hz, the bottleneck moved to reliable untethered control and
operator visibility:

- **Go bridge (`dtr-pi-link`) and laptop console (`dtr-laptop-link`):** written in
  zero-CGO Go with HMAC-SHA256 authenticated UDP (`v5`) and strict command expiry. On
  ARMv6, the Pi binary ran in **10.7 MiB RSS** (~16% of one core), leaving CPU for
  vision.
- **Hotspot handshake debugging:** macOS clients timed out (`-3925`) joining the Pi's
  `DTR-Drone-Bench` AP because NetworkManager advertised `WPA-PSK-SHA256` alongside
  `WPA-PSK` while PMF was disabled. Forcing plain `WPA-PSK` via `pi_ap_compat.py`
  resolved the join cleanly (50-ping Wi-Fi median RTT **8.94 ms**, p95 **22.49 ms**;
  USB median RTT **6.06 ms**).
- **Lens calibration:** calibrated the 120-degree fisheye across 234 detected
  checkerboard frames (`0.13866 px` fitting RMS, verified full 76,800-pixel numerical
  inverse on the Pi).
- **Manual takeover and web console:** integrated the first ESP32 manual motor path and
  persistent local console at `http://127.0.0.1:8782`.

### 6. Dec 1 to Dec 7: Pi Zero 2 W (`arm64`), 4-fan autonomous flight, BNO055, and Split-Deck CAD

In the final week we upgraded the flight computer from single-core ARMv6 to a
**quad-core Raspberry Pi Zero 2 W running 64-bit Debian (`aarch64`)**, finalized the
4-fan centerline autonomous driver with a UART BNO055 IMU, and built the screwless
Split-Deck mounting kit:

- **39.4x faster crop inference (`1.62 ms/crop`):** cross-compiling TensorFlow Lite
  `v2.20.0` for `aarch64` dropped Context-16K FP32 from `63.82 ms` (Oct 5 stock ARMv6)
  and `23.64 ms` (Oct 6 rebuilt ARMv6) down to **1.62 ms median** (`1.72 ms` p95) on
  one Cortex-A53 core, and Balloon to **1.63 ms median**.
- **Single-thread beats multi-thread on tiny CNNs:** sweeping 1 to 4 TFLite threads on
  the Zero 2 W revealed that 1 thread (`1.62 ms`) was ~35% faster than 2, 3, or 4
  threads (`2.45-2.63 ms`) because thread barrier cost exceeds a 16K-parameter CNN.
  Pinning `DTR_TFLITE_THREADS=1` left the remaining three cores free for 20 FPS capture,
  tracking, the Go bridge, and the Wi-Fi AP.
- **Full 595-image parity on installed hardware:** running the installed Zero 2 W on
  all 595 development images produced **595/595 exact label and box agreement** with
  desktop replay, at **33.1 ms median** (`45.6 ms` p95) for goals and **48.2 ms median**
  (`60.5 ms` p95) for balloons while live camera capture stayed at `19.8-20.0 FPS`.
- **10-minute endurance soak (601 live samples):** sustained **20.02 FPS median**,
  completed **8,654 full background searches** (~14.4 searches/s, **68.4 ms** median /
  **99.9 ms** max refresh), peak frame gap **68.7 ms**, HTTP telemetry **5.49 ms** p50 /
  **6.96 ms** p95, peak temperature **53.7 C** (vs 80 C throttle limit), **195.1 MiB**
  minimum free RAM, **0** throttle bits, **0** OOM kills, and **0** worker errors or
  restarts.
- **5-minute physical Pi <-> XIAO ESP32-S3 I2C endurance bench:** **301/301** polls
  passed, **6,000** controller `E1` acknowledgements at 20 Hz, **0** I2C bus errors,
  **0** invalid frames; E-stop latch/reset, link-loss failsafe, and warm reboot recovery
  all verified on hardware.

![Final Pi Zero 2 W 10-minute live endurance soak telemetry](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/zero2w-soak-telemetry.png)

- **4-fan 3D ESCs + BNO055 UART yaw damping:** in the 6-DOF closed-loop simulation
  (Layout D, 6 seeds per bearing, gain `0.014`), adding BNO055 `IMUPLUS` gyro damping
  eliminated yaw overshoot (**6.30-7.02 deg -> 0.00 deg**) and cut first settling dwell
  time by more than 5x (**15.89-16.71 s -> 2.95-3.07 s**). Switching from 1D to 3D
  bidirectional ESCs added active reverse yaw braking, active descent, and negative-fan
  balloon expulsion during `GOAL ENTER`.

![Simulated yaw settling with BNO055 IMUPLUS damping vs vision-only](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/bno055-yaw-damping.png)

- **Screwless Split-Deck CAD:** modeled in CadQuery (`23` main parts = `32.66 g` PETG,
  `10` alternate parts = `9.14 g` PETG, `0` screws), checked for `13.85 mm` floor
  clearance, `3.46 mm` prop-guard keep-out clearance, camera/sonar frustum clearance,
  and `0` loose-extrusion or low-adhesion warnings in PrusaSlicer 2.9.7.

![Split-Deck CAD mounting kit](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/mechanical/splitdeck-mount/mount-overview.png)

## Experiments we rejected and why

Keeping failed branches documented saved us from shipping regressions:

| Experiment | Measured outcome | Decision |
| --- | --- | --- |
| Full-INT8 goal export on ARMv6 | 85.77 ms vs 63.82 ms FP32 (51.13 vs 23.64 ms rebuilt) | Kept FP32 for goal inference; INT8 retained as verified comparison artifact |
| Multi-threading TFLite on Zero 2 W (2-4 threads) | 2.45-2.63 ms/crop vs 1.62 ms on 1 thread | Pinned `DTR_TFLITE_THREADS=1` |
| Warm depthwise-separable Context student | Faster (17.7 ms rebuilt), but orange-square FP jumped 28 -> 150 and replay F1 dropped 63.48% -> 59.34% | Rejected; ARMv6 TFLite rebuild made full Context-16K fast enough |
| Exact 16 MiB RGB color lookup table | Bit-identical masks, but 7.77% slower on Pi (112.0 -> 120.7 ms) | Kept OpenCV HSV |
| Raising goal proposal budget 12 -> 24 | Recall +4.8 pts, but precision -10.3 pts and F1 62.2% -> 60.7% | Kept 12 (4 in flight loop) |
| Slicing search work across camera frames | Tracking dropped to 9-11 FPS | Replaced with OS-scheduled `nice` child worker (20.0 FPS) |
| Offboard YOLO11n detector branch | Strong offboard (4/6 goal classes >=90% P&R), but unusable on Pi Zero | Kept separate from Pi weights |
| 1D unidirectional ESC profile | 0/6 yaw runs settled; zero reverse yaw, zero active descent, zero blow-out | Switched to 3D bidirectional ESCs |
| Point-up yellow triangle hoop orientation | 0/1,161 unedited lab frames detected vs 1,141/1,161 when flipped (competition hoop is inverted) | Verified rigging orientation before flight; kept point-down field default |

## Reading these numbers honestly

- **Replay FPS is not live-camera FPS.** Charts and tables separate stateless 595-image
  processing throughput, paced synthetic replay, and real OV5647 live-camera loops.
- **Development validation vs reserved test.** The 595-frame development split was used
  repeatedly for model and pipeline selection; the 1,946-frame reserved split and the
  EngDes2 `IMG_` family were kept out of training and calibration.
- **Orange goals remained the hardest vision target.** On the 595-image Zero 2 W replay,
  green balloons matched 355/541, purple balloons 74/107, yellow squares 195/255, and
  yellow triangles 88/119 (only 1 FP), while small distant orange goals had 14-24%
  recall because most missed orange targets were under 16 pixels wide at 320x240.
- **Simulation checks logic and signs, not exact flight aerodynamics.** Yaw settling and
  6-DOF trajectories assume nominal mass, neutral buoyancy and thrust laws; physical
  trim and motor signs were always checked restrained on the real airframe.

## Related pages

- [[Vision and Models|Vision-and-Models]] for pipeline internals, `models/v1.0.0/`, and `models/v1.1.0/`.
- [[Autonomous Flight Control|Autonomous-Flight-Control]] for mission states, BNO055 damping and 4-fan mixing.
- [[Mechanical Split-Deck CAD|Mechanical-SplitDeck-CAD]] for mass ledger, tolerances and slicer checks.
- [[Bench Testing and Verification|Bench-Testing-and-Verification]] for running every test suite and hardware check.
- [Hugging Face Models (`CaswellRyder/d-shift-models`)](https://huggingface.co/CaswellRyder/d-shift-models) for `v1.0.0`/`v1.1.0` weights, MobileNetV4 teachers, and ARMv6/ARM64 TFLite C runtimes.
- [Hugging Face Dataset (`CaswellRyder/d-shift-dtr-vision`)](https://huggingface.co/datasets/CaswellRyder/d-shift-dtr-vision) for the deduplicated, filename/time-block grouped CC BY 4.0 DTR dataset (`5,492` images, `11,423` boxes; recording-session independence unverified).
