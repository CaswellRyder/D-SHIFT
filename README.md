# D-SHIFT (Distilled spatial-context hybrid-vision and freshness-aware tracking)

[![Checks](https://github.com/CaswellRyder/d-shift/actions/workflows/ci.yml/badge.svg)](https://github.com/CaswellRyder/d-shift/actions/workflows/ci.yml)
[![Hugging Face Models](https://img.shields.io/badge/%F0%9F%A4%97%20Models-CaswellRyder%2Fd--shift--models-blue)](https://huggingface.co/CaswellRyder/d-shift-models)
[![Hugging Face Dataset](https://img.shields.io/badge/%F0%9F%A4%97%20Dataset-CaswellRyder%2Fd--shift--dtr--vision-yellow)](https://huggingface.co/datasets/CaswellRyder/d-shift-dtr-vision)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-green.svg)](LICENSE)

Our ENGR-E399 team at Indiana University built D-SHIFT for *Defend the Republic*.
The blimp uses a Raspberry Pi Zero 2 W to locate game balloons and scoring goals.
A XIAO ESP32-S3 controls four fans. A Go ground station shows what the camera
sees, where the blimp estimates the target is, and what the controller commands.

**New to the project?** Start with the [first lab](docs/FIRST_LAB.md) on a laptop.
You'll check the model files, run inference on generated images and see how a
small change in buoyancy affects a simulated blimp. No airframe, camera, pairing
key or training dataset is required.

## Quick start

Use Python 3.11 and [uv](https://docs.astral.sh/uv/). From a terminal, run

```sh
git clone https://github.com/CaswellRyder/D-SHIFT.git
cd D-SHIFT
python3 scripts/verify_current_models.py
uv sync --locked --extra dev
uv run --locked --extra dev python scripts/verify_current_models.py --smoke
uv run --locked --extra dev pytest -q scripts/test_sim_blimp_plant.py
```

Expect 47 verified files, seven inference checks and 19 passing simulation
tests on the semester version. The [first lab](docs/FIRST_LAB.md) explains
what those results mean and includes an experiment you can change.

For current work, start from `main`. To reproduce the December 2026 setup,
use the [v2.1.0 release](https://github.com/CaswellRyder/D-SHIFT/releases/tag/v2.1.0)
and its [changelog](CHANGELOG.md#v210---2026-12-14).
The [system guide](DOCUMENTATION.md) covers hardware, calibration and the
difference between software checks and field results.

![Split-Deck CAD mounting kit](mechanical/splitdeck-mount/mount-overview.png)

```mermaid
flowchart LR
    CAM[120 deg CSI Camera<br/>20 FPS binned] --> PI[Pi Zero 2 W · arm64<br/>OpenCV + TFLite + Mission]
    PI -- I2C v2 · 20 Hz CRC-8 --> ESP[XIAO ESP32-S3<br/>Arbiter + 4-Fan Mixer]
    IMU[BNO055 IMU] -- UART 115200 --> ESP
    ESP -- 50 Hz PWM --> ESC[4x 3D Bidirectional ESCs]
    PI <-- UDP v5 · HMAC-SHA256 --> LAP[Go Ground Station<br/>3D Browser Console]
```

## Semester performance progression (Sep-Dec 2026)

These figures come from earlier Pi and XIAO bench measurements, model reports
and closed-loop simulations. The final flight outcome and the build used for
that retest remain unconfirmed.

| Metric | Start of semester (Oct 5, Pi Zero W) | Dec 6 build (Pi Zero 2 W) | Gain |
| --- | ---: | ---: | ---: |
| Single 64x64 crop CNN (Context-16K FP32) | 63.82 ms mean (85.77 ms INT8) | 1.62 ms med (1 thread, ARM64) | **~39x faster (mean vs med)** |
| Full-frame goal search (595 dev images) | 761.4 ms mean | 33.1 ms med / 45.6 ms p95 | **~23x faster (mean vs med)** |
| Live vision loop rate | 1.31 FPS stateless / 2.85 FPS live | 20.02 FPS med (14.4 searches/s) | **7.0x live** |
| Worst-case camera frame gap | ~650 ms (blocking search) | 68.7 ms (10-min live soak) | **9.5x smoother** |
| Yellow goal localization F1 (595 dev images) | 7.78% RGB blobs / 46.48% first CNN | 89.71% (254/256 target frames, Oct 6 ARMv6 replay; 595/595 identical on Zero 2 W) | **+43.2 pts** |
| Balloon false positives (no retraining) | 663 FP (42.6% P / 81.8% R) | 151 FP (77.8% P / 81.8% R) | **-77.2% FP** |
| Simulated yaw settling (+8/-8 deg, 3D ESC) | 6.3-7.0 deg overshoot, ~16 s dwell | 0.0 deg overshoot, ~3.0 s dwell (BNO055) | **5.2x faster** |
| Physical Pi-to-XIAO I2C soak (5 min, 20 Hz) | No controller link | 301/301 polls, 6,000 E1 acks, 0 errors | **Verified** |
| Under-deck hardware mount | Tape / bench mockups | 0 screws, 32.66 g PETG, 0 slicer warnings | **Reproducible CAD** |

### How we got there

1. **Offboard teacher, tiny onboard students (`v1.0.0` & `v1.1.0`):** Ported
   MobileNetV4-Conv-Small natively to Keras (93 layers, `6.87e-5` parity) and distilled
   it into 64x64 crop CNNs. `models/v1.0.0/` stays byte-unchanged from tag `v1.0.0`,
   while `models/v1.1.0/` ships the exact December Pi Zero 2 W flight pair (Context-16K
   FP32 balloon `99.59%` crop acc with red/blue drone hard negatives + unchanged
   `v1.0.0` Context-16K FP32 goal `98.31%`). Full teachers, runtimes, and the
   deduplicated, filename/time-block grouped dataset (recording-session independence
   unverified) are hosted on Hugging Face
   ([models](https://huggingface.co/CaswellRyder/d-shift-models),
   [dataset](https://huggingface.co/datasets/CaswellRyder/d-shift-dtr-vision)).
   Balloon component filtering and duplicate suppression cut false positives 77%
   without retraining.
2. **Sparse-frame & multi-resolution vision (35,000x pixel ladder):** Instead of
   running heavy full-frame detection every frame, the pipeline matches spatial and
   temporal resolution to each task: hardware **2x2 binned `1296x972`** @ 20 FPS
   (preserving full 120 deg FOV without starving the CPU), ISP downscale to `320x240`,
   a **~1.5 ms adaptive local ROI tracker** (`2.5x` target window, expanding on misses)
   every frame, and a **sparse zero-copy `SharedMemory` child worker** (`nice` process,
   latest frame only, max 4 ranked `64x64` crops) that fuses late detections back into
   a 40-frame history ring buffer via `Track.box_at(t_capture)`. Earlier stepping
   stones (`TemporalVision` half-res tracking, paired-resolution `observe_detail` crops,
   and stride-2 sparse `recovery` frames) led directly to this dual-rate design.
3. **Measure before assuming:** On scalar ARMv6, FP32 beat INT8 (`40.3` vs `54.7 ms`).
   Cross-compiling TensorFlow Lite `v2.20.0` from source (`-O3` ARMv6, later `arm64`)
   cut Context-16K crop latency from `63.82 ms` -> `23.64 ms` -> `1.62 ms`, where 1
   thread beat 2-4 threads by ~35%.
4. **Hardware endurance and closed-loop control:** Verified a 10-minute Zero 2 W live
   soak (`20.02 FPS`, 8,654 searches, 53.7 C peak, 0 throttle, 0 errors), a 5-minute
   physical I2C soak (6,000 `E1` acks, 0 bus errors), 4-fan 3D ESC mixing with BNO055
   UART gyro damping, and a screwless CadQuery Split-Deck kit.

![Sparse-frame and multi-resolution vision pipeline](docs/images/sparse-multires-pipeline.png)

![Onboard inference and search latency progression](docs/images/semester-inference-latency.png)

![Vision loop throughput and frame-gap evolution](docs/images/semester-throughput-evolution.png)

<details>
<summary><strong>More visuals: model accuracy & distillation curves, 10-minute Pi soak, and BNO055 yaw damping</strong></summary>

![Goal accuracy progression and shipped v1.0.0 distillation learning curves](docs/images/semester-model-accuracy.png)

![Final Pi Zero 2 W 10-minute live endurance soak telemetry](docs/images/zero2w-soak-telemetry.png)

![Simulated yaw settling with BNO055 IMUPLUS damping vs vision-only](docs/images/bno055-yaw-damping.png)

</details>

## Documentation and GitHub Wiki

Full engineering deep dives, wiring diagrams, protocol specs and print guides live on
the [GitHub Wiki](https://github.com/CaswellRyder/d-shift/wiki) (source in
[`wiki/`](wiki/Home.md)):

| Wiki page | Covers |
| --- | --- |
| [Semester Evolution and Performance](https://github.com/CaswellRyder/d-shift/wiki/Semester-Evolution-and-Performance) | Full Sep-Dec chronology, hardware/model tables, soak telemetry, and rejected experiments |
| [System Architecture](https://github.com/CaswellRyder/d-shift/wiki/System-Architecture) | End-to-end data flow, timing budgets, safety boundaries and failure modes |
| [Vision and Models](https://github.com/CaswellRyder/d-shift/wiki/Vision-and-Models) | Proposals, distilled TFLite models (`v1.0.0` and `v1.1.0`), tracker, search worker and lens geometry |
| [Autonomous Flight Control](https://github.com/CaswellRyder/d-shift/wiki/Autonomous-Flight-Control) | Mission states, 4-fan 3D ESC mixing, BNO055 UART damping and I2C v2 protocol |
| [Ground Station and 3D Console](https://github.com/CaswellRyder/d-shift/wiki/Ground-Station-and-3D-Console) | Go UDP v5 link, HMAC-SHA256 auth, browser console and live 3D spatial target map |
| [Mechanical Split-Deck CAD](https://github.com/CaswellRyder/d-shift/wiki/Mechanical-SplitDeck-CAD) | Screwless CadQuery kit, orthographic views, mass ledger and PrusaSlicer checks |
| [Bench Testing and Verification](https://github.com/CaswellRyder/d-shift/wiki/Bench-Testing-and-Verification) | Python, Go, JS, C++ and firmware test suites, 6-DOF simulator and hardware bench checks |

## Models and hardware

The [model registry](models/README.md) lists both the `v1.1.0` flight-deployed pair
and frozen `v1.0.0` weights (offboard teachers, cross-compiled ARMv6/ARM64 TFLite C
runtimes, and the cleaned grouped dataset are on Hugging Face:
[CaswellRyder/d-shift-models](https://huggingface.co/CaswellRyder/d-shift-models) and
[CaswellRyder/d-shift-dtr-vision](https://huggingface.co/datasets/CaswellRyder/d-shift-dtr-vision)).
On a configured flight system, start the Pi services, join `DTR-Drone-Bench`,
and start the paired laptop station (`http://127.0.0.1:8782`). See
[docs/FLIGHT_LAPTOP_SETUP.md](docs/FLIGHT_LAPTOP_SETUP.md) and
[FLIGHT_INTEGRATION.txt](firmware/dtr_esp32_flight_driver/FLIGHT_INTEGRATION.txt) for
setup, wiring and bench checks. Keep pairing keys and flight recordings private.

## Software verification

Requires Go 1.25+, Node.js 22, a C++ compiler and Arduino CLI with Arduino-ESP32
3.3.12. All checks run without an attached airframe:

```sh
uv run --locked --extra dev ruff check .
uv run --locked --extra dev pytest -q
(cd network && go test -race ./... && go vet ./...)
node --test tests/frame-policy.test.cjs tests/goal-view.test.cjs network/laptop/web/*.test.mjs
scripts/test_flight_driver.sh
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3 firmware/dtr_esp32_flight_driver
```

## Repository layout

| Path | Contents |
| --- | --- |
| [`src/dtr/`](src/dtr/) | Perception, tracking, target geometry and mission logic |
| [`scripts/`](scripts/) | Pi runners, calibration, capture, simulation and packaging |
| [`configs/`](configs/) | Camera, target and runtime configuration |
| [`firmware/dtr_esp32_flight_driver/`](firmware/dtr_esp32_flight_driver/) | XIAO ESP32-S3 flight driver, BNO055 UART, I2C v2 and host tests |
| [`network/`](network/) | Go Pi bridge, laptop ground station, 3D web console and systemd units |
| [`mechanical/splitdeck-mount/`](mechanical/splitdeck-mount/) | Split-Deck CadQuery source, 3MF/STL print plates and fit guide |
| [`models/`](models/) | Frozen `v1.0.0` and flight-deployed `v1.1.0` weights, metadata and provenance |
| [`docs/`](docs/) | Operational guides and performance figures (`docs/images/`) |
| [`wiki/`](wiki/Home.md) | Source for the [GitHub Wiki](https://github.com/CaswellRyder/d-shift/wiki) |
| [`tests/`](tests/) | Regression test suite and fixtures |
| [`lab_kit/`](lab_kit/) | Portable Find_Target capture tools |
| [`contributions/`](contributions/) | Teammate submissions and provenance |

See [INDEX.md](INDEX.md) for additional entry points.

## License

Code in this repository is licensed under the [Apache License 2.0](LICENSE).
Upstream model architectures, TensorFlow Lite build dependencies, and dataset
attributions are documented in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
