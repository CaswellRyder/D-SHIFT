# Architecture

D-SHIFT flies a four-fan blimp. A Raspberry Pi Zero 2 W (`arm64`) sees the
arena and chooses the mission. A Seeed XIAO ESP32-S3 owns motors, arming, and
the mode arbiter. The operator uses a laptop console on the Pi hotspot.

| Layer | Main source | Responsibility |
| --- | --- | --- |
| Vision computer | `scripts/pi_flight_lab.py`, `src/dtr/` | Camera, proposals, TFLite crops, tracking, mission messages. User service `dtr-camera-lab.service` on loopback port 8771. |
| Flight link on the Pi | `network/service/start-pi-link.sh`, `network/pibridge/` | System service `dtr-pi-link.service`. Authenticated UDP to the laptop. Forwards I2C v2 when `/dev/i2c-1` is available. |
| Flight controller | `firmware/dtr_esp32_flight_driver/` | Mode arbiter, 3D ESC outputs, BNO055 yaw damping, launch climb, search, capture, and score. |
| Operator console | `network/laptop/web/` | `http://127.0.0.1:8782`. Goal color, Autonomous, manual takeover, live 3D map (`spatial.js`), mission timeline. |
| Models | `src/dtr/models.py`, `models/v1.1.0/`, `models/v1.0.0/` | MobileNetV4 teacher, flight-deployed `v1.1.0` Context-16K FP32 pair, and frozen `v1.0.0` baseline. |
| Teacher training | `src/dtr/teacher_training.py` | Fine-tuning and checkpoint handling. |
| Distillation | `src/dtr/training.py` (historical CLI at tag `v1.0.0`: `scripts/distill_pi_student.py`) | Reviewed crops, frozen teacher targets, student fitting, and export. |
| Runtime | `src/dtr/runtime.py`, `src/dtr/native_tflite.py` | Metadata and hash checks, preprocessing, native TFLite. The Zero 2 W uses the arm64 library. The v1 release also shipped an ARMv6 runtime for the original Zero W. |

The [flight-loop guide](FLIGHT_LOOP.md) covers mission messages. The
[ESP32 guide](ESP32_CONTROL_SEMANTICS.md) covers Pause, Resume, E-stop, and
Autonomous. HSV proposal thresholds, template tracking, and the scheduler have
no trainable weights, so their source and configuration count toward
reproducibility along with the CNN weights.

## Why v1 paths stay put

The v1 manifest binds 105 implementation files by path and checksum, and older
commands refer to those paths. The frozen artifact bytes and the original
verifier stay. Current source has moved on. Use `scripts/verify_current_models.py`
for artifact integrity, and a separate checkout of tag `v1.0.0` with
`scripts/verify_release.py` for strict source identity. Do not refresh frozen
hashes to fit later source.

`models/v1.1.0/` ships the flight-deployed pair (Context-16K FP32 green/purple balloon
with red/blue drone hard negatives + unchanged `v1.0.0` Context-16K FP32 goal).
`v1.0.0` preserves the original research snapshot (`models/v1.0.0/goal/student.float.tflite`
and Tiny-6K INT8 `models/v1.0.0/balloon/student.int8.tflite`). Both manifests record
`deployment_approved: false`. The camera-lab example loads whatever `balloon.tflite`
and `goal.tflite` paths you pass on the Pi. The frozen release copies stay under
`models/v1.0.0/` and `models/v1.1.0/`. Do not edit frozen weights in place.

## Research branches

Smaller students, edge candidates, RGB lookup, hard-negative refinements, and
the optional YOLO detector remain research experiments. They are not the
selected flight defaults. Read the model card for a given run on its own.
Do not mix scores or timings from different configurations.
