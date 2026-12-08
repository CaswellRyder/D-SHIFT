# D-SHIFT

D-SHIFT is the ENGR-E399 capstone blimp for Defend the Republic, an indoor
competition in which autonomous blimps collect balloons and release them into
scoring hoops. A Raspberry Pi Zero 2 W running 64-bit Linux (`arm64`) handles
camera perception and mission state. A Seeed XIAO ESP32-S3 drives the four
bidirectional ESCs for lift, yaw, forward thrust and capture. Its BNO055
provides yaw-rate feedback over UART.

After the operator arms the controller and selects Autonomous, the mission
handles launch, search, balloon approach and capture, then goal approach and
release. The Go ground station uses authenticated UDP to exchange telemetry and
operator commands with the Pi. Its browser console shows a 3D spatial target
map. The screwless Split-Deck mount was designed in CadQuery and includes
printable carriers for the camera and electronics.

![Split-Deck CAD mounting kit](mechanical/splitdeck-mount/mount-overview.png)

## Performance progression (Sep-Dec 2026)

| Metric | Early semester (Oct 5, Pi Zero W) | Final build (Dec 6, Pi Zero 2 W) | Gain |
| --- | ---: | ---: | ---: |
| Single 64x64 crop CNN (Context-16K FP32) | 63.82 ms (85.77 ms INT8) | 1.62 ms (1 thread, ARM64) | 39.4x faster |
| Full-frame goal search (595 dev images) | 761.4 ms mean | 33.1 ms med / 45.6 ms p95 | 23.0x faster |
| Live camera loop rate | 1.31 FPS stateless / 2.85 FPS live | 20.02 FPS (14.4 searches/s) | 7.0x live |
| Worst-case camera frame gap | ~650 ms (blocking search) | 68.7 ms (10-min live soak) | 9.5x smoother |
| Yellow goal localization F1 (595 dev images) | 7.78% RGB blobs / 46.48% first CNN | 89.71% (254/256 target frames) | +43.2 pts |
| Simulated yaw settling (+8/-8 deg, 3D ESC) | 6.3-7.0 deg overshoot, ~16 s dwell | 0.0 deg overshoot, ~3.0 s dwell (BNO055) | 5.2x faster |
| Physical Pi-to-XIAO I2C link (5 min, 20 Hz) | No link | 301/301 polls, 6,000 acks, 0 bus errors | Verified |

![Onboard inference and search latency progression](docs/images/semester-inference-latency.png)

![Vision loop throughput and frame-gap evolution](docs/images/semester-throughput-evolution.png)

For the full start-to-finish engineering breakdown, distillation curves, 10-minute
endurance soak telemetry, and rejected experiments, see
[Semester Evolution and Performance](wiki/Semester-Evolution-and-Performance.md).

## Quick start

Use Python 3.11 and uv. From the repository root, install the locked desktop
environment and run inference on generated inputs.

```sh
uv sync --locked --extra dev
python3 scripts/verify_current_models.py
uv run --locked python scripts/verify_current_models.py --smoke
```

The [model registry](models/README.md) identifies the included v1 weights and
their supported classes. On a configured flight system, start the Pi services,
join `DTR-Drone-Bench`, and start the paired laptop station. The operator
console opens at <http://127.0.0.1:8782>. See the [laptop setup guide](docs/FLIGHT_LAPTOP_SETUP.md)
and the [firmware integration guide](firmware/dtr_esp32_flight_driver/FLIGHT_INTEGRATION.txt)
for setup, wiring and bench checks. Keep the pairing key and recordings private.

## Software verification

Use Go 1.25 or newer, Node.js 22, a C++ compiler and Arduino CLI with
Arduino-ESP32 3.3.12 installed for the checks below.

```sh
uv run --locked --extra dev ruff check .
uv run --locked --extra dev pytest -q
(cd network && go test -race ./... && go vet ./...)
node --test network/laptop/web/*.test.mjs
scripts/test_flight_driver.sh
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3 firmware/dtr_esp32_flight_driver
```

The model byte and inference checks are in Quick start. The software checks run
without an attached airframe.

## Repository layout

| Path | Contents |
| --- | --- |
| [`src/dtr/`](src/dtr/) | Perception, tracking, target geometry and mission logic |
| [`scripts/`](scripts/) | Pi runners, calibration, capture, simulation and packaging |
| [`configs/`](configs/) | Camera, target and runtime configuration |
| [`firmware/dtr_esp32_flight_driver/`](firmware/dtr_esp32_flight_driver/) | Flight driver, I2C protocol and host tests |
| [`network/`](network/) | Go Pi bridge, laptop console and service examples |
| [`mechanical/splitdeck-mount/`](mechanical/splitdeck-mount/) | Split-Deck CadQuery source, print files and fit guide |
| [`models/`](models/) | Frozen weights, export metadata and provenance |
| [`docs/`](docs/) | Software and hardware integration guides |
| [`wiki/`](wiki/Home.md) | Source for the [GitHub Wiki](https://github.com/CaswellRyder/d-shift/wiki) |
| [`tests/`](tests/) | Software regression tests and fixtures |
| [`lab_kit/`](lab_kit/) | Portable Find_Target capture tools |
| [`contributions/`](contributions/) | Teammate submissions and provenance |

See the [file index](INDEX.md) for additional entry points.
