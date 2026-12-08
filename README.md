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
