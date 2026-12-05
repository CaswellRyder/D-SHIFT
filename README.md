# D-SHIFT

Computer vision, target tracking and experimental mission interfaces for Defend
the Republic blimps on Raspberry Pi Zero 2 W (64-bit `arm64`; originally
developed on Raspberry Pi Zero W ARMv6).

Research software; calibration, controller integration and flight qualification
remain unfinished. Included v1 balloon models detect green/purple, not red/blue.

## Desktop setup

Use Python 3.11 and [uv](https://docs.astral.sh/uv/). No Pi or camera is needed:

```sh
uv sync --locked --extra dev
python3 scripts/verify_current_models.py
uv run --locked python scripts/verify_current_models.py --smoke
```

The Zero 2 W kit runs a 64-bit Linux build and a native TensorFlow Lite C
library. The original Zero W uses a separate ARMv6 build. Use the
[Zero 2 W service configuration](network/service/dtr-camera-lab-zero2w.service.example)
and the [stationary resource probe](scripts/pi_zero2_resource_probe.py) for the current board.

## Code

- `src/dtr/`: perception, tracking, geometry and mission interfaces.
- `scripts/`: launchers, calibration, training and evaluation tools.
- `network/`: laptop/Pi bench link; `firmware/`: ESP32 interface code.
- `configs/` and `models/`: configuration, frozen models and provenance.
- `lab_kit/`: portable laptop tools.

Datasets, recordings, credentials and intermediate weights are excluded. Keep
local services on trusted hosts; hardware output requires explicit configuration.

## Ground station

`network/` contains the authenticated Go laptop/Pi UDP link (protocol v5,
port `47110`; build `pi-link` for `linux/arm64` on Zero 2 W, or legacy
`GOARM=6` on original Zero W) and the embedded operator-console HTML,
JavaScript and CSS. On the flight laptop, join `DTR-Drone-Bench`, start the
packaged station, and open `http://127.0.0.1:8782`. The Pi hotspot, camera
recorder and Go bridge have separate startup services under `network/service/`
(`dtr-hotspot-boot.service.example`, `dtr-camera-lab-zero2w.service.example`,
`pi-link.service.example` and `start-pi-link.sh`). Transfer-kit builders are
`scripts/package_ground_station.py` and `scripts/package_testflight_transfer.py`.
Generated kits and pairing credentials stay private and are not Git source.
The laptop console stays available at `http://localhost:8782` or
`http://127.0.0.1:8782` while waiting for the hotspot. It reconnects on the
configured Wi-Fi interface when the Pi subnet appears; changing networks clears
old control input and requires a fresh Resume.

Read controller status in the laptop station at `http://127.0.0.1:8782/api/state`.
Its `esp_status` comes from ESP32 replies. The Pi camera service on loopback
port 8771 reports camera health and observations. Its separate controller-input
fields can remain unavailable while the ESP32 link is healthy. The Pi hotspot
page at `http://192.168.50.1:8782` provides navigation.

For a five-minute stationary check, leave the controller paused and the enable
switch open, then run this on the computer hosting the station. It reads
loopback status and saves samples and a summary under `~/DTR Bench Captures`.

```sh
python3 scripts/record_paused_bench.py
```

## Systems integration handoff

Current `network/pibridge` implements the I2C v2 wire contract (24-byte
`E1`/`E2`/`E3`, little-endian, CRC-8 poly `0x07`) for
[`firmware/dtr_esp32_flight_driver/`](firmware/dtr_esp32_flight_driver/FLIGHT_INTEGRATION.txt).
When `--motor-i2c-bus` is enabled on `pi-link`, it forwards `E1` (mode, safety,
arming and held manual axes) and live camera `E2` (`source='V'`) guidance, and
reads `E3` controller status; `S` (simulation/replay) `E2` frames are
shadow-logged only and never drive motors. Without `--motor-i2c-bus`, `pi-link`
records commands on the Pi only. Do not mix the current I2C v2 bridge with the
legacy sketches in `firmware/`: `firmware/esp32_manual_motors/` (superseded I2C
v1 manual-only bench sketch), `firmware/esp32_command_contract/` (earlier v1
header proposal) and `firmware/esp32_link_reference/` (older 20-byte `0xD7` v2
serial reference sketch) are not wire-compatible with current `network/pibridge`.
The fields below describe the application semantics carried across the link.

| Input | Meaning |
| --- | --- |
| `forward`, `right`, `up`, `yaw` | Normalized manual intent in `[-1,1]`; positive means forward, right, up, and yaw right. These are not PWM values. |
| `hold` | True while input is held; release sends false with zero axes. Current browser samples at up to 10 Hz and the Pi expires held input after 300 ms. |
| Pause / Resume | Pause disarms the flight driver and ramps commanded outputs toward neutral with no position or altitude hold. Resume advances the control epoch to permit fresh commands and requires neutral arming again; it does not restore a hold. |
| E-stop / reset | E-stop requests latched all-motor cutoff. Reset requires a newer control epoch, leaves Pause active, and must not automatically arm or restart motors. |
| `intent` | Vision/mission state: `SEARCH`, `TRACK`, `LOST`, `FAN_ON`, `ENTER`, or `AVOID`. Repeated state updates are not repeated relative maneuvers. |
| `target_vector` | `yaw_deg`: relative turn, positive right; `elev_m`: height change, positive up; `travel_m`: forward travel after alignment. Degrees and metres, vehicle-relative, not arena coordinates. |
| Target / avoid observation | Label, confidence, box, geometry estimates and observation age/validity. Missing geometry is unavailable, not zero. |
| `fan_request` | Requested fan action; it does not confirm balloon capture. |

The I2C v2 link uses `E1`/`E2` (Pi -> ESP32) and `E3` (ESP32 -> Pi) frames with
session, sequence, control epoch (low byte on `E2`), flags and CRC-8. `E3`
reports the ESP32's **software** control state (`mode`, `owner`,
`ack_result` such as `RECEIVED`, `APPLIED`, `SHADOW_LOGGED` or `REJECTED`, and
safety/arming/freshness flags). `E3` status — including `pause`, `disarmed`,
`RECEIVED`, `APPLIED` or `SHADOW_LOGGED` — does **not** measure ESC response,
PWM waveforms, RPM or motor movement. A Pi UDP receipt confirms Pi handling
only; inspect the ESP32 telemetry fields in the laptop station for controller
status.

The current bus configuration targets ESP32 slave address `0x42` at 100 kHz on
Pi I2C bus 1 (or software `i2c-gpio` bus 3 if BCM2835 clock-stretching errors
occur on `/dev/i2c-1`; see
[`FLIGHT_INTEGRATION.txt`](firmware/dtr_esp32_flight_driver/FLIGHT_INTEGRATION.txt)).
`firmware/dtr_esp32_flight_driver` implements the mode arbiter
(`ESTOP > FAILSAFE > PAUSE > MANUAL > AUTO`), arming, output bounds, command
expiry and provisional open-loop vision guidance (`dtr_config.h`). Systems must
physically verify wiring, ESC signal compatibility, output polarity, motor
mapping, cutoff behavior, calibration and tethered tuning; closed-loop
stabilization and flight qualification remain unfinished, and the console blocks
Launch.

## ESP32 flight driver

Current firmware is
[`firmware/dtr_esp32_flight_driver/dtr_esp32_flight_driver.ino`](firmware/dtr_esp32_flight_driver/dtr_esp32_flight_driver.ino)
(with sibling `dtr_*.h` headers), targeting Seeed XIAO ESP32-S3 with
Arduino-ESP32 3.3.12 and USB CDC On Boot enabled. `pi-link` disables motor I2C
by default; pass `--motor-i2c-bus 1` (or `--motor-i2c-bus 3` if using software
`i2c-gpio`) when enabling it manually, while
[`network/service/start-pi-link.sh`](network/service/start-pi-link.sh) passes
`--motor-i2c-bus 1` automatically when `/dev/i2c-1` is readable and writable.
Other operating systems can build/test the link but cannot open Linux I2C.

Follow the [flight driver integration guide](firmware/dtr_esp32_flight_driver/FLIGHT_INTEGRATION.txt)
for wiring verification, dry-run setup, cutoff tests and tethered progression.
On the BEAST bench, opening the USB serial port reset the XIAO even with RTS
and DTR configured false. Use the laptop station for routine status checks.

Software checks:

```sh
(cd network && go test -race ./... && go vet ./...)
node --test network/laptop/web/*.test.mjs
scripts/test_flight_driver.sh
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3 \
  --build-property 'compiler.cpp.extra_flags=-DDTR_BENCH_DRY_RUN=1' \
  firmware/dtr_esp32_flight_driver
```

[Apache-2.0](LICENSE). Dependencies and data retain their own terms; see
[third-party notices](THIRD_PARTY_NOTICES.txt).
