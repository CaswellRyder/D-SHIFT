# D-SHIFT

Our Indiana University ENGR-E399 team built D-SHIFT for *Defend the Republic*,
an indoor blimp game. The blimp is designed to find a green or purple balloon,
draw it into a funnel and release it through a goal of the assigned color.

**Start with the [first lab](https://github.com/CaswellRyder/D-SHIFT/blob/main/docs/FIRST_LAB.md).**
On a laptop, you can verify the models and predict how far a simulated blimp
will rise with its fans off. No hardware or private recordings are required.

The [semester software](https://github.com/CaswellRyder/D-SHIFT/releases/tag/v2.1.0)
includes the Raspberry Pi vision pipeline, XIAO ESP32-S3 firmware, Go ground
station and printable mounting kit. The [system guide](https://github.com/CaswellRyder/D-SHIFT/blob/main/DOCUMENTATION.md)
explains how that source differs from the December 10 kit. The final flight
outcome and the build used for it remain unconfirmed.

![Split-Deck CAD mounting kit](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/mechanical/splitdeck-mount/mount-overview.png)

## Final system snapshot

| Subsystem | What we used | Source |
| --- | --- | --- |
| Vision computer | Raspberry Pi Zero 2 W, 64-bit Raspberry Pi OS (`arm64`), native TensorFlow Lite C library | `src/dtr/`, `scripts/pi_flight_lab.py` |
| Camera | 120 degree diagonal fisheye CSI camera, 1296x972 binned sensor mode, downscaled to 320x240 at 20 FPS, mounted upside down (180 degree rotation) | `scripts/pi_flight_lab.py`, `configs/camera_mount*.json` |
| Detection | OpenCV HSV region proposals, then MobileNetV4-distilled TFLite crop classifiers (`v1.1.0` Context-16K FP32: balloon `66,000 B`, goal `68,064 B`; `v1.0.0` preserved) | `models/v1.1.0/`, [HF Models](https://huggingface.co/CaswellRyder/d-shift-models) |
| Flight controller | Seeed XIAO ESP32-S3, Arduino-ESP32 3.3.12, I2C slave at `0x42` | `firmware/dtr_esp32_flight_driver/` |
| Pi to ESP32 link | I2C v2 with 24-byte `E1`/`E2`/`E3` frames plus `E4`/`E5` diagnostics, CRC-8 (poly `0x07`), 100 kHz | `dtr_flight_protocol.h`, `network/pibridge/motor_wire.go` |
| IMU | Adafruit BNO055 over UART (`D6`/`D7`, 115200 8N1, `PS1` tied to 3V), IMUPLUS mode, gyro yaw damping | `dtr_bno055.h` |
| Propulsion | Four centerline fans for lift, yaw, forward thrust and capture. 3D (bidirectional) ESCs at 50 Hz, `1500 us` neutral, `1000..2000 us` range | `dtr_actuator_hal.h`, `dtr_config.h` |
| Optional range sensor | Elegoo HC-SR04 on the Pi (`GPIO23` trigger, `GPIO24` echo through a 1 k / 2 k divider) | `src/dtr/ultrasonic.py` |
| Ground link | Go `pi-link` (Pi) and `laptop-link` (Mac), UDP protocol v5 on port `47110`, HMAC-SHA256 | `network/` |
| Operator console | Browser console at `http://127.0.0.1:8782` with Check, Test, Fly and Captures tabs, camera preview and a 3D target map | `network/laptop/web/` |
| Mechanical | Screwless Split-Deck under-deck mounting kit, generated in CadQuery, sliced in PrusaSlicer 2.9.7 | `mechanical/splitdeck-mount/` |
| License | Apache-2.0 | `LICENSE` |

```mermaid
flowchart LR
    CAM[Pi camera] --> PI[Pi Zero 2 W<br/>vision + mission]
    PI -- I2C v2 --> ESP[XIAO ESP32-S3<br/>mode arbiter + guidance]
    IMU[BNO055] -- UART --> ESP
    ESP -- 50 Hz PWM --> ESC[4x 3D ESCs]
    PI <-- UDP v5 --> LAP[Laptop console]
```

## Semester performance snapshot

Between September 28 and December 7, 2026, onboard inference latency dropped **39.4x**
(from 63.82 ms to 1.62 ms per 64x64 crop), full-frame goal search dropped **23.0x**
(from 761.4 ms to 33.1 ms), live vision throughput rose from **1.31-2.85 FPS** to a
sustained **20.02 FPS** (14.4 full searches/s over a 10-minute Pi Zero 2 W soak), and
yellow-goal localization F1 climbed from **7.78%** (uncalibrated RGB blobs) to
**89.71%** (254/256 target frames). See
[[Semester Evolution and Performance|Semester-Evolution-and-Performance]] for the full
chronology, hardware benchmarks, and rejected experiments.

![Vision loop throughput and frame-gap evolution from Oct to Dec 2026](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/semester-throughput-evolution.png)

## Pages

| Page | Covers |
| --- | --- |
| [[Semester Evolution and Performance|Semester-Evolution-and-Performance]] | Start-to-finish numbers, latency/FPS/accuracy charts, soak telemetry and lessons learned |
| [[System Architecture|System-Architecture]] | End-to-end data flow, timing budget, failure and safety boundaries |
| [[Hardware and Wiring|Hardware-and-Wiring]] | Pinouts for the Pi and XIAO, BNO055 and HC-SR04 wiring, power, ESC limits |
| [[Vision and Models|Vision-and-Models]] | Proposals, classifiers, tracker, search worker, frozen v1.0.0 models, lens geometry |
| [[Autonomous Flight Control|Autonomous-Flight-Control]] | Mission loop, mode arbiter, search pattern, capture, scoring, I2C v2 wire format |
| [[Ground Station and 3D Console|Ground-Station-and-3D-Console]] | UDP v5 protocol, operator console, 3D map, safety controls, raw captures |
| [[Mechanical Split-Deck CAD|Mechanical-SplitDeck-CAD]] | Screwless mounting kit, sonar options, CAD checks, print settings |
| [[Bench Testing and Verification|Bench-Testing-and-Verification]] | Every test suite and how to run it, simulators, bench checks |
| [[Deployment and Operations|Deployment-and-Operations]] | Pi setup, systemd services, flashing the XIAO, laptop kit, flight checklists |

## Repository layout

| Path | Contents |
| --- | --- |
| `src/dtr/` | Python perception, tracking, mission logic, geometry and telemetry |
| `scripts/` | Pi launchers, calibration, packaging, simulators and verification tools |
| `firmware/dtr_esp32_flight_driver/` | Current ESP32-S3 flight firmware and its host test suite |
| `network/` | Go ground link (`protocol`, `pibridge`, `laptop`, `cmd`) and systemd service examples |
| `mechanical/splitdeck-mount/` | CadQuery source, STL/3MF outputs and check reports for the mounting kit |
| `models/` | Frozen `v1.0.0` and flight-deployed `v1.1.0` classifier releases with checksums and provenance (teachers, runtimes, and grouped dataset on [Hugging Face](https://huggingface.co/CaswellRyder/d-shift-models)) |
| `configs/` | Detection profiles, camera mounts, target sizes and dataset boundaries |
| `lab_kit/` | Portable laptop tools for the flight lab |

## Publishing this wiki

GitHub stores a wiki as its own Git repository. The `wiki/` folder in the main repo is
the source; publish it by copying the pages into the wiki repo and pushing. Create the
first wiki page once through the GitHub web interface so the wiki repo exists, then:

```sh
git clone https://github.com/CaswellRyder/d-shift.wiki.git /tmp/d-shift-wiki
cp wiki/*.md /tmp/d-shift-wiki/
cd /tmp/d-shift-wiki
git add .
git commit -m "Update wiki from main repository"
git push origin HEAD
```

Page file names become page titles (`System-Architecture.md` shows as "System
Architecture"). `_Sidebar.md` and `_Footer.md` are rendered on every page. Keep file
names unchanged so the double-bracket page links keep working.
