# D-SHIFT software guide

Use the [README](README.md) for desktop setup and software checks. The Python
package imports as `dtr`. Setup and wiring guides are under [docs](docs/) and in
the [firmware integration guide](firmware/dtr_esp32_flight_driver/FLIGHT_INTEGRATION.txt).

## Which version should I use?

Use [the first lab](docs/FIRST_LAB.md) to start on a laptop. The `v2.1.0` tag
captures the semester software, including the console and diagnostics from
[change #13](https://github.com/CaswellRyder/D-SHIFT/pull/13). The onboard
classifiers are still the [v1.1.0 pair](models/README.md). System tags and
model versions advance independently.

| Version | What it contains |
| --- | --- |
| `v2.1.0` | The Pi camera lab starts with yellow as the scoring color. It serves JPEG snapshots for the console. |
| December field baseline (B0) | The team's private Pi installation had its own lens calibration and estimated camera position. The public [mount template](configs/camera_mount.json) has a zero offset. Measure the position and [calibrate the lens](docs/LENS_CALIBRATION.md) for your own build. |
| December 10 local kit | Its copy of B0 starts on yellow but lacks `/api/snapshot.jpg`. Telemetry can work while camera preview remains unavailable. The kit is separate from this source release. |
| [Vision experiments](https://github.com/CaswellRyder/D-SHIFT/tree/CaswellRyder/vision-experiments) | Research on sparse search, tracking, inference and new classifiers. The tracker changed mapped positions in replay. Keep this branch separate when reproducing the semester results. |

The [performance tables](README.md#semester-performance-progression-sep-dec-2026)
describe earlier hardware measurements and simulations. Flight results for
this exact software release remain unconfirmed. Keep local calibration files,
raw captures, device images and pairing keys private.

## Runtime

| Component | Source | Role |
| --- | --- | --- |
| Camera and perception | [`src/dtr/`](src/dtr/) | Propose regions, classify crops, track observations and estimate relative geometry |
| Mission | [`flight.py`](src/dtr/flight.py), [`flight_pipeline.py`](src/dtr/flight_pipeline.py) | Select targets, update balloon and goal phases, and produce guidance |
| Pi services | [`network/service/`](network/service/) | Start the hotspot, camera lab and Go bridge |
| Laptop station | [`network/laptop/`](network/laptop/) | Display telemetry and the 3D target map, send operator controls |
| Flight driver | [`firmware/dtr_esp32_flight_driver/`](firmware/dtr_esp32_flight_driver/) | Arbitrate control, use BNO055 yaw-rate feedback, and drive four ESC outputs |

The Pi camera service publishes observations on loopback port 8771. The Go
bridge exchanges HMAC-authenticated UDP packets with the station on port 47110.
The browser console and its API are on laptop loopback port 8782.

With `--motor-i2c-bus` set, the Go bridge sends I2C v2 `E1` control frames and
live `E2` guidance to the XIAO at address `0x42`. It returns `E3` controller
status as `esp_status`. An `E4` request retrieves an `E5` diagnostic report with
firmware flags, IMU state and commanded motor outputs. The bridge logs
simulated `E2` frames in its journal. With the motor bus omitted, it records
operator commands on the Pi.
UDP receipts confirm handling by the Pi, and `E3` reports the controller's
software state. ESC response and motor movement are measured at the airframe.

The `body_m` array gives metres forward, right and up, in that order.
Check the observation age and calibration flags before using an estimate.
When only a bounding box is available, the 3D display can draw a direction
without a measured distance.

## Console

**Check** shows connection and firmware status. **Test** groups camera snapshots,
IMU readings and motor controls. **Fly** displays the target map and mission
timeline. **Captures** manages private recordings. The camera preview is a
sequence of JPEGs, separate from the UDP telemetry feed. See the
[console guide](docs/WIFI_CONSOLE.md) for the data path.

## Capture and replay

Use the [lab kit](lab_kit/README.md) for stationary capture, or the
[script guide](scripts/README.md) for capture export and replay. The lab recorder
runs the perception and mission code with no motor sender. The standalone
`scripts/pi_flight_loop.py` uses a null link by default. Supplying `--i2c-bus`
enables writes to the named Linux I2C bus.

## Models and data

The [model registry](models/README.md) records the included v1 weights and class
order. Use separate output locations for new weights, runs and recordings.
Training needs authorized datasets and separately obtained pretrained weights.

In the EngDes2 red/blue export, keep the entire `IMG_` filename family,
including all splits and augmentations, out of training, calibration and
negative mining. It is reserved for development evaluation in
[`engdes2-development-family.json`](configs/engdes2-development-family.json).
Keep the separate reserved test intact.
