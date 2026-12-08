# D-SHIFT software guide

Use the [README](README.md) for desktop setup and software checks. The Python
package imports as `dtr`. Setup and wiring guides are under [docs](docs/) and in
the [firmware integration guide](firmware/dtr_esp32_flight_driver/FLIGHT_INTEGRATION.txt).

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
status as `esp_status`. The bridge handles simulation `E2` frames as journal
entries. With the motor bus omitted, it records operator commands on the Pi.
UDP receipts confirm handling by the Pi, and `E3` reports the controller's
software state. ESC response and motor movement are measured at the airframe.

Target estimates use metres in the vehicle frame, with X right, Y up and Z
forward. Check the observation age and calibration flags when using the
estimates. The 3D display shows relative positions and omits unavailable
geometry.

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
