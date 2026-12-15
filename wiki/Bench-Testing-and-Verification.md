# Bench Testing and Verification

Begin with the [first lab](https://github.com/CaswellRyder/D-SHIFT/blob/main/docs/FIRST_LAB.md)
on a laptop. Each layer answers a different question. Passing software tests
does not establish a physical flight result.

1. **Host tests** that run on any laptop with no hardware (Python, Go, firmware, web).
2. **Closed-loop simulation** that runs the real firmware against a modeled blimp and
   synthetic camera frames.
3. **Hardware bench checks** on the real Pi and XIAO with props off.
4. **Tethered flight checkout**, one capability at a time.

The [checks workflow](https://github.com/CaswellRyder/D-SHIFT/blob/main/.github/workflows/ci.yml)
runs on pushes to `main` and pull requests. Tests requiring optional detector
dependencies or private Pi kit files can skip in a clean checkout.

## Host test suites

### Python

```sh
make setup   # uv sync --locked --extra dev
make test    # ruff check, then pytest -q
make smoke   # verify_current_models.py --smoke
```

Python must be `>=3.11,<3.13`. The dev extra installs the locked versions of Ruff and pytest.
`pytest` collects `tests/`, `scripts/test_ultrasonic_capture.py`,
`scripts/test_sim_blimp_plant.py`, and `lab_kit/Laptop/tests/`. CI also runs
`python3 scripts/verify_current_models.py` to check all committed model bytes
(`v1.0.0` and `v1.1.0`) against their `manifest.json` files.

Notable suites:

| Test | Covers |
| --- | --- |
| `scripts/test_ultrasonic_capture.py` | `CaptureProximityGate` with the real range filter and a simulated clock: three distinct fresh echoes, stale and pre-capture echoes ignored, balloon absence limit |
| `scripts/test_sim_blimp_plant.py` | The dynamics model in `sim_blimp_plant.py` (it has no CLI of its own) |
| `tests/test_calibrate_lens*.py` | Lens fit acceptance rules and runtime loading |
| `tests/frame-policy.test.cjs`, `tests/goal-view.test.cjs` | Browser-side frame and goal view policy (`make test-web-policy`) |

### Go ground link

```sh
cd network
go test -race ./...
go vet ./...
```

Go 1.25.0. The suites cover packet encoding, HMAC and replay rules, the handshake,
the AUTO consent lease, the loopback API checks, and the `E1` through `E5` wire formats
in `pibridge/motor_wire.go`. CI also cross-builds `pi-link` for the Pi with
`CGO_ENABLED=0 GOOS=linux GOARCH=arm64`.

### Firmware host tests

```sh
scripts/test_flight_driver.sh
```

No ESP32 toolchain is needed. The script compiles the firmware headers with the host
C++ compiler using `-std=c++17 -Wall -Wextra -Werror -Wconversion -Wshadow` and
AddressSanitizer plus UndefinedBehaviorSanitizer, then runs:

| Build | Configurations |
| --- | --- |
| Unit tests (`test/test_flight_driver.cpp`) | `DTR_AIRFRAME_4FAN` / `DTR_ESC_3D_MODE` = `1/1`, `1/0`, `0/0` |
| Sketch harness (`test/test_sketch_harness.cpp` with `test/arduino_shim`) | Each of the three above, with `DTR_BENCH_DRY_RUN` = 0 and 1 |

That is 9 builds in total. The unit tests drive the arbiter, guidance, IMU driver and
motor conditioner directly. The sketch harness runs the real `.ino` against a fake
Arduino core.

### ESP32 compile

```sh
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3 firmware/dtr_esp32_flight_driver
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3 \
  --build-property 'compiler.cpp.extra_flags=-DDTR_BENCH_DRY_RUN=1' \
  firmware/dtr_esp32_flight_driver
```

CI installs Arduino-ESP32 `3.3.12` and builds both the flight and dry-run images.

### Console

```sh
node --test tests/frame-policy.test.cjs tests/goal-view.test.cjs network/laptop/web/*.test.mjs
```

Covers the mode button logic in `mode.js` (when Autonomous is allowed, takeover
labels, pending hints), the manual input stream in `manual.js` and the page
wiring in `app.js`.

## Closed-loop simulation

### Paired Pi and XIAO simulation (Go)

The `paired_sim` build tag compiles the real firmware sketch as a host process and
drives it from the real `pi-link` bridge code:

```sh
cd network
go test -race -tags paired_sim ./pibridge -run '^TestPairedPiXIAO$'
```

`TestPairedDiagnostics` under the same tag exercises both `E5` and older
firmware without diagnostics. Other cases include `TestPairedPiXIAO4Fan`,
`TestPairedPiXIAO4Fan1D`,
`TestPairedAutoLaunchD9Cutoff`, `TestPairedPiXIAOCameraDynamics` and
`TestPairedTriangleAutoFeedback`. They need a race-enabled Go toolchain, cgo and a
C++17 host compiler.

### Camera flight simulation (Python)

`scripts/sim_camera_flight.py` combines the paired XIAO dry run with a moving
synthetic camera and the tracked `models/v1.1.0/` inference weights (using the
built-in ideal equidistant lens estimate unless `--pi-bundle` is supplied):

```sh
.venv/bin/python -m scripts.sim_camera_flight --output /tmp/camera-flight
```

| Flag | Effect |
| --- | --- |
| `--scene` | `green` (default), `purple`, `yellow-square`, `yellow-triangle-down`, `yellow-triangle-up` |
| `--esc-1d` | Simulate the one-directional ESC build |
| `--auto-feedback` | Test the first vertical AUTO response (triangle scenes only) |
| `--camera-mount` | Use a camera mount JSON from `configs/` |
| `--serve` | Run only the loopback physics and camera service for a distributed test |
| `--pi-bundle` | Override defaults with an extracted Pi Bundle containing `models/{balloon,goal}.{tflite,json}` and `configs/{lens-calibration,camera_mount,target_sizes}.json` |

The plant in `sim_blimp_plant.py` uses **+Y left** (the rest of the project uses +Y
right), and its mass, drag, buoyancy and thrust values are stated assumptions, not
measurements. `scripts/sim_flight_sensitivity.py` replays a recorded run under
alternate physical assumptions to see which ones matter. Treat simulator results as
a check on logic and signs, not as a prediction of real flight.

![Synthetic 3D simulator camera frames for balloons and goals](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/sim-camera-frames.png)

## Hardware bench checks

| Script | Use |
| --- | --- |
| `scripts/i2c_link_bench.py` | Camera-free reference guidance cycle at 20 Hz over the real I2C link (`--i2c-bus`, `--i2c-address`, `--seconds`) |
| `scripts/record_paused_bench.py` | Records PAUSE telemetry once per second from the laptop station's read-only API (default 300 s) |
| `scripts/run_balloon_hunt_bench.py` | Plays invented `E2` samples offline, or records them on the bench relay |
| `scripts/pi_zero2_resource_probe.py` | Stationary resource and latency measurements on the Pi (read-only HTTP) |
| `scripts/verify_current_models.py` | Model checksums and, with `--smoke`, inference probes |

Final Pi Zero 2 W hardware endurance benchmarks (Dec 6, 2026):

- **10-minute live camera soak (`pi_zero2_resource_probe.py`, 601 samples):** 20.02 FPS
  median, 8,654 background searches (~14.4/s, 68.4 ms median / 99.9 ms max refresh),
  68.7 ms max frame gap, 53.7 C peak SoC temperature, 195.1 MiB minimum available RAM,
  zero throttle events, zero OOM kills, and zero worker errors or restarts.
- **5-minute physical Pi-to-XIAO I2C link soak (`record_paused_bench.py`):** 301/301
  scheduled polls passed, 6,000 controller `E1` acknowledgements at 20 Hz, zero I2C bus
  errors, and verified E-stop latch/reset, link-loss failsafe, and warm reboot recovery.

![Final Pi Zero 2 W 10-minute live endurance soak telemetry](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/zero2w-soak-telemetry.png)

### I2C clock-stretch check

Run this on the real Pi and XIAO pair before any flight:

1. Run `pi-link` with `--motor-i2c-bus 1` for several minutes.
2. Watch **Bus errors** and the ESP32 frame age in the console, and check `dmesg` for
   `i2c-bcm2835` timeout or clock-stretch errors.
3. If errors or bad `E3` CRCs appear, switch to the bit-banged `i2c-gpio` overlay on
   bus 3 (see [[Hardware and Wiring|Hardware-and-Wiring]]) and repeat.

### XIAO serial console

At 115200 baud the firmware accepts `status`, `disarm`, `estop`, `verbose on` and
`verbose off`. The status line includes `mode`, `owner`, `armed`, `failsafe`,
`estop`, `enable` (D9), `ready`, `cycle` (switch cycle owed), `session`, `epoch`, the
four signed motor values `m=`, `airframe`, `esc`, `imu`, `gz`, `pitch`, `roll`, `hal`
(`dry-run` or live) and `hwf` (hardware fault).

## Tethered checkout

From `firmware/dtr_esp32_flight_driver/FLIGHT_INTEGRATION.txt`. Props stay off until
step 7.

1. **Dry-run flash, D9 open.** Serial shows
   `mode=PAUSE armed=0 enable=0 hal=dry-run hwf=0`.
2. **Start `pi-link`.** The session appears on serial and the console shows
   `esp_status.mode = pause`. Run the clock-stretch check here. Then `verbose on` for
   60 s with D9 still open: `imu=ok` should stay steady, `gz` should sit near zero at
   rest and go positive when you turn the nose right.
3. **Arm.** Close D9 (`enable=1`). On **Fly**, select **Resume** and turn on
   **Keyboard control**. Hold **Space** or **Hold to arm and fly** at neutral
   for 2 s and confirm `armed=1`.
4. **Axis signs.** Confirm each signed motor value, then release and watch all four
   ramp to 0:

   | Keys | Motor | Expected |
   | --- | --- | --- |
   | `R` / `F` | `m[0]` lift | positive / negative (0 for down in 1D builds) |
   | `Q` / `E` | `m[1]` yaw | negative / positive |
   | `W` / `S` | `m[2]` forward | positive / negative |
   | `Z` / `X` | `m[3]` capture | positive / negative, with a small `m[2]` counter-thrust |

5. **Every cut.** Open D9, Pause, E-stop, then kill `pi-link` (failsafe in about
   250 ms). Restart `pi-link` and confirm `cycle=1` until D9 is opened and closed.
6. **AUTO in dry run.** Point the camera at a target, request Autonomous, and check
   `owner=vision`, `airframe=4fan` and the yaw sign. Take over with **Space** or **Take Over**.
7. **Flight build.** Reflash with `DTR_BENCH_DRY_RUN=0`, props off and ESC batteries
   disconnected. Connect the ESC batteries, repeat steps 3 to 5, and confirm the ESCs
   arm cleanly at `1500 us` (3D build) or `1000 us` (1D build).

## Flight progression

This sequence describes the intended test plan. The final retest result and
build remain unconfirmed.

1. Tethered manual flight: signs, trim, takeover and every cut.
2. AUTO `SEARCH` only: check the scan direction, step timing and altitude sweep.
3. `TRACK` and `FAN_ON` on a hand-held balloon.
4. `ENTER` and `AVOID` against real goals of both colors.

The gains in `dtr_config.h` are marked provisional in the source. Re-tune them in
tethered flight on your own airframe before trusting the numbers on
[[Autonomous Flight Control|Autonomous-Flight-Control]].

## Related pages

- [[Deployment and Operations|Deployment-and-Operations]] for flashing and service setup.
- [[System Architecture|System-Architecture]] for the failure table these tests cover.
