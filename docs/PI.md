# Pi Zero 2 W

The flight computer is a Raspberry Pi Zero 2 W running 64-bit Raspberry Pi OS
(`arm64`) and a native TensorFlow Lite C library (`DTR_TFLITE_LIBRARY`). Two
user-facing services run on it:

| Unit | Template | Role |
| --- | --- | --- |
| `dtr-camera-lab.service` | `network/service/dtr-camera-lab-zero2w.service.example` | `scripts/pi_flight_lab.py` on `127.0.0.1:8771`. Camera at 320x240, 180 degree mount correction, balloon and goal TFLite models. |
| `dtr-pi-link.service` | `network/service/pi-link.service.example` and `start-pi-link.sh` | UDP protocol v5 on `192.168.50.1:47110`, paused at start, I2C motor bus when `/dev/i2c-1` is available. |
| `dtr-hotspot-boot.service` | `network/service/dtr-hotspot-boot.service.example` | Persistent `DTR-Drone-Bench` access point. See [hotspot boot](PI_HOTSPOT_BOOT.md). |

Build `pi-link` with `CGO_ENABLED=0 GOOS=linux GOARCH=arm64`. The older
`GOARCH=arm GOARM=6` binary is for the original Pi Zero W and does not belong
on this board.

The camera lab example unit records the practice tree under
`/home/pacman/flight-lab-practice-20261109`. Install the same flags against the
tree you actually deploy: `--capture-mode raw`, balloon and goal `.tflite`
paths, `--port 8771`, and the lens calibration JSON. Optional HC-SR04 flags are
`--ultrasonic-trig` and `--ultrasonic-echo`. Echo is a 5 V pin. Use the divider
in `src/dtr/ultrasonic.py` before it touches a GPIO.

## Runtime package

`dtr.runtime` needs Python 3, NumPy, Pillow, and an inference backend. On the
Pi that backend is the native TFLite C API (`tflite_runtime` or
`native_tflite`). Input is RGB uint8. The runtime resizes crops, applies the
quantization scale and zero point, runs integer or float inference, and
dequantizes classifier outputs.

Check frozen bytes from a checkout with `python3 scripts/verify_current_models.py`.
The v1 goal student is Context-16K FP32 (16,183 parameters). The v1 balloon
student is Tiny-6K INT8 (6,131 parameters) with green and purple classes.
Those files live in `models/v1.0.0/`. The v1 manifest also names an ARMv6
runtime zip used on the original Zero W. The Zero 2 W uses its own arm64
library. Do not overwrite either set of weights.

## Earlier Zero W check

On 2026-10-05 a Raspberry Pi Zero W Rev 1.1 (`armv6l`, 32-bit) passed OV5647
detection and a 320x240 capture, and the native C API matched 30 golden crops
from the Mac. That board is not the flight computer. Camera orientation for
the upside-down mount is in [camera orientation](CAMERA_ORIENTATION.md).

Mac timings are not Pi frame rates. A box around a goal is not the opening
the blimp flies through. Motor safety stays on the ESP32: D9, the arm hold,
Pause, E-stop, and the 250 ms E1 failsafe.
