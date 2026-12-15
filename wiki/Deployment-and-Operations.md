# Deployment and Operations

This page covers getting the three computers from a blank state to flight, and the
checklists we used on competition day. Wiring is on
[[Hardware and Wiring|Hardware-and-Wiring]] and the bench checkout is on
[[Bench Testing and Verification|Bench-Testing-and-Verification]].

```mermaid
flowchart LR
    A["Flash Pi OS<br/>64-bit Lite"] --> B["Hotspot profile<br/>+ dtr-hotspot-boot"]
    B --> C["Camera lab service<br/>pi_flight_lab.py :8771"]
    C --> D["pi-link service<br/>UDP 47110 + I2C"]
    E["Flash XIAO<br/>dry run first"] --> F["Tethered checkout"]
    D --> F
    G["Laptop kit<br/>Verify, then Start"] --> F
    F --> H["Flight"]
```

## Raspberry Pi Zero 2 W

### Operating system

1. Write **Raspberry Pi OS Lite (64-bit)** with Raspberry Pi Imager. Set a user, SSH
   and locale in the Imager settings.
2. Enable I2C (`sudo raspi-config`, Interface Options, I2C), which sets
   `dtparam=i2c_arm=on`. If the clock-stretch check fails later, switch to the
   `i2c-gpio` overlay on bus 3 as described on
   [[Hardware and Wiring|Hardware-and-Wiring]].
3. Install the camera stack (`python3-picamera2`), OpenCV, NumPy and Pillow from apt.
   For the optional HC-SR04, install and enable `pigpiod`.

### TensorFlow Lite runtime

The Pi runs no Python TensorFlow. It loads the TensorFlow Lite C library through
`src/dtr/native_tflite.py`:

- Build `libtensorflowlite_c.so` from TensorFlow **2.20.0** with
  `scripts/tflite_rebuild/build-arm64.sh`. The script must run on native arm64 Linux
  (a Debian Trixie container pinned by digest) and takes a work directory, an output
  directory and the container image as arguments.
- Check the build with `scripts/tflite_rebuild/verify_parity.py`.
- Point `DTR_TFLITE_LIBRARY` at the library in the service environment.

### Hotspot

`scripts/pi_hotspot_profile.py` writes a NetworkManager access point profile. It never
installs or activates it, and the passphrase comes from a private file:

```sh
python3 scripts/pi_hotspot_profile.py \
  --password-file /path/to/private/passphrase \
  --ssid DTR-Drone-Bench \
  --output /path/to/dtr-drone-link.nmconnection
```

The default address is `192.168.50.1/24` on `wlan0`. Install the profile into
`/etc/NetworkManager/system-connections/` (root only, mode `0600`), then install
`scripts/pi_hotspot_boot.py` to `/usr/local/libexec/dtr-hotspot/` and enable
`dtr-hotspot-boot.service` with the profile's UUID in place of
`REPLACE_WITH_CONNECTION_UUID`.

### Services

Templates live in `network/service/`. Replace the example paths with your own
install directory.

| Unit | Type | What it runs |
| --- | --- | --- |
| `dtr-hotspot-boot.service` | system, oneshot | Brings up the hotspot after NetworkManager starts |
| `dtr-camera-lab.service` (Zero 2 W variant: `dtr-camera-lab-zero2w.service.example`) | user | `pi_flight_lab.py --capture-mode raw --port 8771 --balloon-limit 4 --search-niceness 10 --lens-calibration ...` |
| `pi-link.service` | system | `start-pi-link.sh` |

The camera lab unit pins single threads for OpenCV, TFLite, OpenMP and OpenBLAS, sets
`MALLOC_ARENA_MAX=2`, and restarts on failure. Add
`--ultrasonic-trig 23 --ultrasonic-echo 24` to its command line when the HC-SR04 is
fitted, and `--camera-mount configs/camera_mount_split_d_45mm.json` (or the E file)
to match the camera layout.

`start-pi-link.sh` waits up to 90 s for `192.168.50.1` on `wlan0`, keeps the newest 30
session journals, adds `--motor-i2c-bus 1` when `/dev/i2c-1` is readable and
writable, and starts `pi-link` on port 47110, paused. The unit runs it with
`GOMEMLIMIT=24MiB`, `GOMAXPROCS=2`, `Nice=-10` and a lowered OOM score so the safety
link keeps running if vision is under load.

Build `pi-link` for the Pi from any machine:

```sh
cd network
CGO_ENABLED=0 GOOS=linux GOARCH=arm64 go build -o pi-link ./cmd/pi-link
```

Copy it, `start-pi-link.sh` and the 32-byte `ground.key` (mode `0600`) into the service
directory.

### Models and Pi prerequisites

The `dtr-camera-lab-zero2w.service.example` template expects an install directory
holding:

1. **Source:** `scripts/pi_flight_lab.py`, `scripts/lab_session.py`, and `src/dtr/`.
2. **Models (`v1.1.0` flight pair):** copy `models/v1.1.0/balloon/student.float.tflite`
   and `models/v1.1.0/goal/student.float.tflite` **together with their adjacent
   `.json` metadata sidecars** (matching `models/v1.1.0/manifest.json` and
   `make webcam`). Run `python3 scripts/verify_current_models.py` on the source tree
   before copying.
3. **ARM64 TensorFlow Lite C runtime (`DTR_TFLITE_LIBRARY`):** build
   `libtensorflowlite_c.so` with `scripts/tflite_rebuild/build-arm64.sh` or download
   `runtimes/arm64/libtensorflowlite_c.so` from
   [CaswellRyder/d-shift-models](https://huggingface.co/CaswellRyder/d-shift-models).
4. **Configs & lens calibration:** copy `configs/camera_mount*.json`,
   `configs/target_sizes.json`, and your `lens-calibration.json` generated with
   `scripts/calibrate_lens.py` (or omit `--lens-calibration` to fall back to the
   nominal equidistant lens estimate).

### December installation differences

The semester source starts the camera lab on yellow. **Test** can request
`/api/snapshot.jpg` through the Pi portal. The December 10 local kit also
starts on yellow, but its camera lab lacks that route. Working telemetry
alone cannot confirm that preview is available.

The team's field installation used a private lens profile and estimated
camera offset. The public `configs/camera_mount.json` is a zero-offset
template. Measure your own camera position and follow the
[lens calibration guide](https://github.com/CaswellRyder/D-SHIFT/blob/main/docs/LENS_CALIBRATION.md).

## XIAO ESP32-S3 firmware

**Remove props and disconnect ESC power before every upload.**

### Arduino IDE

1. Install the **esp32 by Espressif** boards package, version **3.3.12**.
2. Board: **XIAO_ESP32S3**. Set **USB CDC On Boot: Enabled** so the serial console
   works over USB-C.
3. Open `firmware/dtr_esp32_flight_driver/dtr_esp32_flight_driver.ino`.
4. For the first flash, set `DTR_BENCH_DRY_RUN` to `1` in `dtr_config.h`. The dry-run
   build runs the full arbiter and guidance but never drives the ESC pins.
5. Upload, open the serial monitor at 115200, and expect
   `mode=PAUSE armed=0 enable=0 hal=dry-run hwf=0`.

### arduino-cli

```sh
arduino-cli core install esp32:esp32@3.3.12 \
  --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json

# Dry run
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3 \
  --build-property 'compiler.cpp.extra_flags=-DDTR_BENCH_DRY_RUN=1' \
  firmware/dtr_esp32_flight_driver

# Flight build (defaults: 4-fan, 3D ESCs, BNO055 over UART)
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3 firmware/dtr_esp32_flight_driver

arduino-cli upload -p /dev/cu.usbmodemXXXX --fqbn esp32:esp32:XIAO_ESP32S3 \
  firmware/dtr_esp32_flight_driver
```

### Build flags

| Flag | Default | Meaning |
| --- | --- | --- |
| `DTR_BENCH_DRY_RUN` | `0` | `1` computes outputs but never writes ESC PWM |
| `DTR_AIRFRAME_4FAN` | `1` | Four centerline fans (lift, yaw, forward, capture) |
| `DTR_ESC_3D_MODE` | `1` | Both profiles span `1000..2000 us`. Bidirectional mode uses `1500 us` neutral. One-way mode (`0`) idles at `1000 us`. |
| `DTR_IMU_ENABLED` | `1` | Use the BNO055 for yaw damping |
| `DTR_IMU_UART` | `1` | BNO055 over UART on `D6`/`D7`; `0` uses I2C on `Wire1` (`D2`/`D10`) |

Go from dry run to the flight build only after steps 1 to 6 of the tethered checkout
pass.

## Laptop ground station kit

The operator laptop does not need the repo, Go or Python. Build a portable kit once:

```sh
python3 scripts/package_ground_station.py \
  --key-file /path/to/private/ground.key \
  --output /path/to/new/kit-folder
```

It cross-builds `laptop-link` for both Apple silicon and Intel Macs and writes:

| File | Purpose |
| --- | --- |
| `Verify Kit.command` | Checks every program file against the kit manifest |
| `Start Ground Station.command` | Finds the Wi-Fi interface, starts `laptop-link` and opens `http://127.0.0.1:8782` once the station owns the port |
| `README.txt` | Operator instructions |
| `private/ground.key` | The pairing key (excluded from the manifest) |

The kit contains the pairing key. Keep it private and never put it in a release or a
shared link.

**Operator steps:**

1. Copy and extract the kit on the flight laptop.
2. Run **Verify Kit.command**. Every program file must verify OK.
3. Power the Pi and join **DTR-Drone-Bench**.
4. Run **Start Ground Station.command** and leave its Terminal window open. Closing the
   browser does not stop the station; Control-C in that Terminal does.

**macOS Local Network permission.** On macOS 15 and later, a program that talks to
devices on the local network needs the Local Network permission. When the station is
started from **Start Ground Station.command**, it runs under Terminal and uses
Terminal's permission. If the console stays on "Connecting" while the laptop is on
`DTR-Drone-Bench`, open **System Settings > Privacy & Security > Local Network** and
turn Terminal on, then restart the station.

If Gatekeeper blocks a copied script or binary, check the kit checksum first and then
approve that one file in **System Settings > Privacy & Security**. Do not disable
Gatekeeper globally.

The raw capture transfer and processing panel needs the separate laptop Python
environment and the `--capture-dir`, `--capture-python` and `--capture-processor`
flags, so it is not part of the basic kit.

## Pre-flight checklist

Run this before every flight session:

- [ ] Props off. Battery-level disconnect works.
- [ ] Pi boots, `DTR-Drone-Bench` is visible, laptop joins it.
- [ ] Console connects; vision source shows Ready with a sensible FPS and frame age.
- [ ] ESP32 badge shows connected, `PHYSICAL_ENABLE` follows the D9 switch.
- [ ] **Bus errors** stays at zero for a few minutes (clock-stretch check).
- [ ] BNO055 reports `imu=ok`; `gz` goes positive on a right turn by hand.
- [ ] Correct goal color selected (Yellow goal or Orange goal).
- [ ] Resume, arm (2 s hold), check each axis sign, release to neutral.
- [ ] Test every cut: D9, Pause, E-stop and Reset E-stop, Disarm.
- [ ] Props on. Battery trimmed so the suspended vehicle hangs level.

## Competition day

Our team used these assumptions for Defend the Republic. Check the rules for your own class.

- **Launch and return.** The blimp starts from and returns to its own launch area.
  There is no landing step in the autonomous loop.
- **Manual windows are short.** Manual control was allowed only in limited windows of
  about 30 s, so the vehicle has to search, capture and score on its own. The
  operator's job during autonomy is to watch the mission banner and the Caught and
  Scored counters, and to be ready on **Space**, **Pause** and **E-stop**.
- **The goal color flips at halftime** when teams swap ends. Change it on the console
  with the **Yellow goal / Orange goal** switch during the break. Nothing else needs
  to change.
- **After a score**, the mission resets itself and starts hunting again. If a human
  repositions the vehicle, use Pause, move it, then Resume and Autonomous again (the
  new epoch is required by design).
- **Red and blue blimps are opponents**, not targets. The balloon model only accepts
  green and purple.

Per-round sequence:

1. Pi on, laptop on `DTR-Drone-Bench`, console connected.
2. Pick the goal color.
3. On **Fly**, resume, close D9 and turn on **Keyboard control**. Hold
   **Space** or **Hold to arm and fly** at neutral for 2 s.
4. Click **Autonomous**. Watch for the 2.5 s launch climb, then the search pattern.
5. On any trouble: **Space** to take over, **Esc** to pause, **E-stop** to cut.
6. End of round: Pause, Disarm, open D9, battery off.

## Related pages

- [[System Architecture|System-Architecture]] for how the services connect.
- [[Ground Station and 3D Console|Ground-Station-and-3D-Console]] for the console in
  detail.
- [[Mechanical Split-Deck CAD|Mechanical-SplitDeck-CAD]] for assembly and trim.
