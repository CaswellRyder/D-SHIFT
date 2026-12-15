# Go Ground Link and Operator Console

Go owns the authenticated UDP ground link (protocol v5, port `47110`), the Pi-to-ESP32 I2C v2 bridge (`E1`/`E2`/`E3` with optional `E4`/`E5` diagnostics at slave `0x42`), and the embedded laptop operator console (`http://127.0.0.1:8782`). There are zero third-party Go dependencies.

```mermaid
flowchart LR
    Python["Pi Python vision (:8771)"] -->|loopback HTTP telemetry| Pi["Go pi-link"]
    Pi <-->|I2C v2 24B CRC-8 :0x42| ESP["XIAO ESP32-S3 flight driver"]
    Pi <-->|UDP v5 HMAC-SHA256 :47110| Laptop["Go laptop-link"]
    Console["Browser 3D Console / linkctl"] <-->|Loopback HTTP 127.0.0.1:8782| Laptop
    Pi --> Log["Pi JSONL journal"]
```

## Binaries

- `cmd/pi-link` runs on the Raspberry Pi Zero 2 W (`linux/arm64`). It polls `http://127.0.0.1:8771/api/telemetry`, authenticates UDP v5 packets on `192.168.50.1:47110`, optionally serves the Pi hotspot info portal on `192.168.50.1:8782`, and when `--motor-i2c-bus 1` (or `3`) is passed, drives the XIAO ESP32-S3 over I2C (`E1` control, `E2` live vision guidance, `E3` controller status, `E4` diagnostic request and `E5` diagnostic reply).
- `cmd/laptop-link`: Runs on the operator laptop. Connects over the selected Wi-Fi interface (`--interface en0`) to `192.168.50.1:47110` and serves the embedded web console (`web/index.html`, `app.js`, `mode.js`, `manual.js`, `spatial.js`, `style.css`) and local JSON API on `127.0.0.1:8782`.
- `cmd/linkctl`: CLI client for querying `/api/state` and issuing manual, mode, pause, resume, E-stop, disarm, or mission commands against `laptop-link`.

## Console Features (`http://127.0.0.1:8782`)

- **Check** shows readiness and the next step. **Test** groups link, motor, IMU and camera checks. **Captures** handles raw recordings.
- **Camera preview** uses HTTP snapshots through the [Pi portal](pibridge/portal.go). See the [console guide](../docs/WIFI_CONSOLE.md) for version compatibility.
- **Fly** offers `Manual` and `Autonomous` modes, `Yellow goal` / `Orange goal` selection, `Pause (Esc)`, `E-stop`, `Resume`, `Reset E-stop`, and `Disarm`. Pressing `Space` in Autonomous immediately takes over manual control.
- **Live 3D spatial target map (`web/spatial.js`):** Interactive body-frame 3D floor grid (`1 m` cells, orbit drag plus `3D`, `Top`, and `Side` presets) displaying the blimp FOV frustum, color-coded balloon/goal markers (`body_m` `[forward, right, up]`), altitude drop-lines, fading tracking trail, avoid hazards, and a `320x240` camera reticle inset.
- **Mission brain & timeline:** Live 6-stage stepper (`Search -> Track -> Capture -> Caught! -> Seek Goal -> Score`), capture/score counters, and timestamped transition log.
- **Manual control and arming** · Select **Resume** if paused, close `D9`, turn on **Keyboard control**, and hold `Space` or **Hold to arm and fly** at neutral for 2 seconds to arm, then fly `W/S`, `A/D`, `Q/E`, `R/F`, and `Z/X` (capture suction / blow). On the four-fan build, `A/D` and `Q/E` both turn the blimp through the yaw fan.

## Build and Test

Requires Go 1.25+ and Node.js 22+ (for dashboard unit tests). Run from `network/`:

```sh
go test -race ./...
go test -race -tags=paired_sim ./...
go vet ./...
node --test laptop/web/*.test.mjs

go build -trimpath -o bin/laptop-link ./cmd/laptop-link
go build -trimpath -o bin/linkctl ./cmd/linkctl
CGO_ENABLED=0 GOOS=linux GOARCH=arm64 go build -trimpath -o bin/pi-link ./cmd/pi-link
```

## Shared Key

Both peers require the same 32-byte raw HMAC key file with mode `0600`. Keep it outside source control:

```sh
umask 077
openssl rand -out ground.key 32
chmod 600 ground.key
```

## Running

On the Pi Zero 2 W (normally managed by `service/pi-link.service.example` and `service/start-pi-link.sh`):

```sh
./pi-link \
  --bind 192.168.50.1 --port 47110 \
  --key-file /path/to/dtr-ground-station/ground.key \
  --journal /path/to/dtr-ground-station/journals/run.jsonl \
  --portal-listen 192.168.50.1:8782 \
  --source-url http://127.0.0.1:8771/api/telemetry \
  --motor-i2c-bus 1
```

On the flight laptop (join `DTR-Drone-Bench` Wi-Fi first; on macOS, launch from Terminal so Local Network access to `192.168.50.1` is allowed):

```sh
./laptop-link \
  --peer 192.168.50.1:47110 \
  --key-file /path/to/ground.key \
  --journal /path/to/laptop.jsonl \
  --listen 127.0.0.1:8782 \
  --interface en0 \
  --lab-url http://127.0.0.1:8771
```

## Related Docs

- [Ground link specification](../docs/GROUND_LINK.md)
- [Wi-Fi console guide](../docs/WIFI_CONSOLE.md)
- [ESP32 control semantics](../docs/ESP32_CONTROL_SEMANTICS.md)
- [Flight laptop setup](../docs/FLIGHT_LAPTOP_SETUP.md)
- [GitHub Wiki: Ground Station and 3D Console](../wiki/Ground-Station-and-3D-Console.md)
