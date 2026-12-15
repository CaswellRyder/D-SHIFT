# System Architecture

D-SHIFT splits the blimp into three computers with a clear owner for each job:

- **Raspberry Pi Zero 2 W** sees. It runs the camera, the detectors, the tracker and
  the mission state machine, and turns what it sees into body-relative guidance.
- **XIAO ESP32-S3** flies. It owns the motors, the mode arbiter, the watchdogs, the
  closed-loop yaw damping and the autonomous guidance law. Nothing reaches an ESC
  without passing its checks.
- **Laptop** supervises. The operator picks the goal color, resumes, arms, starts
  autonomy and can take over or cut the motors at any time.

The Pi never writes PWM and the laptop never talks to the ESP32 directly. Each hop
has its own sequence numbers, freshness limits and failure behavior, so losing any
one link drives the vehicle toward neutral instead of leaving the last command
running.

## Data flow

```mermaid
flowchart LR
    subgraph PI["Raspberry Pi Zero 2 W"]
        CAM["Pi camera<br/>1296x972 binned to 320x240, 20 FPS"]
        TRK["ColorTracker<br/>every frame"]
        SW["SearchWorker subprocess<br/>OpenCV proposals + TFLite crops"]
        FP["FlightPipeline + Mission<br/>SEARCH / TRACK / LOST / FAN_ON / ENTER / AVOID"]
        LAB["pi_flight_lab.py<br/>HTTP 127.0.0.1:8771"]
        LINK["pi-link (Go)<br/>UDP 47110 + I2C master"]
        CAM --> TRK --> FP
        CAM --> SW --> FP
        FP --> LAB -- "GET /api/telemetry every 100 ms" --> LINK
    end
    subgraph ESP["Seeed XIAO ESP32-S3"]
        ARB["FlightArbiter<br/>ESTOP > FAILSAFE > PAUSE > MANUAL > AUTO"]
        GUI["AutoGuidance<br/>50 Hz"]
        HAL["MotorConditioner + LEDC<br/>50 Hz, 14-bit"]
        ARB --> GUI --> HAL
        ARB --> HAL
    end
    IMU["BNO055<br/>UART 115200, IMUPLUS"] --> GUI
    LINK -- "I2C v2 @ 0x42<br/>E1 + E2 every 50 ms" --> ARB
    ARB -- "E3 status" --> LINK
    LINK -- "E4 diagnostic request" --> ARB
    ARB -- "E5 diagnostics" --> LINK
    HAL --> ESC["4x 3D ESCs<br/>lift / yaw / forward / capture"]
    D9["D9 enable switch"] --> ARB
    LAPTOP["Laptop 3D Flight Console<br/>laptop-link, http://127.0.0.1:8782"] <-- "UDP v5, HMAC-SHA256" --> LINK
```

### What crosses each boundary

| Link | Direction | Content | Rate |
| --- | --- | --- | --- |
| Camera to tracker | Pi internal | 320x240 RGB frame | 20 FPS |
| Tracker to search worker | Pi internal | Shared-memory frame plus phase (`balloon`, `capture`, `goal`) | Whenever the worker is idle |
| `pi_flight_lab.py` to `pi-link` | Pi loopback HTTP | Vision JSON: phase, goal color, intent, target vector, avoid target, FPS, lens and mount status | Polled every 100 ms in flight (200 ms on the bench) |
| Laptop to Pi | UDP v5 | Poll, Manual, Mission, Safety, Mode packets | Browser input sampled at up to 10 Hz |
| Pi to ESP32 | I2C v2 | `E1` (mode, epoch, arming flags, manual axes) and `E2` (live vision guidance, `source='V'`) | Every 50 ms |
| ESP32 to Pi | I2C v2 | `E3` (actual mode, owner, ack, freshness and safety flags) | Read back every cycle |
| Pi to ESP32 and back | I2C v2 | `E4` request and `E5` firmware, IMU and output diagnostics | Normally every 500 ms |
| ESP32 to ESCs | PWM | Four pulse widths, `1000..2000 us` with `1500 us` neutral in 3D mode | 50 Hz |
| BNO055 to ESP32 | UART | Gyro and Euler burst (12 bytes from `0x14`) | Polled at 50 Hz |

The camera preview follows a separate HTTP path. The laptop requests a JPEG
from the Pi portal, which reads the camera lab snapshot. The target map uses
telemetry, so it can update while the camera preview is unavailable.

## Timing budget

| Stage | Budget or limit | Where it is set |
| --- | --- | --- |
| Camera frame | 50 ms (20 FPS) | `scripts/pi_flight_lab.py` |
| Color tracker update | A few ms per frame, runs every frame | `ColorTracker` in `src/dtr/flight.py` |
| Full neural search | About 0.36 s (goal) and 0.80 s (balloon, 4 crops) median, measured on the single-core Zero W; results describe a frame that old, so the tracker matches them by capture time | `src/dtr/search_worker.py` |
| Confirmation freshness for `FAN_ON` / `ENTER` | 0.8 s (`fresh_s`), or up to 2.5 s while the track is continuously followed (`follow_s`) | `MissionConfig` |
| Vision source poll | 100 ms, 350 ms HTTP timeout | `network/pibridge/source.go` |
| `E1` / `E2` send period | 50 ms | `motorPeriod` in `network/pibridge/motor.go` |
| UDP command freshness | 300 ms (packet must echo a Pi tick no older than this) | `FreshMS` in `network/protocol/types.go` |
| Manual hold expiry on the Pi | 300 ms | `ManualTimeoutMS` |
| Laptop session lease | 2 s | `SessionTimeoutMS` |
| AUTO consent lease | 600 ms of laptop polls confirming the AUTO epoch | `autoConsentLeaseMS` in `server.go` |
| ESP32 control tick | 20 ms (50 Hz) | `kControlPeriodMs` |
| `E1` silence before FAILSAFE | 250 ms | `kE1TimeoutMs` |
| Manual lease on the ESP32 | `ttl_10ms x 10`, capped at 250 ms | `kManualLeaseMaxMs` |
| `E2` vision freshness | 400 ms | `kE2TimeoutMs` |
| AUTO entry window | 400 ms for a live `'V'` frame to confirm the request | `kAutoEntryWindowMs` |
| IMU sample age | 150 ms | `kImuSampleStaleMs` |
| Arming hold | 2 s at neutral | `kArmHoldMs` |

The design rule is that every stage downstream is faster than the one feeding it, and
every stage has a timeout shorter than the time it takes a slow blimp to get into
trouble. The ESP32 reacts to a dead Pi in 250 ms. The Pi reacts to a dead laptop in
300 ms for manual input and 2 s for the session.

## Failure and safety boundaries

| Failure | Detected by | Result |
| --- | --- | --- |
| Operator presses E-stop | Laptop, then Pi, then ESP32 | ESP32 latches ESTOP from any CRC-valid `E1` requesting it, even before session checks; motors cut to zero at once. Reset needs `PAUSE + RESET_ESTOP` at a newer epoch and leaves the vehicle paused. |
| D9 enable switch opens | ESP32, raw read every loop | Immediate hard cut and disarm, no debounce on the cut. |
| Pi stops sending `E1` | ESP32 | FAILSAFE after 250 ms: disarm, soft ramp to neutral at 5/s, PAUSE latched. |
| Vision goes stale in AUTO | ESP32 | Motors ramp to neutral after 400 ms; mode stays AUTO with `VISION_FRESH=0`. |
| Laptop stops polling in AUTO | Pi | Pause after the 600 ms consent lease lapses. |
| Laptop session lost | Pi | Pause after 2 s; a new session starts paused. |
| Pi process restarts | ESP32 | New session disarms and requires the D9 switch to be opened and closed (each state held 40 ms). |
| PWM write fails | ESP32 | Every channel idled and arming inhibited until restart. If idle also fails, the pin is detached and held LOW (`hwf=1`). |
| BNO055 missing or wrong mode | ESP32 IMU driver | Gyro marked invalid; guidance falls back to vision-rate damping. The driver retries every 1 s and alternates RX/TX pins. |
| Simulated or replayed guidance | ESP32 | `E2` with `source='S'` is logged only and never moves the motors. |

None of the status bits report measured thrust. `E3` reports what the ESP32 software
decided, not ESC response, RPM or motion. The D9 switch is a signal cutoff, not a
battery disconnect, so the airframe also carries a separate battery-level kill.

## Coordinate conventions

| Frame | Axes | Used by |
| --- | --- | --- |
| Body command | forward, right, up, yaw (yaw positive = turn right), each in `[-1, 1]` | `E1` manual axes, `BodyCmd` |
| Target vector | `yaw_deg` (positive right), `elev_m` (positive up), `travel_m` (forward distance) | Mission messages, `E2` (`yaw_cd`, `elev_cm`, `travel_cm`) |
| Body position | `[forward_m, right_m, up_m]` (`body_m`) | `flight_telemetry.py`, `spatial.js` |
| Deck CAD | X forward from the lift fan axis, Y right, Z up from the deck underside (mm) | `mechanical/splitdeck-mount/airframe.json` |
| Plant simulator | +Y left | `scripts/sim_blimp_plant.py` (negate Y when converting) |

See [[Autonomous Flight Control|Autonomous-Flight-Control]] for the guidance law and
[[Ground Station and 3D Console|Ground-Station-and-3D-Console]] for the operator side.
