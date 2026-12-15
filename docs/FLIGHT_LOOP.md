# Flight vision loop

The Pi Zero 2 W runs `scripts/pi_flight_lab.py` as `dtr-camera-lab.service`.
Each frame updates a color tracker, merges a slower neural search, and emits
one mission message. `dtr-pi-link.service` reads that telemetry and, when
`/dev/i2c-1` is openable, writes I2C v2 to the ESP32. The lab process itself
does not open the motor bus.

The [lab kit](../lab_kit/README.md) shares frame processing for recordings. It
does not start `pi-link`.

## Source

| Component | Path | Role |
| --- | --- | --- |
| Tracker and mission | `src/dtr/flight.py` | Association, capture confirmation, goal commit, message fields |
| Frame step | `src/dtr/flight_pipeline.py` | Order of tracker, search merge, optional sonar gate, telemetry |
| Search worker | `src/dtr/search_worker.py` | Model load and asynchronous full-frame search |
| Camera lab | `scripts/pi_flight_lab.py` | Camera or replay, loopback HTTP on port 8771 |
| Camera transform | `scripts/pi_flight_loop.py` | 180 degree `hflip` and `vflip` before detection |
| Motor bridge | `network/pibridge/` | 24-byte `E1` / `E2` / `E3` and optional `E4` / `E5` diagnostics when `--motor-i2c-bus` is set |
| Flight driver | `firmware/dtr_esp32_flight_driver/` | Arbiter, launch climb, search, fans |

`encode_i2c` in `src/dtr/flight.py` is the older 20-byte `0xD7` packet. The
flight driver does not consume it. Live motors use the 24-byte I2C v2 frames
built in `network/pibridge`.

## What the mission emits

Balloon labels in this loop are `green_balloon` and `purple_balloon`, matching
`models/v1.1.0/balloon/`. Goal labels are the orange and yellow circle, square
and triangle classes. The Pi camera lab starts with `goal_color` set to
`yellow`. The operator can change it on the console under **Fly**.

Phases run balloon, then capture, then goal, then back to balloon.

| Command | When |
| --- | --- |
| `SEARCH` | No fresh target, and the short `LOST` hold (2 s) has ended. |
| `TRACK` | A target is visible but not yet inside the capture or score gate. |
| `LOST` | The last target dropped out and the hold timer is still running. |
| `FAN_ON` | Capture phase. Front-fan suction is requested. |
| `ENTER` | The selected goal is inside the score gate, then for `enter_commit_s` (3 s) after commit. |
| `AVOID` | A goal of the other color is the best target while hunting the goal. |

Vision confirms a capture on its own (`auto_capture`, default on). The balloon
must read at least `capture_close_size` (0.25 of the frame width). After
`capture_min_dwell_s` (1.6 s), confirmation fires if that balloon then leaves
the tracker, or if it is still that large when `capture_confirm_s` (2.4 s)
elapses. A miss below `capture_miss_size` for 1.5 s, or a 4 s timeout, returns
to balloon search with the fan off.

The optional Elegoo HC-SR04 gate in `src/dtr/ultrasonic.py` can also mark the
balloon captured: capture phase, a balloon seen within 1.5 s, and three fresh
echoes at or under the capture distance (default 25 cm, flags
`--ultrasonic-trig` and `--ultrasonic-echo` on the lab). Without those flags
the vision rule is the only capture confirmation. A missing `pigpiod` fails
the sonar closed and leaves vision in charge.

After the 3 s goal commit, `auto_score_reset` calls `scored()` and the phase
returns to balloon so the next search starts without a console click. The
ESP32 blow pulse is its own timer (1.5 s coast, then 1.0 s reverse). The Pi
commit and the ESP32 blow overlap. They are not the same clock.

The 2.5 s launch climb is not a Python command. The ESP32 starts it on the
first AUTO entry of an arming while the phase is balloon and the fan request
is clear. Pause, failsafe, E-stop, or opening D9 clears that latch so the next
arming can climb again. A post-score return to balloon does not repeat the
climb until the driver is disarmed.

Search yaw direction on `E2` is a hint. The driver spins right unless
`E2_SEARCH_LEFT` is set, then runs the four-cycle altitude sweep described in
[ESP32 control semantics](ESP32_CONTROL_SEMANTICS.md).

Thresholds live in `MissionConfig` in `src/dtr/flight.py` and in
`dtr_config.h`. Older October timing notes do not override those files.
