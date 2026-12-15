# Autonomous Flight Control

Autonomy is split between the two onboard computers:

- The **Pi** decides *what* to do: which target to chase, when to start suction, when
  the balloon is caught, when to commit to a goal. It sends one of six commands with a
  target vector.
- The **ESP32** decides *how* to do it: it turns the command into four motor outputs at
  50 Hz, adds gyro damping, enforces authority limits and slew rates, and stops the
  motors if anything goes stale.

Sources: `src/dtr/flight.py` (`Mission`, `MissionConfig`),
`src/dtr/flight_pipeline.py`, `network/pibridge/guidance.go`,
`firmware/dtr_esp32_flight_driver/dtr_auto_guidance.h`, `dtr_flight_arbiter.h`,
`dtr_flight_protocol.h`, `dtr_config.h`.

## Hands-free mission loop

```mermaid
stateDiagram-v2
    [*] --> Launch: AUTO confirmed (first entry, balloon phase)
    Launch --> Search: 2.5 s climb done
    Search --> Track: balloon confirmed
    Track --> Search: lost for 2.0 s
    Track --> Capture: balloon >= 30% of frame width, fresh, inside funnel
    Capture --> Goal: capture confirmed (camera, or optional sonar)
    Capture --> Search: miss or 4.0 s timeout
    Goal --> Enter: our goal in range and aligned
    Goal --> Goal: wrong color seen, AVOID
    Enter --> Search: 3.0 s commit ends, auto score reset
```

| Mission phase | Pi command (`cmd`) | Meaning on the ESP32 |
| --- | --- | --- |
| balloon | `SEARCH` | Run the scan pattern |
| balloon | `TRACK` | Yaw, climb and drive toward the balloon |
| any | `LOST` | Hold position with gyro braking; a frozen sighting is still reported |
| capture | `FAN_ON` | Suction on, gentler centering, slow forward creep |
| goal | `TRACK` | Carry the balloon toward our goal with suction on |
| goal | `AVOID` | Turn away from a goal of the wrong color |
| goal | `ENTER` | Drive through the hoop, coast, then blow the balloon out |

The goal color (`yellow` or `orange`) is a launch parameter picked in the console. It
is never hard-coded, because the scoring color flips at halftime when teams swap ends.

## Autonomous launch climb

The first time AUTO is confirmed after arming, in the balloon phase with no fan
request, the ESP32 runs a fixed launch climb for **2.5 s** (`kAutoLaunchClimbMs`): up
`0.35`, forward `0.22`, with gyro hold damping on yaw. It runs once per arming. It is
cancelled if vision goes stale.

## Search: 360 degree scan with a vertical sweep

When the Pi sends `SEARCH`, `search_patrol()` in `dtr_auto_guidance.h` runs a repeating
cycle:

1. **Scan.** 6 steps. Each step yaws for 0.9 s at `0.35` and then holds still for 1.0 s
   so the camera and search worker can see a stable image. During the hold the gyro
   brakes residual spin.
2. **Relocate.** 1.4 s forward at `0.24` with a vertical move of `0.25`.
3. **Observe.** 1.0 s hold.

One cycle takes 6 x 1.9 + 1.4 + 1.0 = **13.8 s**.

The default spin is to the **right**. The tail fan's cambered blades push harder in
their forward direction, so right turns are the efficient direction for a blind
search. If the Pi lost a target on the left, it sets `E2_SEARCH_LEFT` and the next scan
steps turn left toward where the target was last seen.

The relocate step alternates altitude in a balanced 4-cycle pattern so the blimp
covers three heights and does not drift up or down over time:

| Cycle | Vertical move | Altitude after relocate |
| --- | --- | --- |
| 1 | up | mid to **high** |
| 2 | down | high to **mid** |
| 3 | down | mid to **low** |
| 4 | up | low to **mid** |

## Tracking and capture

### Pi side (`Mission.step`)

- **Target choice.** In the balloon phase, the biggest confirmed balloon wins (both
  colors have the same physical size), with newest confirmation as the tie break. In
  the goal phase, the **nearest** hoop of our color wins, using `relative_range()`.
- **Freshness.** `FAN_ON` and `ENTER` need a neural confirmation no older than 0.8 s,
  or a track continuously followed by the color tracker for up to 2.5 s with no misses
  and no jumps.
- **Growth check.** The current box may not be more than 1.5x the size the neural
  search last measured. A swollen color box usually means clutter.
- **`FAN_ON` gate.** Balloon width at least **30%** of the frame width, fresh, and inside
  the funnel envelope (half width 0.18 m, vertical window -0.080 m to +0.156 m when a
  camera mount is configured; otherwise centered within 25% of frame center).
- **`LOST`.** For 2.0 s after the target disappears the Pi sends `LOST` with the last
  sighting, aged by the loss time. After that it sends `SEARCH`, with a turn direction
  hint if the last bearing was at least 2 degrees off center.

### ESP32 side (`AutoGuidance::update`)

| Command | Yaw | Up | Forward | Front fan |
| --- | --- | --- | --- | --- |
| `TRACK` | P on bearing + gyro damping | P on elevation | `0.45 x yaw gate x approach scale` | off (or suction if requested) |
| `FAN_ON` | same, gains x 0.6 | same, gains x 0.6 | `0.2 x yaw gate` | suction `+0.5` |
| `ENTER` | P + damping | P | `0.35 x yaw gate`, then coast `0.2` | suction, then blow `-0.55` |
| `AVOID` | `0.35` away from the goal (left if bearing unknown) | 0 | 0 | as requested |
| `LOST` | gyro hold only | 0 | 0 | suction kept in capture/goal phases |

Gains and limits from `dtr_config.h` (marked provisional in the source, to be tuned in
tethered flight):

| Term | Value |
| --- | --- |
| Yaw P | 0.02 per degree outside a 2 degree deadband, clamp 0.45 |
| Elevation P | 0.008 per cm outside a 5 cm deadband, clamp 0.5 |
| Yaw gate | forward thrust scales from 1 at center to 0 at 12 degrees |
| Approach scale | `travel_cm / 150`, clamped to `[0.4, 1]` |
| Live sighting | not lost, and either `FOLLOW_FRESH` or age at most 800 ms |
| AUTO authority | every axis clamped to `+/-0.6` |

A sighting that is not live never produces forward thrust. The ESP32 will not chase a
frozen bearing.

### Capture confirmation (vision only)

After `FAN_ON` starts, the Pi watches the captured balloon (`_observe_capture`):

| Rule | Value |
| --- | --- |
| Minimum dwell before a capture can be declared | 1.6 s |
| Balloon counts as "close" | width at least 25% of frame, same track, fresh |
| Declared caught | close sighting after 1.6 s, and either the balloon has left the view or 2.4 s have passed |
| Declared missed | balloon smaller than 14% of frame width for 1.5 s |
| Hard timeout | 4.0 s |

On success the phase moves to `goal` with the fan kept on. On a miss the phase returns
to `balloon`.

**Optional HC-SR04 gate.** With the sonar enabled, `CaptureProximityGate` can also declare
a capture. It requires the capture phase, a balloon seen within the last 1.5 s, and
**3 distinct consecutive fresh echoes** between 3 cm and the threshold (default 25 cm)
with no timeout in between. Echoes recorded before capture started are ignored. A
stale median or one stray echo off a wall cannot trigger it.

![Dynamic acoustic capture placement study](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/sim3d-acoustics-dynamic.png)

## Scoring and reset

1. **Goal phase.** The Pi sends `TRACK` toward the nearest goal of our color (or
   `AVOID` if only a wrong-color goal is visible).
2. **Commit.** When the goal is within the range at which a square would span 45% of
   the frame, and the opening lines up with the funnel envelope, the Pi switches to
   `ENTER` and holds it for **3.0 s** (`enter_commit_s`), bound to that hoop's track ID.
   If the hoop drops out of view during the pass, the frozen `ENTER` continues.
3. **Pass and blow-out.** On the first usable `ENTER` the ESP32 starts a clock: drive
   through for **1.5 s** (`kEnterCoastMs`) with suction on, then reverse the front fan at
   `-0.55` for **1.0 s** (`kEnterBlowMs`) to push the balloon out through the hoop.
4. **Reset.** When the commit window ends, `auto_score_reset` marks the balloon scored,
   clears the tracks and returns to the balloon phase. The ESP32 goes back to `SEARCH`
   and the hunt starts again with no operator input.

The console's **Bench override** buttons can force `captured` or `scored` by hand for
testing; flight does not need them.

## BNO055 yaw damping

The blimp hangs under a helium envelope and swings like a pendulum, so pure
bearing-based yaw control overshoots. In AUTO the ESP32 reads the BNO055 gyro at 50 Hz
in IMUPLUS mode (accelerometer plus gyro, magnetometer off) and adds a rate damping
term:

| Constant | Value | Use |
| --- | --- | --- |
| `kImuYawKdPerDegS` | 0.014 | Damping while tracking (sized for `Izz` about 0.068 kg m^2) |
| `kImuHoldKdPerDegS` | 0.010 | Spin brake during search holds, `LOST` and the `ENTER` coast |
| `kImuYawDampMaxCmd` | 0.30 | Clamp on the damping term |
| `kImuYawRateDeadbandDegS` | 0.6 deg/s | Below this, no braking |
| `kImuYawRateFilterAlpha` | 0.45 | Low-pass on `gz` |
| `kImuMaxPlausibleDegS` | 500 deg/s | Reject corrupted reads |
| `kImuSampleStaleMs` | 150 ms | Older samples are ignored |

If the IMU is missing or unhealthy, the controller falls back to a derivative of the
vision bearing (`kYawKdPerDegS = 0.003`, clamp 0.15), which is noisier but keeps AUTO
usable.

![Simulated yaw settling with BNO055 IMUPLUS damping vs vision-only](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/bno055-yaw-damping.png)

![3D bidirectional ESC vs 1D unidirectional ESC yaw settling](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/docs/images/yaw-response-3d-vs-1d.png)

## Mode arbiter

The ESP32 arbiter (`dtr_flight_arbiter.h`) ranks modes strictly:

**`ESTOP > FAILSAFE > PAUSE > MANUAL > AUTO`**

```mermaid
stateDiagram-v2
    [*] --> PAUSE: boot (disarmed)
    PAUSE --> MANUAL: MANUAL/AUTO request at a newer epoch
    MANUAL --> AUTO: AUTO request, armed, no axes, live 'V' E2 within 400 ms
    AUTO --> MANUAL: any manual axes or MANUAL request (same frame)
    MANUAL --> PAUSE: Pause
    AUTO --> PAUSE: Pause
    MANUAL --> FAILSAFE: no E1 for 250 ms
    AUTO --> FAILSAFE: no E1 for 250 ms
    FAILSAFE --> PAUSE: E1 resumes (pause latched)
    PAUSE --> ESTOP: E-stop
    MANUAL --> ESTOP: E-stop
    AUTO --> ESTOP: E-stop
    ESTOP --> PAUSE: PAUSE + RESET_ESTOP at a newer epoch
```

Rules that matter in practice:

- **Boot** is PAUSE and disarmed.
- **Resume** only works with a control epoch newer than the one the pause was latched
  at. The laptop's Resume button advances the epoch. Same-epoch requests get
  `CONTROLLER_GATE`.
- **Arming** needs `D9` closed, outputs ready, no switch cycle owed, no latch, and
  `ARM_HOLD` with `DEADMAN` and all axes at zero for **2 s**. After any disarm the arm
  flag must be released once before a new hold counts, so a held key cannot re-arm the
  vehicle across a cutoff.
- **Armed persists** across MANUAL and AUTO. It is lost on disarm request, PAUSE,
  E-stop, FAILSAFE, `D9` open, an output fault or a session change.
- **Takeover** is immediate: any accepted `E1` carrying manual axes or asking for MANUAL
  leaves AUTO in the same frame. Going back to AUTO needs a newer epoch.
- **AUTO entry** must be confirmed by a live camera `E2` (`source='V'`) bound to the
  current epoch within 400 ms. Late vision never starts AUTO by itself.
- **Stale vision in AUTO** ramps the outputs to neutral but stays in AUTO, so motion
  resumes when vision returns.
- **Pause and failsafe** ramp outputs down at 5 full-scale per second. **E-stop, disarm
  and `D9`** zero them at once.

### Slew limits

| Axis | Manual increase | AUTO increase | Any decrease |
| --- | --- | --- | --- |
| Forward | 3.0 /s | 1.8 /s | 5.0 /s |
| Lift | 3.0 /s | 1.5 /s | 5.0 /s |
| Yaw | 2.5 /s | 1.6 /s | 5.0 /s |
| Capture fan | 3.33 /s up (about 300 ms soft start) | same | 5.0 /s |

## I2C v2 wire format

All frames are **24 bytes**, little endian, with no register prefix. Byte 0 is the
magic, byte 1 is the version (`2`), and byte 23 is a **CRC-8** (polynomial `0x07`,
initial value `0x00`) over bytes 0 to 22. Slave address `0x42`, 100 kHz.

### `E1`: Pi to ESP32, control

| Bytes | Field | Type | Notes |
| --- | --- | --- | --- |
| 0 | magic | `0xE1` | |
| 1 | version | `2` | |
| 2-5 | session | u32 | Nonzero; a new value needs `SESSION_SYNC` |
| 6-7 | seq | u16 | Must be newer (wrap-safe) |
| 8-11 | control_epoch | u32 | Never goes backward |
| 12 | requested_mode | u8 | `0` ESTOP, `1` PAUSE, `2` MANUAL, `3` AUTO |
| 13 | flags | u8 | See below |
| 14 | ttl_10ms | u8 | `1..30` with manual axes, else `0` |
| 15-16 | forward_milli | i16 | `-1000..1000` |
| 17-18 | right_milli | i16 | |
| 19-20 | up_milli | i16 | |
| 21-22 | yaw_milli | i16 | Positive = yaw right |
| 23 | crc8 | u8 | |

`E1` flags: `0x01 DEADMAN`, `0x02 MANUAL_AXES_VALID`, `0x04 RESET_ESTOP`,
`0x08 SESSION_SYNC`, `0x10 ARM_HOLD`, `0x20 DISARM_REQ`, `0x40 FAN_SUCTION`,
`0x80 FAN_BLOW`. The two fan flags are exclusive and only valid with `DEADMAN` in
MANUAL.

### `E2`: Pi to ESP32, vision guidance

| Bytes | Field | Type | Notes |
| --- | --- | --- | --- |
| 0 | magic | `0xE2` | |
| 1 | version | `2` | |
| 2-5 | session | u32 | |
| 6-7 | seq | u16 | Separate counter from `E1` |
| 8 | source | u8 | `0x56` `'V'` live camera, `0x53` `'S'` sim/replay (logged only) |
| 9 | cmd | u8 | `0` SEARCH, `1` TRACK, `2` LOST, `3` FAN_ON, `4` ENTER, `5` AVOID |
| 10 | phase | u8 | `0` BALLOON, `1` CAPTURE, `2` GOAL |
| 11 | label | u8 | `0..7`, or `0xFF` none |
| 12 | flags | u8 | See below |
| 13 | control_epoch_low | u8 | Low byte of the current epoch |
| 14-15 | yaw_cd | i16 | Bearing in centidegrees, `INT16_MIN` if missing |
| 16-17 | elev_cm | i16 | `INT16_MIN` if missing |
| 18-19 | travel_cm | u16 | `0xFFFF` if missing |
| 20-21 | age_ms | u16 | Age of the confirmation, `0xFFFF` unknown |
| 22 | lost_100ms | u8 | Time since loss in 100 ms units, `0xFF` not lost |
| 23 | crc8 | u8 | |

`E2` flags: `0x01 YAW_VALID`, `0x02 ELEV_VALID`, `0x04 TRAVEL_VALID`,
`0x08 FAN_REQUESTED`, `0x10 FOLLOW_FRESH`, `0x20 END_OF_SCRIPT` (sim only),
`0x40 SEARCH_RIGHT`, `0x80 SEARCH_LEFT`. Each valid flag must agree with its field's
missing sentinel or the frame is rejected.

`pi-link` builds `E2` only from camera guidance that is less than 450 ms old
(frame age plus time since fetch).

### `E3`: ESP32 to Pi, status

| Bytes | Field | Type | Notes |
| --- | --- | --- | --- |
| 0 | magic | `0xE3` | |
| 1 | version | `2` | |
| 2-5 | session | u32 | Session of the frame being acknowledged |
| 6-7 | ack_seq | u16 | |
| 8 | ack_magic | u8 | `0xE1` or `0xE2` |
| 9 | ack_result | u8 | `0` NONE, `1` RECEIVED, `2` APPLIED, `3` SHADOW_LOGGED, `4` REJECTED |
| 10 | reject_reason | u8 | `1` BAD_FRAME, `2` BAD_OP, `3` DEADMAN, `4` PILOT_OVERRIDE, `5` STALE, `6` SESSION, `7` CONTROLLER_GATE, `8` EPOCH, `9` SOURCE |
| 11 | actual_mode | u8 | `0` ESTOP, `1` PAUSE, `2` MANUAL, `3` AUTO, `4` FAILSAFE |
| 12 | owner | u8 | `0` none, `1` local pilot, `2` remote manual, `3` vision |
| 13 | flags | u8 | See below |
| 14-15 | e1_age_ms | u16 | |
| 16-17 | e2_age_ms | u16 | |
| 18-19 | last_e1_seq | u16 | |
| 20-21 | last_e2_seq | u16 | |
| 22 | battery_dV | u8 | `0xFF` (not measured) |
| 23 | crc8 | u8 | |

`E3` flags: `0x01 ARMED`, `0x02 FAILSAFE`, `0x04 ESTOP_LATCHED`, `0x08 MANUAL_FRESH`,
`0x10 VISION_FRESH`, `0x20 FAN_ACTIVE`, `0x40 PHYSICAL_ENABLE`,
`0x80 NEEDS_SWITCH_CYCLE`.

The XIAO answers reads from a prebuilt status buffer. The request callback only copies
bytes, so the clock stretch stays as short as the Arduino core allows. The receive
callback copies frames into an 8-slot ring and sets a sticky E-stop bit for any
CRC-valid `E1` requesting ESTOP, so an E-stop is honored even if the ring overflows.

### Read-only diagnostics (`E4` and `E5`)

The Pi normally polls every 500 ms when the bridge is synchronized.
It writes `E4` with version 2, zero padding and a CRC. The next read returns
`E5` instead of `E3`. Both frames follow the same 24-byte rules as control
and status. A diagnostic reply does not acknowledge a control command.

| Bytes in `E5` | Meaning |
| --- | --- |
| 0–2 | `0xE5`, wire version 2, diagnostic revision 1 |
| 3–5 | Build and output flags, controller state flags, IMU state |
| 6–11 | Gyro Z, pitch and roll as signed 16-bit values in tenths of their respective units (degrees per second, degrees, degrees) |
| 12–19 | Four signed 16-bit motor commands in channel order |
| 20 | Arm hold in 10 ms units |
| 21–22 | Uptime in seconds |
| 23 | CRC-8 |

See `DecodeE5` in `network/pibridge/motor_wire.go` for the flags and the
unknown IMU sentinel. Dry-run firmware simulates motor commands. A reported
command alone cannot establish motor rotation.

## Related pages

- [[Vision and Models|Vision-and-Models]] for where the target vector comes from.
- [[Hardware and Wiring|Hardware-and-Wiring]] for the motor mixer and ESC conditioning.
- [[Bench Testing and Verification|Bench-Testing-and-Verification]] for the firmware
  test harness and the closed-loop simulator.
