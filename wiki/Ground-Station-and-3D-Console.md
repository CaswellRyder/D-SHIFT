# Ground Station and 3D Console

The operator flies from a laptop joined to the Pi's own Wi-Fi network. Two Go programs
carry every command: `laptop-link` on the laptop and `pi-link` on the Pi. The browser
console talks only to `laptop-link` on loopback, and `laptop-link` talks to `pi-link`
over authenticated UDP for commands and telemetry. Camera preview uses separate
HTTP requests through the laptop station and Pi portal.

Sources: `network/protocol/`, `network/pibridge/`, `network/laptop/`,
`network/cmd/{pi-link,laptop-link,linkctl}`, `network/laptop/web/`.

```mermaid
flowchart LR
    B["Browser console<br/>http://127.0.0.1:8782"] -- "loopback JSON API" --> L["laptop-link"]
    L -- "UDP v5, port 47110<br/>HMAC-SHA256" --> P["pi-link<br/>192.168.50.1"]
    L -- "HTTP snapshot on request" --> P
    P -- "HTTP loopback :8771" --> V["pi_flight_lab.py<br/>vision + mission"]
    P -- "I2C v2, 0x42" --> E["XIAO ESP32-S3"]
```

## Network

| Item | Value |
| --- | --- |
| Wi-Fi network | `DTR-Drone-Bench`, hosted by the Pi (`dtr-hotspot-boot.service`) |
| Pi address | `192.168.50.1` |
| UDP port | `47110` |
| Console URL | `http://127.0.0.1:8782` (loopback only) |
| Pi vision API | `http://127.0.0.1:8771/api/telemetry` (loopback on the Pi) |

Some older notes in the repo mention port 47100. The code uses **47110**.

## UDP protocol v5

Every datagram has the same layout and is at most **1440 bytes**, so it never
fragments on Wi-Fi.

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 4 | Magic `DTRG` |
| 4 | 1 | Protocol version (`5`) |
| 5 | 1 | Kind |
| 6 | 8 | Sequence number (u64) |
| 14 | 16 | Session ID |
| 30 | 8 | Tick in ms (u64) |
| 38 | 2 | Payload length (u16) |
| 40 | n | JSON payload |
| 40 + n | 32 | HMAC-SHA256 tag over everything before it |

Packet kinds:

| Kind | Name | Direction |
| --- | --- | --- |
| 1 / 2 | `Hello` / `Welcome` | Laptop to Pi / reply |
| 3 / 4 | `Poll` / `TelemetryReply` | Laptop to Pi / reply |
| 5 / 6 | `Manual` / `ManualAck` | Manual axes and fan flags |
| 7 / 8 | `Mission` / `MissionAck` | Goal color, phase, bench overrides |
| 9 / 10 | `Safety` / `SafetyAck` | Pause, Resume, E-stop, Reset E-stop, Disarm |
| 11 / 12 | `Mode` / `ModeAck` | Manual or Autonomous |

### Key and session

- Both ends share a **32-byte raw key** file. The loader refuses anything that is not
  exactly 32 bytes, not mode `0600`, or reached through a symlink (`O_NOFOLLOW`).
- `Hello` carries a 16-byte random nonce. The Pi answers with a `Welcome` that binds a
  new session to the laptop's source address. Pending challenges expire after 1 s, with
  at most 4 pending and 8 per second.
- A session that goes 2 s (`SessionTimeoutMS`) without a valid packet is dropped and
  the vehicle pauses. A new session always starts paused.

### Replay and freshness

- Sequence numbers are tracked **per kind** and must strictly increase.
- A repeated `Safety`, `Mission` or `Mode` packet gets the cached ack back instead of
  being applied twice, so a lost ack can be retried safely.
- Command packets must echo a Pi tick no older than **300 ms** (`FreshMS`).
- A manual hold expires on the Pi after 300 ms (`ManualTimeoutMS`) without a refresh.
- Mode and safety requests carry the control **epoch**. Resume, E-stop and Disarm
  advance it, so an old request can never undo a newer safety action. The same epoch
  is passed to the ESP32 in `E1`.

### AUTO consent lease

Autonomy only runs while the operator's console is alive and watching:

1. After an Autonomous request, the first poll confirming the new AUTO epoch must
   arrive within 300 ms.
2. After that, every poll that echoes the AUTO epoch renews a **600 ms** lease
   (`autoConsentLeaseMS`).
3. A poll that stops echoing the epoch, a lease that lapses, or an unhealthy journal
   pauses the vehicle at once.

Until consent arrives, `pi-link` keeps the ESP32 on the previous epoch with neutral
axes, so the ESP32 cannot enter AUTO early.

## Programs and flags

### `pi-link` (on the Pi)

| Flag | Default | Notes |
| --- | --- | --- |
| `--bind` | none | Explicit literal bind address (the service passes `192.168.50.1`) |
| `--port` | `47110` | |
| `--key-file` | none | 32-byte key, mode `0600` |
| `--journal` | none | New JSONL journal of every safety event |
| `--source-url` | `http://127.0.0.1:8771/api/telemetry` | Vision source |
| `--portal-listen` | none | Optional navigation portal on the hotspot (the service passes `192.168.50.1:8782`) |
| `--motor-i2c-bus` | `-1` (off) | `1` for hardware I2C, `3` for the `i2c-gpio` overlay; the service adds `1` when `/dev/i2c-1` is usable |
| `--motor-i2c-address` | `0x42` | |
| `--start-paused` | `true` | |

It polls the vision source every 100 ms in flight (200 ms on the bench) with a 350 ms
timeout and writes `E1` and `E2` to the ESP32 every 50 ms.

### `laptop-link` (on the laptop)

| Flag | Default | Notes |
| --- | --- | --- |
| `--peer` | `192.168.50.1:47110` | Literal Pi endpoint |
| `--listen` | `127.0.0.1:8782` | Console and loopback API |
| `--key-file` | none | Same 32-byte key as the Pi |
| `--journal` | none | New private JSONL journal |
| `--interface` | none | Optional Wi-Fi interface on the Pi subnet |
| `--seconds` | `0` | Optional run limit, at most 3600 s |
| `--lab-url` | `http://127.0.0.1:8771` | Pi lab tunnel, used for raw captures |
| `--capture-dir`, `--capture-python`, `--capture-processor` | none | Absolute paths; `--capture-dir` turns on the capture service |

### `linkctl`

A command-line client for the same loopback API (default `http://127.0.0.1:8782`).
Subcommands: `state`, `mode`, `reset`, `pause`, `stop`, `resume`, `estop`,
`reset-estop`, `disarm`, `mission`, `manual`. It is handy for scripted bench checks.

### Loopback API rules

Every route under `/api/` checks that the `Host` is the loopback listener and that no
foreign `Origin` is present. Write requests also need the `X-DTR-Request: 1` header,
`application/json`, a body under 2 KB, known fields only and no duplicate keys. A web
page on another site cannot drive the vehicle through the operator's browser.

Useful routes: `GET /api/state` (link, mode, ESP32 status, vision guidance and
telemetry in one object), `POST /api/mode`, `/api/manual`, `/api/mission`,
`/api/pause`, `/api/resume`, `/api/estop`, `/api/estop/reset`, `/api/disarm`, and the
`/api/captures/*` family.

## The console

The page is plain HTML, CSS and JavaScript served by `laptop-link`
(`index.html`, `app.js`, `manual.js`, `mode.js`, `spatial.js`). Readings that are
missing or stale are shown as unavailable instead of keeping old values.

### Where to start

| Tab | What to look for |
| --- | --- |
| **Check** | Connection, camera and controller status. **Next step** explains what needs attention. |
| **Test** | Link checks, camera preview, IMU turn check and individual motor tests. |
| **Fly** | Goal color, mode, keyboard controls, target map and mission timeline. |
| **Captures** | Record a raw take on the Pi and review it on a configured laptop. |

The camera lab starts with yellow selected. Confirm the assigned goal on
**Fly**. The **Keyboard control** switch enables the manual controls.
See [[Bench Testing and Verification|Bench-Testing-and-Verification]] for
the separate hardware checkout.

### Mode and goal

- **Manual / Autonomous** buttons. Autonomous stays disabled, with the reason shown
  under the buttons, while the Pi link is stale, an E-stop is latched, the vehicle is
  paused, the ESP32 is in failsafe or stale, manual input is still held, or an
  attached ESP32 is not armed. With an ESP32 attached, only the ESP32's own mode
  report confirms Autonomous. During AUTO the Manual button becomes
  **Take Over · Manual (Space)**.
- **Yellow goal / Orange goal** switcher. This is the scoring color sent to the
  mission. The color flips at halftime, so it is changed here, not in code.

### Safety rail

| Control | Key | Effect |
| --- | --- | --- |
| Pause | `Esc` | The controller disarms and ramps outputs toward neutral. There is no altitude or position hold. |
| E-stop | | All motors off at once; latched until **Reset E-stop** |
| Resume | | Leaves pause at a new epoch |
| Reset E-stop | | Clears the latch into PAUSE |
| Disarm | | Motors stop. Arming again needs a new 2 s hold. |
| Hold to arm and fly | `Space` | Hold 2 s at neutral to arm. Keep held while flying manually. Pressing it in AUTO takes over. |

ESP32 status reports receipt and arming. Motor movement requires independent
verification. The vehicle also needs a separate power disconnect.

### Manual pad

| Keys | Axis |
| --- | --- |
| `W` / `S` | Forward / back |
| `A` / `D` | Left / right input. The four-fan mixer adds this to yaw, so these keys turn the blimp. |
| `Q` / `E` | Yaw left / right |
| `R` / `F` | Up / down |
| `Z` / `X` | Capture suction / score blow (front fan, with deadman held) |

A throttle step selector sets the command size to **20%, 40% or 60%**. Commands only
move while the deadman is held, and the receipt line confirms Pi handling, not motion.

### Live 3D target map and mission brain

`spatial.js` draws a body-frame scene on a Canvas 2D element:

- **Views:** 3D (drag to orbit), Top and Side, plus a **Clear trail** button.
- **Target position:** taken from `body_m` when the Pi sends it, otherwise built from
  `yaw_deg`, `travel_m` and `elev_m`. If only a box is available, it falls back to a
  ray through the box center using the default 62 x 49 degree field of view.
- **Trail:** the last 48 positions.
- **Coordinate strip:** target label, XYZ in metres, box size and fan state.

The mission banner and six-step strip follow the Pi's mission state:

| Step | Stage |
| --- | --- |
| 1 | Search |
| 2 | Track |
| 3 | Capture |
| 4 | Caught! |
| 5 | Seek Goal |
| 6 | Score |

The **Caught** counter increments when the phase changes from balloon to
goal. **Scored** increments on the return to balloon. These transitions
cannot verify a physical capture or a referee's score. The timeline below
the map keeps the last 60 mission and capture events.

### Camera and controller diagnostics

Under **Test**, choose **Take snapshot** for one JPEG or **Live view (2 fps)**
for repeated snapshots. The browser requests `/api/camera.jpg` on the
laptop. The station reads `/camera.jpg` on the Pi portal, backed by
`/api/snapshot.jpg` on the camera lab. The December 10 local kit lacks
that last route. Telemetry and the map can still work.

The Pi uses `E4` to request `E5` diagnostics from the ESP32. This reports the
firmware profile, output readiness, IMU state, arming progress and four signed
motor commands. Dry-run outputs are simulated. See
[[Autonomous Flight Control|Autonomous-Flight-Control]] for the wire format.

## Capture and review

**Captures** records raw frames separately from the camera preview.
Transfer and processing require a laptop configured for capture review.

1. Set the Pi lab phase (balloon or goal) and goal color, then **Apply lab settings**.
2. Fill in the take: measured distance in metres (or tick **Diagnostic capture** if it
   was not measured), target label, optional expected count and scene name, data
   purpose (development or training) and a session group (required for training).
3. **Start raw take.** The target must match the current lab phase.
4. After the take, transfer it to the laptop. The **On Pi** and **On this laptop** lists
   show what exists where. Originals stay on the Pi.
5. The laptop processes the raw take with the configured Python processor for review.

The same panel holds the **Bench override** buttons (Captured to Goal, Scored to
Balloon) for walking the mission through its phases on the bench without a real
capture.

## Related pages

- [[System Architecture|System-Architecture]] for the timing budget across all links.
- [[Autonomous Flight Control|Autonomous-Flight-Control]] for what the ESP32 does with
  each command.
- [[Deployment and Operations|Deployment-and-Operations]] for installing the laptop kit
  and the Pi services.
