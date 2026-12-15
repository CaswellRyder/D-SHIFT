# Wi-Fi console

Join **DTR-Drone-Bench**, then open **http://127.0.0.1:8782** on the laptop
that is running the ground station. Bookmark that address. Ethernet can stay
connected for internet access. The station binds its UDP socket to the
configured Wi-Fi interface.

The Pi also serves a navigation page at **http://192.168.50.1:8782**. That page
has no command API. Fly from the laptop address.

## What the page does

**Check** shows the link, vision and controller status. Its **Next step**
explains what needs attention. **Test** has link, IMU, motor and camera
checks. **Fly** contains the controls and target map. **Captures** manages
recordings.

On **Test**, **Take snapshot** fetches one JPEG. **Live view (2 fps)**
refreshes that image. The laptop serves `/api/camera.jpg` by requesting
`/camera.jpg` from the Pi portal, which reads `/api/snapshot.jpg` from the
camera lab. This path is separate from telemetry and raw recording. The
December 10 local kit lacks the camera lab endpoint, so the map can update
even when no image is available.

### Fly tab

1. Check **Yellow goal** or **Orange goal**. The camera lab starts on yellow.
2. **Resume** if the link is paused. With the ESP32 connected, close the D9
   enable switch, turn on **Keyboard control** and hold **Space** or
   **Hold to arm and fly** for 2 s at neutral.
3. **Autonomous** sends `POST /api/mode` with `{"mode":"auto"}`. The ESP32
   enters AUTO when its gates pass. If that entry sees balloon phase and no
   fan request, it runs the 2.5 s launch climb once for the arming. Space or
   **Take Over** requests manual control.

`POST /api/launch` still returns `launch_unavailable`. Do not use it to start
a flight.

`network/laptop/web/spatial.js` draws the live body-frame target map (3D, top,
and side). The mission strip is Search, Track, Capture, Caught, Seek Goal,
Score. The event list under the canvas is the capture and score timeline.
The counters follow changes in mission phase. A transition to goal counts as
a catch and the return to balloon counts as a score. Neither counter verifies
a physical game result.

Pause ramps motors toward neutral. It does not hold altitude. E-stop cuts
outputs and latches until reset. Reconnecting, refreshing, or restarting the
services does not resume a hold and does not enter AUTO. `pi-link` starts
paused.

## macOS Local Network

The station sends UDP to the Pi on the hotspot. macOS only allows that after
Local Network permission. Run the launcher in Terminal, not only by
double-clicking it in Finder:

```sh
"/absolute/path/Start Ground Station.command"
```

If the page stays offline while the Pi SSID is joined, allow **Terminal**
under **System Settings → Privacy & Security → Local Network**, then start the
command again from that Terminal. Details for the flight-laptop kit are in
[flight laptop setup](FLIGHT_LAPTOP_SETUP.md).

## Laptop startup

Build `network/cmd/laptop-link` and keep the executable in a private directory.
The JSON configuration uses absolute paths:

```json
{
  "binary": "/absolute/private/bin/laptop-link",
  "key_file": "/absolute/private/ground.key",
  "runtime_dir": "/absolute/private/station-runtime",
  "wifi_interface": "en1",
  "capture_dir": "/absolute/private/captures",
  "capture_python": "/absolute/repo/.venv/bin/python",
  "capture_processor": "/absolute/repo/scripts/process_raw_capture.py",
  "ssh_identity": "/absolute/private/capture-tunnel-key"
}
```

The UDP key is exactly 32 raw bytes, mode `0600`. The runtime directory must
be owned by the current user with mode `0700`. The launcher creates it if it
is missing. The capture fields are optional as a group. `wifi_interface` is
optional. On a development Mac, `en1` binds the UDP link and the SSH tunnel to
Wi-Fi while Ethernet stays up. The flight-laptop kit detects the interface
itself. No passwords or private key bytes belong in the JSON.

The optional SSH identity forwards local port 8771 to the Pi loopback port
8771 for capture transfer. Install the public key on the Pi and pin the host
key for `vision.local` before unattended startup. SSH uses strict host-key
checking, batch authentication, and only that identity. A key restricted to
forwarding `127.0.0.1:8771` is enough. Without an identity the console still
runs. Captures then need a tunnel you open yourself and a running camera lab.
The launcher does not start or restart the camera.

Start on a development machine with:

```sh
python3 scripts/run_ground_station.py --config /absolute/private/station.json
```

When `wifi_interface` is set, the Go process needs an address on the Pi
subnet. If Wi-Fi is down at startup, the site stays down until a retry joins
the hotspot. The launcher retries a dead console and the optional tunnel, with
delay capped at 30 s. The UDP client reconnects when the Pi is reachable on
the same lease. If the Wi-Fi address changes or disappears, the console exits
so the supervisor can bind the next lease. Turn **Keyboard control** back on
after the link returns. A previous held command is not replayed.

Each launcher run writes a new private session directory with logs and a fresh
journal. A lock stops two launchers from sharing one runtime. If port 8782 is
already taken, the Go server exits. It does not pretend another process is
this station. Interrupting the launcher stops its own children.

For login startup, copy
[`laptop-launchagent.plist.example`](../network/service/laptop-launchagent.plist.example),
fill in the three absolute paths, install it under `~/Library/LaunchAgents/`,
and load it with `launchctl bootstrap gui/$(id -u) /absolute/path/to/the.plist`.
Unload that job with `launchctl bootout` before you replace it or run the
station by hand. The example contains no credentials and does not install
itself.

## Pi startup

Build `network/cmd/pi-link` for the Zero 2 W:

```sh
CGO_ENABLED=0 GOOS=linux GOARCH=arm64 go build -trimpath -o pi-link ./cmd/pi-link
```

The original Pi Zero W build was `GOARCH=arm GOARM=6`. Do not install that
binary on the Zero 2 W.

Place `pi-link`, the matching `ground.key`, and
[`start-pi-link.sh`](../network/service/start-pi-link.sh) in
`/home/pacman/dtr-ground-station/`, owned by `pacman`. The wrapper opens a new
private journal on every start, sets no one-hour limit, starts paused, and
adds `--motor-i2c-bus 1` when `/dev/i2c-1` is usable.

[`pi-link.service.example`](../network/service/pi-link.service.example) is the
system unit. Install it as `dtr-pi-link.service`, reload systemd, and enable
it. It retries while the hotspot address is still missing. A user unit can
omit `User=`, use `WantedBy=default.target`, and enable lingering for `pacman`
if it must start without a login.

The hotspot (`dtr-hotspot-boot.service`) and the camera lab
(`dtr-camera-lab.service`, from
[`dtr-camera-lab-zero2w.service.example`](../network/service/dtr-camera-lab-zero2w.service.example))
are separate. These templates do not create Wi-Fi profiles, install keys, or
arm motors. Both Go peers must use protocol v5 and the same key.

A November 9 bench pass checked directions, release, Pause, and E-stop reset
on this console, plus a 390-pixel layout. That pass predates Autonomous mode
and the launch climb. It is not the description of the current flight path.
