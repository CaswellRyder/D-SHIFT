# Console on the flight laptop

The flight laptop is a separate Mac. A desktop Mac login agent does not move
with it. Use a private ground-station kit on the laptop. The basic kit
includes Apple silicon and Intel executables. It does not need Go, Python,
Homebrew, or a repository checkout on the laptop.

1. Copy and extract the entire **PRIVATE.zip** onto the flight laptop. It
   contains the Pi pairing key. Keep it private.
2. Compare its SHA-256 with the sender's hash, then double-click
   **Verify Kit.command**. Every program file must verify.
3. Power the Pi and join **DTR-Drone-Bench**.
4. In Terminal, run **Start Ground Station.command** and leave that window
   open. See Local Network below before the first flight on a new Mac.
5. The browser opens **http://127.0.0.1:8782** after this station owns the
   listener and the HTTP endpoint answers.
6. Review **Check**. On **Test**, **Take snapshot** requires a camera lab
   that serves `/api/snapshot.jpg`. The December 10 kit lacks this endpoint.
7. On **Fly**, confirm **Yellow goal** or **Orange goal**. Select **Resume**
   if paused, close D9, turn on **Keyboard control**, then hold **Space** or
   **Hold to arm and fly** at neutral for 2 s. **Autonomous** requests AUTO.
   Space takes over manual control. Control-C in the station Terminal stops
   this session.

The live 3D map and the mission timeline on that page are
`network/laptop/web/spatial.js`. `POST /api/launch` is still rejected. Start
with **Autonomous**.

The kit detects the laptop Wi-Fi interface. It does not assume the desktop
`en1`. It retries if Wi-Fi is missing or the address changes. A second station
cannot take the same port. Stop the previous station first. The launcher does
not install a login job, start the Pi camera, or configure the hotspot. A Pi
boot does not open a browser on the laptop. Connecting the kit sends no flight
command and does not enable controls.

Capture transfer is not part of the basic kit. The dashboard says so. Full
capture processing needs the laptop Python environment, the raw processor, and
the SSH camera tunnel in [Wi-Fi console](WIFI_CONSOLE.md).

## macOS Local Network

The station reaches the Pi with UDP on the hotspot. macOS gates that with
Local Network permission, and the prompt attaches to the program that opens
the socket. Finder's double-click often starts the `.command` file without
showing the prompt, so the page never sees the Pi.

Run it from Terminal:

```sh
"/absolute/path/to/Start Ground Station.command"
```

Allow **Terminal** in **System Settings → Privacy & Security → Local
Network**. Quit the station, confirm the toggle, and run the command again
from Terminal. If macOS also blocks the transferred script or the binary in
`bin`, approve that specific file with Finder **Open** or **Privacy &
Security**. Leave Gatekeeper on.

## If a session is stuck

The kit's `.runtime` directory holds private per-attempt logs and command
journals. Control-C and a normal Terminal close clear the launcher lock.
After a forced shutdown, confirm no station is running and that
`http://127.0.0.1:8782` does not load. Rename `.runtime` to `.runtime-old` if
you need the logs, then start again. Do not delete a lock while another
station Terminal is open.

## Build on the development Mac

From the repository, with Go 1.25 or newer:

```sh
python3 scripts/package_ground_station.py \
  --key-file /absolute/private/path/ground.key \
  --output '/absolute/private/output/Flight Laptop Kit'
```

The builder refuses an existing output, copies only the explicit 32-byte key
and the declared kit files, builds both Mac architectures, and prints the
folder, the private ZIP path, and the ZIP SHA-256. Folder and key permissions
are private. The ZIP is mode `0600`. The key is excluded from the program
checksum manifest and is checked for a regular file, 32 bytes, and private
permissions at build and at startup. Do not commit the kit or the ZIP.
