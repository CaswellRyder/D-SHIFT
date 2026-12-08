# Find_Target lab kit

This directory contains the macOS launcher for the Pi camera and capture
console. Use the [ground-station guide](../docs/FLIGHT_LAPTOP_SETUP.md) for the
Zero 2 W flight console and the [script guide](../scripts/README.md) for its
private kit builders.

## Use the portable capture kit

The [lab kit release](https://github.com/CaswellRyder/d-shift/releases) supplies
the complete ZIP for the original ARMv6 Pi Zero W, including the Pi runtime
and a file integrity manifest. The Pi needs its camera and system libraries
configured. The laptop needs macOS, Python 3.9 or newer, SSH and a browser.

1. Extract the complete kit on the laptop and connect the configured Pi.
2. In Finder, open **Verify Package.command**, then **Start Flight Lab.command**.
3. Verify the Pi's SSH host fingerprint through a trusted source and
   authenticate when prompted. The launcher opens the local capture console.
   Its port and connection settings come from the kit's `connection.json`.
4. Choose a target, enter the measured lens-to-target distance and select
   **Capture 5 seconds**. Use **Download Captures.command** to save completed
   takes under `Captures/`.

The console records RGB frames and the results computed during capture.
Review files include tracks, timing, coordinates and overlays. Target offsets
are in metres with X right, Y up and Z forward. The measured tape distance is
a reference label. The capture launcher sends no actuator commands.

## Build and test

See [`package_flight_lab.py`](../scripts/package_flight_lab.py) for its model,
metadata, release revision and ARMv6 runtime inputs. The builder verifies
those inputs and writes a new ZIP and manifest. Keep recordings and local
connection configuration private.

From the repository root:

```sh
python3 -B -m unittest discover -s lab_kit/Laptop/tests -q
```

See [ownership and status](OWNERSHIP%20AND%20STATUS.md) for the handoff.
