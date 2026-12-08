# Documentation

These are the active engineering guides for the finished D-SHIFT flight system.
Dated research notes live in `archive/` and are not linked from here. The
project overview is the [GitHub Wiki](../wiki/Home.md).

## Flight system

- [Architecture](ARCHITECTURE.md)
- [Flight vision loop](FLIGHT_LOOP.md)
- [ESP32 control semantics](ESP32_CONTROL_SEMANTICS.md)
- [Laptop, Pi, and ESP32 link](GROUND_LINK.md)
- [Wi-Fi operator console](WIFI_CONSOLE.md)
- [Flight laptop setup](FLIGHT_LAPTOP_SETUP.md)
- [Pi Zero 2 W](PI.md)
- [Pi hotspot boot](PI_HOTSPOT_BOOT.md)

## Perception, calibration, and data

- [Camera orientation](CAMERA_ORIENTATION.md)
- [Lens calibration](LENS_CALIBRATION.md)
- [Target taxonomy](TARGET_TAXONOMY.md)
- [Training](TRAINING.md)
- [Data sources](DATA_SOURCES.md)
- [Visual testing](TESTING.md)

Frozen v1 weights stay in `models/v1.0.0/`. Check the artifact bytes with
`python3 scripts/verify_current_models.py`. Do not edit those bytes, their
metadata, or the manifest to match later source. The EngDes2 `IMG_` filename
family is held out for development evaluation in
`configs/engdes2-development-family.json`.
