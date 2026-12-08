# Changelog

## ENGR-E399 capstone release

- Added XIAO ESP32-S3 firmware for the four bidirectional ESC channels and
  BNO055 UART yaw-rate feedback.
- Added hands-free mission control after arming, covering launch, search,
  balloon capture, goal approach and release.
- Added the authenticated Go laptop station with a 3D spatial target map,
  controller status and operator controls.
- Added the screwless Split-Deck CadQuery kit, printable carriers and fit
  instructions.
- Organized the repository around the flight system and added CI checks for
  Python, Go, JavaScript, firmware host tests and both XIAO builds.

## v1.0.0

Research release with the D-SHIFT Context-16K FP32 goal classifier and the
Tiny-6K INT8 green/purple balloon classifier. The release includes the model
lineage, ARMv6 runtime, benchmark summaries and verification tools.

See the [model registry](models/README.md) and
[v1.0.0 release](https://github.com/CaswellRyder/d-shift/releases/tag/v1.0.0).
