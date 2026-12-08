# Changelog

The system release tags (`v1.0.0`, `v2.0.0`) track the full repository, model
releases (`models/v1.0.0/`, `models/v1.1.0/`), firmware, Go ground station, and CAD
kit. The Python package version in `pyproject.toml` (`0.1.0`) is versioned
independently.

## [v2.0.0] - 2026-12-07

Final ENGR-E399 capstone release on Raspberry Pi Zero 2 W (`arm64`) and Seeed XIAO
ESP32-S3:

- Added `models/v1.1.0/` shipping the flight-deployed Context-16K FP32 green/purple
  balloon classifier (`99.59%` crop val acc with EngDes2 red/blue drone hard
  negatives) alongside the byte-unchanged `v1.0.0` Context-16K FP32 goal classifier
  (`models/v1.0.0/` preserved untouched).
- Published full weights, MobileNetV4 teachers, ARMv6/ARM64 TFLite C runtimes, and
  the deduplicated grouped CC BY 4.0 dataset on Hugging Face Hub
  ([CaswellRyder/d-shift-models](https://huggingface.co/CaswellRyder/d-shift-models),
  [CaswellRyder/d-shift-dtr-vision](https://huggingface.co/datasets/CaswellRyder/d-shift-dtr-vision)).
- Added XIAO ESP32-S3 firmware for the four bidirectional 3D ESC channels and BNO055
  UART yaw-rate feedback (`firmware/dtr_esp32_flight_driver/`).
- Added hands-free autonomous mission control after arming, covering launch climb,
  right-blade search with 4-cycle vertical sweep, balloon capture, goal approach,
  blow-out, and search reset.
- Added the authenticated Go UDP v5 ground link and browser console with a live 3D
  spatial target map (`network/`).
- Added the screwless Split-Deck CadQuery mounting kit (`mechanical/splitdeck-mount/`).
- Organized the repository around the finished flight stack, added the GitHub Wiki
  and semester performance visuals, and added CI checks for Python, Go, JavaScript,
  firmware host tests, and both XIAO builds.

## [v1.0.0] - 2026-10-06

Research release with the D-SHIFT Context-16K FP32 goal classifier and the Tiny-6K
INT8 green/purple balloon classifier (`models/v1.0.0/`). Includes model lineage,
ARMv6 runtime, benchmark summaries, and verification tools.

See the [model registry](models/README.md),
[v2.0.0 release](https://github.com/CaswellRyder/d-shift/releases/tag/v2.0.0), and
[v1.0.0 release](https://github.com/CaswellRyder/d-shift/releases/tag/v1.0.0).
