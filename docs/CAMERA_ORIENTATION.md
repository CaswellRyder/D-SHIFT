# Pi camera orientation

The flight camera is mounted upside down. `scripts/pi_flight_loop.py` applies
`libcamera.Transform(hflip=True, vflip=True)` inside the camera configuration,
before detection or display. `scripts/pi_flight_lab.py` uses that `Camera`
class and records `rotation_deg: 180` with each take. Flipping both axes is a
180 degree rotation. It is not a preview-only mirror and it is not a per-frame
copy in Python.

v1.0.0 records the same `camera_rotation_degrees: 180` in
`configs/releases/v1.0.0.json`.

Repository scripts that still take `--camera-rotation` default to 180.
`--camera-rotation 0` is for an upright mount. Mac webcam, upload, and replay
inputs are not rotated unless the recording was already stored upright.

Coordinates after this step are orientation-corrected camera pixels. Lens
intrinsics are a separate fit. See [lens calibration](LENS_CALIBRATION.md).
Body-frame yaw, elevation, and travel come from the mount model in
`src/dtr/target_geometry.py` and the active `configs/camera_mount*.json`. The
flip does not set motor signs. Those signs are the ESP32 channel map in
[ESP32 control semantics](ESP32_CONTROL_SEMANTICS.md).

## What was checked on 2026-10-06

Separate-process camera smokes for the pixel and context methods reported the
`hvflip` transform. Captured frames were visually upright. Rotation tests
covered 0 and 180 degrees for the standalone generator. Detector thresholds
and model weights were unchanged. Those runs measured orientation only. They
were not a frame-rate trial, and they predate the Zero 2 W flight image.

Saved frames from that day stayed on a local disk outside the repository.
A fresh clone does not include them.
