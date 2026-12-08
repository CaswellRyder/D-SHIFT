# Script guide

Run these commands from the repository root. Use `--help` for required inputs
and options. Local models, calibration files, pairing keys and recordings
belong outside source control.

| Task | Entry points |
| --- | --- |
| Check included model bytes and run inference on generated inputs | [`verify_current_models.py`](verify_current_models.py), with optional `--smoke` |
| Run the Find_Target camera lab or its standalone loop | [`pi_flight_lab.py`](pi_flight_lab.py), [`pi_flight_loop.py`](pi_flight_loop.py) |
| Calibrate the camera | [`capture_calibration_frames.py`](capture_calibration_frames.py), [`calibrate_lens.py`](calibrate_lens.py) |
| Record and review captures | [`record_paused_bench.py`](record_paused_bench.py), [`record_stationary_target.py`](record_stationary_target.py), [`process_raw_capture.py`](process_raw_capture.py), [`replay_lab_sessions.py`](replay_lab_sessions.py) |
| Build private laptop kits | [`package_ground_station.py`](package_ground_station.py), [`package_testflight_transfer.py`](package_testflight_transfer.py) |
| Build the ARMv6 lab kit | [`package_flight_lab.py`](package_flight_lab.py) |
| Simulate flight and camera input | [`sim_blimp_plant.py`](sim_blimp_plant.py), [`sim_camera_flight.py`](sim_camera_flight.py), [`sim_camera_inference.py`](sim_camera_inference.py) |
| Check the XIAO firmware on a desktop | [`test_flight_driver.sh`](test_flight_driver.sh) |
| Build the native TensorFlow Lite runtime | [`tflite_rebuild/build-arm64.sh`](tflite_rebuild/build-arm64.sh) (Zero 2 W), [`tflite_rebuild/build.sh`](tflite_rebuild/build.sh) (ARMv6) |
| Optional offboard detector environment | [`../requirements-detector.in`](../requirements-detector.in), [`../requirements-detector.txt`](../requirements-detector.txt) (exercised by `tests/test_detector_nms.py`) |
| Historical `v1.0.0` / Pi Zero W helpers | [`package_v1.py`](package_v1.py) (run from tag `v1.0.0`), [`open_flight_lab.py`](open_flight_lab.py) (legacy Pi Zero W tunnel launcher) |

The camera lab records observations without sending motor commands. The
standalone loop writes to the I2C bus only when started with `--i2c-bus`.
See the [software guide](../DOCUMENTATION.md) for the runtime interfaces.
