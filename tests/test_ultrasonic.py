"""Host tests for Elegoo HC-SR04 ultrasonic filtering and capture proximity gating."""

import pytest

from dtr.ultrasonic import (
    CaptureProximityGate,
    PigpioHCSR04,
    RangeReading,
    UltrasonicFilter,
    pulse_us_to_cm,
)


def test_pulse_conversion_and_bounds():
    assert pulse_us_to_cm(583.09) == pytest.approx(10.0, abs=0.05)
    assert pulse_us_to_cm(1457.7) == pytest.approx(25.0, abs=0.05)
    assert pulse_us_to_cm(10.0) is None  # < 2 cm electrical glitch
    assert pulse_us_to_cm(30000.0) is None  # timeout / out of range
    assert pulse_us_to_cm(float("nan")) is None


def test_median_filter_rejects_single_spike_and_expires_stale():
    flt = UltrasonicFilter(window=5, max_age_s=0.5)
    # 20 cm ≈ 1166 us, 180 cm spike ≈ 10496 us
    for i, pulse in enumerate((1166, 1170, 10496, 1162, 1168)):
        flt.observe_pulse_us(pulse, now=10.0 + i * 0.05)
    snap = flt.snapshot(now=10.25)
    assert snap.fresh is True
    assert snap.range_cm == pytest.approx(20.0, abs=0.2)
    assert snap.samples == 5
    assert snap.timeouts == 0

    # Timeout / curved-balloon dropout increments counter but keeps recent median until stale
    assert flt.observe_pulse_us(None, now=10.30) is None
    snap_mid = flt.snapshot(now=10.35)
    assert snap_mid.fresh is True
    assert snap_mid.timeouts == 1

    # Past max_age_s: reading expires cleanly
    snap_stale = flt.snapshot(now=10.80)
    assert snap_stale.fresh is False
    assert snap_stale.range_cm is None


def test_capture_proximity_gate_requires_phase_balloon_and_consecutive_hits():
    gate = CaptureProximityGate(threshold_cm=25.0, min_cm=3.0, required_hits=3, max_balloon_absence_s=1.5)
    sample = 0

    def reading(cm, *, fresh=True, timeouts=0):
        nonlocal sample
        if fresh and cm is not None:
            sample += 1
        return RangeReading(cm if fresh else None, cm if fresh else None, 10.0 if fresh else 800.0,
                            fresh, sample, timeouts, True)

    # Not in capture phase: never triggers even when close
    for i in range(5):
        assert gate.update("balloon", True, reading(15.0), now=1.0 + i * 0.1) is False

    # In capture phase, balloon recently visible: requires 3 DISTINCT consecutive close echoes
    assert gate.update("capture", True, reading(15.0), now=2.0) is False
    assert gate.update("capture", False, reading(15.0), now=2.1) is False  # balloon entered cone / occluded
    assert gate.update("capture", False, reading(80.0), now=2.2) is False  # broken streak resets
    assert gate.update("capture", False, reading(15.0), now=2.3) is False
    assert gate.update("capture", False, reading(15.0), now=2.4) is False
    assert gate.update("capture", False, reading(15.0), now=2.5) is True   # 3rd consecutive distinct echo!

    # Stale reading resets streak
    assert gate.update("capture", True, reading(None, fresh=False, timeouts=3), now=2.6) is False
    assert gate.update("capture", True, reading(15.0, timeouts=3), now=2.7) is False

    # Balloon absent too long (> 1.5s) prevents triggering on a wall
    assert gate.update("capture", False, reading(15.0, timeouts=3), now=4.5) is False
    assert gate.update("capture", False, reading(15.0, timeouts=3), now=4.6) is False
    assert gate.update("capture", False, reading(15.0, timeouts=3), now=4.7) is False


def test_single_echo_and_score_reset_never_false_triggers():
    flt = UltrasonicFilter(window=5, max_age_s=0.5)
    gate = CaptureProximityGate(threshold_cm=25.0, min_cm=3.0, required_hits=3, max_balloon_absence_s=1.5)

    # Single 20 cm echo (~1166 us) followed by timeouts/dropouts across multiple camera frames
    flt.observe_pulse_us(1166.0, now=0.15)
    assert gate.update("capture", True, flt.snapshot(now=0.15), now=0.15) is False
    flt.observe_pulse_us(None, now=0.20)
    assert gate.update("capture", True, flt.snapshot(now=0.20), now=0.20) is False
    flt.observe_pulse_us(None, now=0.25)
    assert gate.update("capture", True, flt.snapshot(now=0.25), now=0.25) is False
    # Even without timeouts, repeating the same sample count across camera frames never triggers
    assert gate.update("capture", True, flt.snapshot(now=0.28), now=0.28) is False
    assert gate.update("capture", True, flt.snapshot(now=0.30), now=0.30) is False

    # Score reset with last_samples prevents prior echo from re-triggering
    gate.reset(last_samples=flt.snapshot(now=0.30).samples)
    assert gate.update("capture", True, flt.snapshot(now=0.35), now=0.35) is False
    assert gate.update("capture", True, flt.snapshot(now=0.40), now=0.40) is False

    # Three genuinely new close echoes after reset DO trigger capture cleanly
    flt.observe_pulse_us(1166.0, now=0.45)
    assert gate.update("capture", True, flt.snapshot(now=0.45), now=0.45) is False
    flt.observe_pulse_us(1166.0, now=0.50)
    assert gate.update("capture", True, flt.snapshot(now=0.50), now=0.50) is False
    flt.observe_pulse_us(1166.0, now=0.55)
    assert gate.update("capture", True, flt.snapshot(now=0.55), now=0.55) is True


def test_pigpio_reader_fails_closed_when_unavailable():
    reader = PigpioHCSR04(trig_gpio=23, echo_gpio=24, host="127.0.0.1", port=1)
    assert reader.start() is False
    snap = reader.snapshot(now=1.0)
    assert snap.healthy is False
    assert snap.fresh is False
    assert snap.range_cm is None
    reader.close()


def test_vector_creator_applies_calibrated_camera_mount():
    from dtr.lens import LensModel
    from dtr.target_geometry import CameraMount, load_target_sizes
    from dtr.target_vector import VectorCreator

    lens = LensModel.ideal_equidistant(320, 240)
    sizes = load_target_sizes()
    # Uncalibrated mount leaves VectorCreator identical to mount=None
    v_plain = VectorCreator(lens, sizes)
    v_uncal = VectorCreator(lens, sizes, mount=CameraMount(pitch_deg=10.0, translation_m=(0.16, 0.0, -0.10), calibrated=False))
    assert v_plain.target_vector(160.0, 120.0, "green_balloon", 50.0) == pytest.approx(
        v_uncal.target_vector(160.0, 120.0, "green_balloon", 50.0)
    )

    # Calibrated mount 10 cm below capture funnel centerline: centered target at camera reads -0.10 m elev
    mount_below = CameraMount(translation_m=(0.0, 0.0, -0.10), calibrated=True)
    v_below = VectorCreator(lens, sizes, mount=mount_below)
    yaw_deg, elev_m, travel_m = v_below.target_vector(160.0, 120.0, "green_balloon", 50.0)
    assert yaw_deg == pytest.approx(0.0, abs=1e-6)
    assert elev_m == pytest.approx(-0.10, abs=1e-6)
    assert travel_m > 0.5

    # Calibrated mount yawed +5 deg right: centered target sits +5 deg to body right
    mount_yaw = CameraMount(yaw_deg=5.0, calibrated=True)
    v_yaw = VectorCreator(lens, sizes, mount=mount_yaw)
    yaw_deg, elev_m, _ = v_yaw.target_vector(160.0, 120.0, "green_balloon", 50.0)
    assert yaw_deg == pytest.approx(5.0, abs=1e-5)
    assert elev_m == pytest.approx(0.0, abs=1e-6)


def test_flight_pipeline_ultrasonic_capture_and_mission_events():
    import numpy as np
    from dtr.flight import ColorTracker, Mission
    from dtr.flight_pipeline import FlightPipeline
    from dtr.flight_telemetry import FlightTelemetry

    class FakeWorker:
        def __init__(self):
            self.pending = None
            self.errors = 0
            self.restarts = 0
            self.state = "idle"

        def poll(self):
            res, self.pending = self.pending, None
            return res

        def submit(self, _rgb, _now, _phase):
            return True

    class FakeUltrasonic:
        def __init__(self, cm):
            self.cm = cm
            self.samples = 0

        def snapshot(self, now):
            self.samples += 1
            return RangeReading(self.cm, self.cm, 5.0, True, self.samples, 0, True)

    rgb = np.zeros((240, 320, 3), dtype=np.uint8)
    # Place a bright green centered blob wide enough (>= 30% width = 96 px) to trigger FAN_ON
    rgb[70:170, 100:220] = (30, 220, 40)

    worker = FakeWorker()
    mission = Mission("yellow")
    tracker = ColorTracker()
    us = FakeUltrasonic(15.0)
    gate = CaptureProximityGate(threshold_cm=25.0, required_hits=3)
    pipe = FlightPipeline(worker, tracker, mission, telemetry=FlightTelemetry(), ultrasonic=us, capture_gate=gate)

    # Frame 1: search seeds track (misses=1); Frame 2: color tracker confirms -> enters capture (FAN_ON)
    worker.pending = dict(
        phase="balloon", frame_time=1.0,
        detections=[dict(label="green_balloon", box=[100.0, 70.0, 220.0, 170.0], score=0.98)],
    )
    pipe.step(rgb, 1.05)
    row2 = pipe.step(rgb, 1.10)
    assert row2["message"]["cmd"] == "FAN_ON"
    assert pipe.mission.phase == "capture"
    assert row2["flight_telemetry"]["controller_input"]["sonar_held"] is True

    # Three consecutive frames in capture phase with ultrasonic at 15 cm -> auto-transitions to goal!
    pipe.step(rgb, 1.15)
    pipe.step(rgb, 1.20)
    row5 = pipe.step(rgb, 1.25)
    assert row5.get("ultrasonic_capture_triggered") is True
    assert pipe.mission.phase == "goal"
    assert pipe.mission.fan is True

    # Explicit operator mission event: scored -> back to balloon, fan off
    pipe.trigger_mission_event("scored", 2.0)
    assert pipe.mission.phase == "balloon"
    assert pipe.mission.fan is False


def test_pigpio_edge_sequence_rejects_stale_echo_and_recovers_after_error():
    reader = PigpioHCSR04(trig_gpio=23, echo_gpio=24)

    class FakePigpio:
        @staticmethod
        def tickDiff(start, end):
            return end - start

    reader._pigpio = FakePigpio()
    # Ping 1 rising edge arrives, then ping 2 starts before ping 1's falling edge.
    reader._ping_seq = 1
    reader._on_edge(24, 1, 1000)
    reader._ping_seq = 2
    reader._on_edge(24, 0, 2166)  # Stale falling edge from ping 1 must NOT trigger ping 2.
    assert reader._echo_event.is_set() is False
    assert reader._echo_pulse_us is None
    # Proper ping 2 edges DO trigger cleanly with matching sequence.
    reader._on_edge(24, 1, 5000)
    reader._on_edge(24, 0, 6166)
    assert reader._echo_event.is_set() is True
    assert reader._echo_pulse_us == 1166
    assert reader._echo_seq == 2


