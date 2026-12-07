"""Capture-gate regressions using the real range filter and a simulated clock."""

import numpy as np
import pytest

from dtr.flight import ColorTracker, Mission
from dtr.flight_pipeline import FlightPipeline
from dtr.ultrasonic import CaptureProximityGate, SPEED_OF_SOUND_CM_PER_US, UltrasonicFilter


def echo(filter_, now, cm):
    filter_.observe_pulse_us(None if cm is None else 2 * cm / SPEED_OF_SOUND_CM_PER_US, now)


@pytest.mark.parametrize("interruption", [None, 80.0])
def test_capture_gates_on_sensor_order_between_camera_frames(interruption):
    filter_ = UltrasonicFilter()
    gate = CaptureProximityGate()

    for now in (0.05, 0.10):
        echo(filter_, now, 15.0)
        assert not gate.update("capture", True, filter_.snapshot(now), now)

    # Median and latest raw report close, but an intervening attempt broke the streak.
    echo(filter_, 0.15, interruption)
    echo(filter_, 0.20, 15.0)
    reading = filter_.snapshot(0.20)
    assert reading.range_cm == pytest.approx(15.0)
    assert reading.raw_cm == pytest.approx(15.0)
    assert not gate.update("capture", True, reading, 0.20)
    for now in (0.21, 0.22):
        assert not gate.update("capture", True, filter_.snapshot(now), now)

    # Two further consecutive pings arrived before the next camera frame.
    echo(filter_, 0.25, 15.0)
    echo(filter_, 0.30, 15.0)
    assert gate.update("capture", True, filter_.snapshot(0.30), 0.30)
    assert not gate.update("capture", True, filter_.snapshot(0.31), 0.31)


def test_timeout_after_success_does_not_allow_reusing_the_success():
    filter_ = UltrasonicFilter()
    gate = CaptureProximityGate(required_hits=1)
    echo(filter_, 0.05, 15.0)
    echo(filter_, 0.10, None)
    reading = filter_.snapshot(0.10)
    assert reading.fresh
    assert not gate.update("capture", True, reading, 0.10)

    echo(filter_, 0.15, 15.0)
    assert gate.update("capture", True, filter_.snapshot(0.15), 0.15)


def test_capture_requires_echoes_after_the_new_mission_phase_start():
    filter_ = UltrasonicFilter()
    gate = CaptureProximityGate()
    gate.update("capture", True, filter_.snapshot(0.0), 0.0)
    for now in (0.05, 0.10, 0.15):
        echo(filter_, now, 15.0)
    assert gate.update("capture", True, filter_.snapshot(0.15), 0.15, capture_started_at=0.0)

    # Score resets the gate after sensor pings that the last camera frame missed.
    echo(filter_, 0.20, 15.0)
    echo(filter_, 0.25, 15.0)
    gate.reset(last_samples=3)
    gate.update("capture", True, filter_.snapshot(0.25), 0.25, capture_started_at=0.25)
    echo(filter_, 0.30, 15.0)
    assert not gate.update("capture", True, filter_.snapshot(0.30), 0.30, capture_started_at=0.25)
    echo(filter_, 0.35, 15.0)
    assert not gate.update("capture", True, filter_.snapshot(0.35), 0.35, capture_started_at=0.25)
    echo(filter_, 0.40, 15.0)
    assert gate.update("capture", True, filter_.snapshot(0.40), 0.40, capture_started_at=0.25)


def test_capture_drops_a_hit_that_aged_out_between_camera_frames():
    filter_ = UltrasonicFilter(max_age_s=0.20)
    gate = CaptureProximityGate()
    echo(filter_, 0.05, 15.0)
    assert not gate.update("capture", True, filter_.snapshot(0.05), 0.05)

    # These echoes arrive after the previous hit expires. The current snapshot is fresh.
    echo(filter_, 0.30, 15.0)
    echo(filter_, 0.35, 15.0)
    reading = filter_.snapshot(0.35)
    assert reading.fresh
    assert not gate.update("capture", True, reading, 0.35)
    echo(filter_, 0.40, 15.0)
    assert gate.update("capture", True, filter_.snapshot(0.40), 0.40)


def test_capture_ignores_unconsumed_echoes_from_before_an_unavailable_snapshot():
    filter_ = UltrasonicFilter()
    gate = CaptureProximityGate()
    echo(filter_, 0.05, 15.0)
    assert not gate.update("capture", True, filter_.snapshot(0.05), 0.05)
    echo(filter_, 0.10, 15.0)
    echo(filter_, 0.15, 15.0)
    assert not gate.update("capture", True, None, 0.15)

    echo(filter_, 0.20, 15.0)
    assert not gate.update("capture", True, filter_.snapshot(0.20), 0.20)
    echo(filter_, 0.25, 15.0)
    assert not gate.update("capture", True, filter_.snapshot(0.25), 0.25)
    echo(filter_, 0.30, 15.0)
    assert gate.update("capture", True, filter_.snapshot(0.30), 0.30)


def test_frame_snapshot_excludes_all_future_sensor_attempts():
    filter_ = UltrasonicFilter(window=3)
    echo(filter_, 0.05, 15.0)
    echo(filter_, 0.10, 15.0)
    echo(filter_, 0.13, None)
    for now in (0.14, 0.15, 0.16):
        echo(filter_, now, 80.0)

    prior = filter_.snapshot(0.12)
    assert prior.fresh and prior.samples == 2 and prior.timeouts == 0
    assert prior.range_cm == pytest.approx(15.0)
    assert prior.raw_cm == pytest.approx(15.0)
    assert prior.age_ms == pytest.approx(20.0)
    assert [item.sample for item in prior.recent_echoes] == [1, 2]
    after_timeout = filter_.snapshot(0.13)
    assert after_timeout.samples == 2 and after_timeout.timeouts == 1
    latest = filter_.snapshot(0.16)
    assert latest.samples == 5 and latest.timeouts == 1
    assert latest.range_cm == pytest.approx(80.0)


@pytest.fixture
def pipeline_fixture():
    detection = dict(label="green_balloon", box=[100.0, 70.0, 220.0, 170.0], score=0.98)

    class Worker:
        pending = dict(phase="balloon", frame_time=0.0, detections=[detection])

        def poll(self):
            result, self.pending = self.pending, None
            return result

        def submit(self, _rgb, _now, _phase):
            return True

    class Sensor(UltrasonicFilter):
        after_snapshot = None

        def snapshot(self, now):
            reading = super().snapshot(now)
            if self.after_snapshot is not None:
                ping_time, cm = self.after_snapshot
                self.after_snapshot = None
                echo(self, ping_time, cm)
            return reading

    rgb = np.zeros((240, 320, 3), dtype=np.uint8)
    rgb[70:170, 100:220] = (30, 220, 40)
    sensor = Sensor()
    pipe = FlightPipeline(Worker(), ColorTracker(), Mission("yellow"), ultrasonic=sensor,
                          capture_gate=CaptureProximityGate())
    pipe.step(rgb, 0.05)
    return pipe, sensor, rgb, detection


def test_pipeline_retains_echoes_arriving_during_camera_work(pipeline_fixture):
    pipe, sensor, rgb, _ = pipeline_fixture
    pipe.step(rgb, 0.10)
    assert pipe.mission.phase == "capture"
    for index, now in enumerate((0.20, 0.30, 0.40)):
        echo(sensor, now + 0.01, 15.0)
        row = pipe.step(rgb, now)
        assert row["ultrasonic"]["samples"] == index
        assert not row.get("ultrasonic_capture_triggered")
    assert pipe.step(rgb, 0.42)["ultrasonic_capture_triggered"]


def test_capture_entry_retains_selected_track_without_merging_preentry_search(pipeline_fixture):
    pipe, _, rgb, detection = pipeline_fixture
    entered = pipe.step(rgb, 0.10)
    selected_id = entered["selected_track_id"]
    assert entered["message"]["cmd"] == "FAN_ON"
    assert [track.id for track in pipe.tracker.tracks] == [selected_id]
    pipe.worker.pending = dict(phase="capture", frame_time=0.08,
                               detections=[dict(detection, box=[20.0, 60.0, 80.0, 150.0])])
    continued = pipe.step(rgb, 0.15)
    assert continued["message"]["cmd"] == "FAN_ON"
    assert continued["selected_track_id"] == selected_id
    assert [track.id for track in pipe.tracker.tracks] == [selected_id]


def test_pipeline_excludes_echo_between_snapshot_and_capture_entry(pipeline_fixture):
    pipe, sensor, rgb, _ = pipeline_fixture
    sensor.after_snapshot = (0.11, 15.0)
    pipe.step(rgb, 0.10)
    assert pipe.mission.phase == "capture"
    for now in (0.15, 0.20):
        echo(sensor, now, 15.0)
        assert not pipe.step(rgb, now).get("ultrasonic_capture_triggered")
    echo(sensor, 0.25, 15.0)
    assert pipe.step(rgb, 0.25)["ultrasonic_capture_triggered"]


def test_pipeline_capture_deadline_precedes_new_echoes_after_camera_pause(pipeline_fixture):
    pipe, sensor, rgb, detection = pipeline_fixture
    pipe.step(rgb, 0.10)
    assert pipe.mission.phase == "capture"
    for now in (4.12, 4.15, 4.18):
        echo(sensor, now, 15.0)
    # Keep the visual channel eligible so the deadline decides this frame.
    pipe.tracker.merge([detection], 4.18, 4.18)
    row = pipe.step(rgb, 4.20)
    assert row["tracks"][0]["misses"] == 0
    assert not row.get("ultrasonic_capture_triggered")
    assert pipe.mission.phase == "balloon"


def test_pipeline_reacquisition_excludes_echoes_from_expired_sighting(pipeline_fixture):
    pipe, sensor, rgb, detection = pipeline_fixture
    pipe.step(rgb, 0.10)
    blank = np.zeros_like(rgb)
    pipe.step(blank, 1.65)
    for now in (1.70, 1.75, 1.80):
        echo(sensor, now, 15.0)
    pipe.tracker.merge([detection], 1.85, 1.85)
    row = pipe.step(rgb, 1.85)
    assert not row.get("ultrasonic_capture_triggered")
    assert row["message"]["phase"] == "capture"
    for now in (1.90, 1.95):
        echo(sensor, now, 15.0)
        assert not pipe.step(rgb, now).get("ultrasonic_capture_triggered")
    echo(sensor, 2.0, 15.0)
    assert pipe.step(rgb, 2.0)["ultrasonic_capture_triggered"]


def test_capture_batch_is_independent_of_median_window():
    sensor = UltrasonicFilter(window=1)
    gate = CaptureProximityGate()
    gate.update("capture", True, sensor.snapshot(0.0), 0.0)
    for now, cm in ((0.10, 12), (0.15, 13), (0.20, 14)):
        echo(sensor, now, cm)
    reading = sensor.snapshot(0.20)
    assert reading.range_cm == pytest.approx(14)
    assert gate.update("capture", True, reading, 0.20)


def test_score_outside_goal_preserves_active_capture(pipeline_fixture):
    pipe, sensor, rgb, _ = pipeline_fixture
    pipe.step(rgb, 0.1)
    for now in (0.15, 0.20):
        echo(sensor, now, 15.0)
        assert not pipe.step(rgb, now).get("ultrasonic_capture_triggered")
    pipe.trigger_mission_event("scored", 0.21)
    echo(sensor, 0.25, 15.0)
    assert pipe.step(rgb, 0.25)["ultrasonic_capture_triggered"]


def test_snapshot_without_sample_age_cannot_confirm_after_reset():
    from dataclasses import replace
    sensor = UltrasonicFilter()
    gate = CaptureProximityGate(required_hits=1)
    gate.reset(last_samples=0)
    echo(sensor, 0.1, 15.0)
    reading = replace(sensor.snapshot(0.2), recent_echoes=None, age_ms=None)
    assert not gate.update("capture", True, reading, 0.2)


def test_missing_pipeline_reading_breaks_streak(pipeline_fixture, monkeypatch):
    pipe, sensor, rgb, _ = pipeline_fixture
    pipe.step(rgb, 0.1)
    echo(sensor, 0.15, 15)
    pipe.step(rgb, 0.15)
    echo(sensor, 0.20, 15)
    with monkeypatch.context() as patch:
        patch.setattr(sensor, "snapshot", lambda now: None)
        pipe.step(rgb, 0.20)
    for now in (0.25, 0.30):
        echo(sensor, now, 15)
        assert not pipe.step(rgb, now).get("ultrasonic_capture_triggered")
    echo(sensor, 0.35, 15)
    assert pipe.step(rgb, 0.35)["ultrasonic_capture_triggered"]
