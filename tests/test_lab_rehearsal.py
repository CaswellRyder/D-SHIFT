"""Generated rehearsal checks; no camera, Pi, controller, or network connection."""

from copy import deepcopy
import io
import json
import zipfile

import numpy as np
import pytest

from dtr.flight import ColorTracker, Mission, Track
from dtr.flight_lab import CaptureBuffer, export_capture, validate_capture
from dtr.flight_pipeline import FlightPipeline
from dtr.lab_rehearsal import Rehearsal, validate_event
from scripts import pi_flight_lab as lab_web


class Worker:
    state = 'idle'
    errors = restarts = 0
    result = None

    def poll(self):
        result, self.result = self.result, None
        return result

    def submit(self, *_):
        return True


def make_lab(tmp_path, monkeypatch, now=10.):
    monkeypatch.setattr(lab_web.time, 'monotonic', lambda: now)
    pipeline = FlightPipeline(Worker(), ColorTracker(), Mission('yellow'))
    lab = lab_web.Lab(None, pipeline, tmp_path, dict(source='replay', bundle='fixture',
                                                    hashes={'fixture': 'unchanged'}, mapping={}))
    lab.ready, lab.last_frame_at, lab.last_frame_time = True, now, now - .01
    lab.sequence = 12
    return lab


def receive(rehearsal, action, now=10., **extra):
    return rehearsal.receive(dict(action=action, **extra), now,
                             frame_sequence=12, frame_time=now - .05)


def test_timed_request_expires_from_receipt_not_late_application():
    records = []
    rehearsal = Rehearsal(records.append)
    event = receive(rehearsal, 'vacuum_intake', duration_s=1.)
    rehearsal.apply(10.8, lambda *_: None)
    assert rehearsal.snapshot(10.9)['operator_vacuum']['mode'] == 'intake'
    assert rehearsal.snapshot(11.)['operator_vacuum']['mode'] == 'off'
    assert records[1]['expires_at_monotonic'] == 11.
    assert event['transmitted'] is False and event['applied'] is False


def test_expired_request_does_not_revive_at_next_frame():
    records = []
    rehearsal = Rehearsal(records.append)
    receive(rehearsal, 'vacuum_intake', duration_s=5.)
    rehearsal.apply(10., lambda *_: None)
    receive(rehearsal, 'vacuum_reverse', now=10.2, duration_s=.1)
    rehearsal.apply(11., lambda *_: None)
    assert records[-1]['status'] == 'expired_before_application'
    assert rehearsal.snapshot(11.)['operator_vacuum']['mode'] == 'off'


def test_off_supersedes_pending_intake_even_without_a_ready_camera():
    records = []
    rehearsal = Rehearsal(records.append)
    receive(rehearsal, 'vacuum_intake')
    receive(rehearsal, 'vacuum_off', now=10.1)
    rehearsal.apply(10.2, lambda *_: None)
    assert records[-1]['status'] == 'superseded'
    assert rehearsal.snapshot(10.2)['operator_vacuum']['mode'] == 'off'


def test_operator_event_cannot_attach_to_an_earlier_camera_frame():
    rehearsal = Rehearsal(lambda _: None)
    receive(rehearsal, 'capture_observed', now=10.1)
    transitions = []
    assert rehearsal.apply(10., lambda *args: transitions.append(args)) == []
    assert len(rehearsal.pending) == 1
    rehearsal.apply(10.2, lambda *args: transitions.append(args))
    assert transitions == [('goal', 10.2)]


def test_possession_requires_explicit_manual_observation():
    rehearsal = Rehearsal(lambda _: None)
    row = dict(message=dict(cmd='FAN_ON', fan=True, target=None), selected_track_id=None)
    assert rehearsal.snapshot(10., row)['possession']['state'] == 'unknown'
    receive(rehearsal, 'capture_observed')
    rehearsal.apply(10., lambda *_: None)
    snap = rehearsal.snapshot(10.)
    assert snap['possession']['state'] == 'held'
    assert snap['possession']['source'] == 'manual_operator'
    assert snap['controller_ack'] is None and snap['applied'] is False
    receive(rehearsal, 'release_observed', now=11.)
    rehearsal.apply(11., lambda *_: None)
    assert rehearsal.snapshot(11.)['possession']['state'] == 'released'


@pytest.mark.parametrize('payload', [None, [], {}, {'action': []}, {'action': 'FAN_ON'},
    {'action': 'vacuum_reverse', 'duration_s': True},
    {'action': 'vacuum_intake', 'duration_s': float('nan')},
    {'action': 'vacuum_intake', 'duration_s': 0},
    {'action': 'vacuum_intake', 'duration_s': 5.1},
    {'action': 'capture_observed', 'duration_s': 1},
    {'action': 'vacuum_off', 'note': 'x' * 501},
    {'action': 'vacuum_intake', 'opcode': 3}])
def test_invalid_or_wire_like_requests_are_rejected(payload):
    with pytest.raises(ValueError):
        validate_event(payload)


def test_bounded_queue_and_log_failure_cannot_acknowledge_success():
    rehearsal = Rehearsal(lambda _: None, max_pending=1)
    receive(rehearsal, 'capture_observed')
    with pytest.raises(RuntimeError, match='queue is full'):
        receive(rehearsal, 'capture_observed')

    def fail(_):
        raise OSError('fixture storage unavailable')
    rehearsal = Rehearsal(fail)
    with pytest.raises(OSError):
        receive(rehearsal, 'vacuum_intake')
    assert not rehearsal.pending and rehearsal.sequence == 1  # Never reuse an uncertain receipt id.


@pytest.mark.parametrize('action', ['capture_observed', 'vacuum_off'])
def test_applied_state_is_never_relogged_as_unapplied_after_storage_failure(action):
    records = []

    def record(event):
        if event['status'] == 'applied_to_rehearsal':
            raise OSError('fixture terminal record failed')
        records.append(event)

    rehearsal = Rehearsal(record)
    transitions = []
    with pytest.raises(OSError):
        receive(rehearsal, action)
        rehearsal.apply(10., lambda *args: transitions.append(args))
    assert not rehearsal.pending
    assert rehearsal.recent[-1]['status'] == 'applied_to_rehearsal'
    assert rehearsal.recent[-1]['persistence'] == 'failed'
    assert rehearsal.snapshot(10.)['persistence_error'] is True
    if action == 'capture_observed':
        assert transitions == [('goal', 10.)]
        assert rehearsal.snapshot(10.)['possession']['state'] == 'held'
    rehearsal.cancel_pending(11.)
    assert not any(r['status'] == 'not_applied_loop_stopped' for r in records)


def test_shutdown_records_unapplied_events():
    records = []
    rehearsal = Rehearsal(records.append)
    event = receive(rehearsal, 'capture_observed')
    rehearsal.cancel_pending(11.)
    assert records[-1]['event_id'] == event['event_id']
    assert records[-1]['status'] == 'not_applied_loop_stopped'
    assert not rehearsal.pending


def test_stale_camera_rejects_commands_but_accepts_off(tmp_path, monkeypatch):
    lab = make_lab(tmp_path, monkeypatch)
    lab.ready = False
    with pytest.raises(RuntimeError, match='must be ready'):
        lab.record_rehearsal({'action': 'vacuum_intake'})
    event = lab.record_rehearsal({'action': 'vacuum_off'})
    assert event['status'] == 'received'
    assert len((tmp_path / lab.event_log_name).read_text().splitlines()) == 2
    lab.ready, lab.last_frame_at = True, 7.
    with pytest.raises(RuntimeError, match='must be ready'):
        lab.record_rehearsal({'action': 'capture_observed'})


def test_phase_transition_clears_tracks_and_rejects_prior_epoch(tmp_path, monkeypatch):
    lab = make_lab(tmp_path, monkeypatch)
    lab.pipeline.tracker.tracks = [Track(1, 'green_balloon', [10., 10., 20., 20.], 9., 9.)]
    event = lab.record_rehearsal({'action': 'capture_observed'})
    assert lab.phase == 'balloon'  # Receipt does not yet claim frame-boundary application.
    assert lab._apply_rehearsal(10.) == [event['event_id']]
    assert lab.phase == 'goal' and lab.pipeline.mission.search_phase == 'goal'
    assert not lab.pipeline.tracker.tracks
    lab.record_rehearsal({'action': 'release_observed'})
    lab._apply_rehearsal(10.1)
    lab.pipeline.worker.result = dict(phase='balloon', frame_time=9.9, search_ms=200,
        detections=[dict(label='green_balloon', score=.99, box=[10., 10., 20., 20.])])
    lab.pipeline.step(np.zeros((240, 320, 3), np.uint8), 10.2)
    assert lab.phase == 'balloon' and not lab.pipeline.tracker.tracks


def test_event_log_error_returns_http_failure_without_queueing(tmp_path, monkeypatch):
    lab = make_lab(tmp_path, monkeypatch)
    monkeypatch.setattr(lab.rehearsal, 'record', lambda _: (_ for _ in ()).throw(OSError('fixture')))
    handler = lab_web.make_handler(lab, 8770).__new__(lab_web.make_handler(lab, 8770))
    body = json.dumps(dict(action='vacuum_reverse')).encode()
    handler.headers = {'Host': 'localhost:8770', 'X-Lab-Request': '1', 'Content-Length': str(len(body))}
    handler.path, handler.rfile = '/api/rehearsal', io.BytesIO(body)
    replies = []
    handler.reply = lambda *args: replies.append(args)
    handler.do_POST()
    assert replies[0][0] == 503 and not lab.rehearsal.pending


def test_take_contains_tail_event_and_rehearsal_without_hardware_claim(tmp_path, monkeypatch):
    lab = make_lab(tmp_path, monkeypatch)
    lab.capture = CaptureBuffer(duration_s=.1)
    metadata = validate_capture(dict(distance_m=3., target_label='green_balloon'), 'balloon', 'yellow')
    lab.capture.start(metadata, 10.)
    image = np.zeros((240, 320, 3), np.uint8)
    for when in (10.01, 10.08):
        row = lab.pipeline.step(image, when)
        row['frame_time'] = when
        row['rehearsal'] = lab.rehearsal.snapshot(when, row)
        lab.capture.append(image, row, when)
    # Received after the final image, but before the recording window ends.
    event = lab.rehearsal.receive({'action': 'capture_observed'}, 10.09,
                                  frame_sequence=14, frame_time=10.08)
    lab.capture.finish(now=10.1)
    summary = export_capture(lab.capture, tmp_path, lab.identities)
    folder = tmp_path / lab.capture.id
    events = [json.loads(line) for line in (folder / 'events.jsonl').read_text().splitlines()]
    assert events[0]['event_id'] == event['event_id'] and events[0]['status'] == 'received'
    frames = [json.loads(line) for line in (folder / 'rehearsal.jsonl').read_text().splitlines()]
    assert len(frames) == 2 and all(row['applied'] is False for row in frames)
    assert summary['rehearsal']['event_records'] == 1
    with zipfile.ZipFile(folder / 'download.zip') as archive:
        assert {'events.jsonl', 'rehearsal.jsonl'} <= set(archive.namelist())


def test_take_event_bounds_and_limits():
    buffer = CaptureBuffer(duration_s=5.)
    buffer.start({}, 10.)
    event = dict(received_at_monotonic=9.9)
    buffer.record_event(event)
    buffer.record_event(dict(event, received_at_monotonic=15.))
    assert not buffer.events
    for _ in range(512):
        buffer.record_event(dict(event, received_at_monotonic=14.99))
    with pytest.raises(RuntimeError, match='event limit'):
        buffer.record_event(dict(event, received_at_monotonic=14.99))


def test_training_collection_requires_group_and_preserves_default_evaluation():
    payload = dict(distance_m=3., target_label='green_balloon')
    original = deepcopy(payload)
    assert validate_capture(payload, 'balloon', 'yellow')['training_use'] is False
    assert payload == original
    with pytest.raises(ValueError, match='session group'):
        validate_capture(dict(payload, data_purpose='training'), 'balloon', 'yellow')
    training = validate_capture(dict(payload, data_purpose='training', session_group='lab-1109-a'),
                                'balloon', 'yellow')
    assert training['training_use'] is True and training['session_group'] == 'lab-1109-a'
    with pytest.raises(ValueError, match='Data purpose'):
        validate_capture(dict(payload, data_purpose='test'), 'balloon', 'yellow')


def test_capabilities_and_identity_are_available_before_first_capture(tmp_path, monkeypatch):
    lab = make_lab(tmp_path, monkeypatch)
    state = lab.state()
    assert state['capabilities'] == dict(rehearsal=True, capture_series=True, data_purpose=True)
    assert state['identities'] == lab.identities
    assert state['rehearsal']['server_session'] == lab.rehearsal.server_session
    assert state['rehearsal']['possession']['state'] == 'unknown'
