"""Flight-pipeline lab console. Loopback HTTP, five-second RAM capture, deferred export.

Start through an SSH tunnel. No serial, radio, motor, or flight-controller transport.
"""

import argparse
import base64
from collections import deque
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import platform
import re
import shutil
import signal
import threading
import time
from urllib.parse import unquote, urlsplit

import cv2

from dtr.flight import ColorTracker, Mission
from dtr.flight_lab import CaptureBuffer, export_capture, preview_mask, validate_capture
from dtr.flight_pipeline import FlightPipeline
from dtr.raw_capture import spool_capture
from dtr.lab_rehearsal import Rehearsal, validate_event
from dtr.flight_telemetry import add_mapping_arguments, mapping_from_args, mapping_identity_paths
from dtr.runtime import resolve_tflite_threads
from dtr.search_worker import DEFAULT_BALLOON_LIMIT, ModelSearch, SearchWorker
from dtr.ultrasonic import CaptureProximityGate, PigpioHCSR04

try:
    from scripts.pi_flight_loop import Camera, Replay
except ModuleNotFoundError:
    from pi_flight_loop import Camera, Replay

PAGE = Path(__file__).resolve().parents[1] / 'src/dtr/static/flight_lab.html'
BUSY = ('capturing', 'exporting')
SESSION_ID = re.compile(r'\d{8}T\d{6}-[0-9a-f]{8}')
SNAPSHOT_IDLE_S = 3
SNAPSHOT_INTERVAL_S = .4


def jpeg_bytes(rgb):
    ok, encoded = cv2.imencode('.jpg', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                               [cv2.IMWRITE_JPEG_QUALITY, 75])
    if not ok:
        raise OSError('Preview encoding failed')
    return encoded.tobytes()


def jpeg(rgb):
    return base64.b64encode(jpeg_bytes(rgb)).decode('ascii')


def _deque_metrics(times, refresh):
    n_t = len(times)
    if n_t > 1:
        it = iter(times)
        first = prev = next(it)
        max_gap = float('-inf')
        for cur in it:
            gap = cur - prev
            if gap > max_gap:
                max_gap = gap
            prev = cur
        fps = float((n_t - 1) / (prev - first))
        max_gap_ms = float(max_gap * 1000)
    else:
        fps, max_gap_ms = None, None
    n_r = len(refresh)
    search_refresh_ms = float((refresh[-1] - refresh[0]) / (n_r - 1) * 1000) if n_r > 1 else None
    return fps, max_gap_ms, search_refresh_ms


class Lab:
    def __init__(self, source, pipeline, root, identities, capture_mode="legacy"):
        self.capture_mode = capture_mode
        self.spool_thread = None
        self.source, self.pipeline = source, pipeline
        self.root, self.identities = Path(root), identities
        self.root.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.snapshot_encode_lock = threading.Lock()
        self.snapshot_requested_at = float('-inf')
        self.snapshot_frame_at = float('-inf')
        self.snapshot_jpeg_at = float('-inf')
        self.snapshot_frame = self.snapshot_jpeg = None
        self.capture = CaptureBuffer(wall_clock_offset_s=identities.get('wall_clock_offset_s', 0.))
        self.active_transfers = 0
        self.running, self.ready, self.error = True, False, None
        self.phase, self.goal_color = 'balloon', pipeline.mission.goal_color
        self.pending_config, self.pending_mission_event, self.frame = None, None, None
        self.flight_telemetry = None
        self.last_row, self.last_frame_time = None, None
        self.rehearsal = Rehearsal(self._record_rehearsal_event)
        self.event_log_name = f'operator-events-{self.rehearsal.server_session}.jsonl'
        fd = os.open(self.root / self.event_log_name, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        os.close(fd)
        self.sequence, self.search_count, self.last_frame_at, self.preview_at, self.watched_at = 0, 0, 0., 0., 0.
        self.times, self.refresh = deque(maxlen=100), deque(maxlen=20)
        self.sessions = []
        for path in sorted(self.root.glob('*/summary.json'), reverse=True):
            try:
                result = json.loads(path.read_text())
                if result.get('export_complete', result.get('complete')) and SESSION_ID.fullmatch(path.parent.name):
                    self.sessions.append(result)
            except (OSError, ValueError):
                continue
        self.sessions = self.sessions[:100]

    def configure(self, payload):
        phase, colour = payload.get('phase'), payload.get('goal_color')
        if phase not in ('balloon', 'goal') or colour not in ('orange', 'yellow'):
            raise ValueError('Choose balloon/goal and orange/yellow goal colour')
        with self.lock:
            if self.capture.state in BUSY:
                raise RuntimeError('Wait until the current take is saved')
            if self.active_transfers:
                raise RuntimeError('Wait for take playback or downloads to finish before capture')
            if self.rehearsal.pending:
                raise RuntimeError('Wait for pending rehearsal events to reach the next frame')
            self.pending_config = (phase, colour)
            self.ready = False

    def mission_event(self, payload):
        event = payload.get('event')
        if event not in ('captured', 'scored', 'capture_failed'):
            raise ValueError('Choose captured, scored, or capture_failed')
        with self.lock:
            if self.capture.state in BUSY:
                raise RuntimeError('Wait until the current take is saved')
            self.pending_mission_event = event
            return dict(ok=True, event=event)

    def start_capture(self, payload):
        with self.lock:
            if self.capture.state in BUSY:
                raise RuntimeError('Wait until the current take is saved')
            if self.active_transfers:
                raise RuntimeError('Wait for take playback or downloads to finish before capture')
            if not self.ready or self.error or time.monotonic() - self.last_frame_at > 2:
                raise RuntimeError('Camera and flight pipeline must be ready before capture')
            if shutil.disk_usage(self.root).free < 500 * 1024 * 1024:
                raise ValueError('At least 500 MB free space is required')
            metadata = validate_capture(payload, self.phase, self.goal_color)
            metadata['source'] = self.identities['source']
            metadata['worker_errors_before'] = self.pipeline.worker.errors
            metadata['worker_restarts_before'] = self.pipeline.worker.restarts
            metadata['rehearsal_server_session'] = self.rehearsal.server_session
            metadata['operator_event_log'] = self.event_log_name
            metadata['rehearsal_initial'] = self.rehearsal.snapshot(time.monotonic(),
                self.last_row, source=self.identities['source'], frame_sequence=self.sequence)
            ident = self.capture.start(metadata, time.monotonic())
            return dict(id=ident, state='capturing')

    def _record_rehearsal_event(self, event):
        # Small operator records are persisted by the request/frame owner. Image
        # encoding remains deferred; this measured path does not claim no I/O.
        previous = len(self.capture.events)
        self.capture.record_event(event)
        try:
            with (self.root / self.event_log_name).open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(event, allow_nan=False) + '\n')
                stream.flush()
        except OSError:
            del self.capture.events[previous:]
            raise

    def record_rehearsal(self, payload):
        settings = validate_event(payload)
        with self.lock:
            now = time.monotonic()
            if settings['action'] != 'vacuum_off':
                if self.capture.state == 'exporting':
                    raise RuntimeError('Wait until the current take is saved')
                if (not self.ready or self.error or self.pending_config is not None
                        or now - self.last_frame_at > 2):
                    raise RuntimeError('Camera and flight pipeline must be ready for rehearsal')
            event = self.rehearsal.receive(payload, now, frame_sequence=self.sequence,
                                           frame_time=self.last_frame_time)
            return dict(event, event_log=self.event_log_name)

    def _apply_rehearsal(self, now):
        def transition(phase, when):
            self.pipeline.configure(phase, self.goal_color, when)
            self.phase = phase
            self.times.clear()
            self.refresh.clear()
        return self.rehearsal.apply(now, transition)

    def telemetry(self):
        self.check_health()
        with self.lock:
            now = time.monotonic()
            stale = now - self.last_frame_at > 3
            fps, max_gap_ms, search_refresh_ms = _deque_metrics(self.times, self.refresh)
            capture = self.capture.status(now)
            result = capture.get('result')
            if result is not None:
                capture['result'] = {k: result.get(k) for k in
                    ('id', 'bytes', 'sha256', 'frames', 'created_at', 'source',
                     'complete', 'export_complete', 'capture_error') if k in result}
            return dict(
                source=self.identities['source'],
                ready=self.ready and not stale and not self.error,
                error=self.error,
                frame_age_ms=(now - self.last_frame_at) * 1000 if self.last_frame_at else None,
                acquisition_age_ms=((now - self.last_frame_time) * 1000
                                    if self.last_frame_time is not None else None),
                phase=self.phase,
                goal_color=self.goal_color,
                metrics=dict(fps=fps, max_gap_ms=max_gap_ms,
                             search_refresh_ms=search_refresh_ms,
                             search_count=self.search_count,
                             worker_errors=self.pipeline.worker.errors,
                             worker_restarts=self.pipeline.worker.restarts),
                flight_telemetry=self.flight_telemetry if not stale else None,
                capture=capture,
                bundle=self.identities.get('bundle'),
            )

    def raw_captures(self):
        result = []
        for path in sorted(self.root.glob("*/raw-summary.json"), reverse=True):
            if not SESSION_ID.fullmatch(path.parent.name) or path.is_symlink():
                continue
            try:
                entry = json.loads(path.read_text())
                archive = path.parent / "capture.tar"
                if entry["id"] == path.parent.name and archive.is_file() and not archive.is_symlink():
                    result.append(entry)
            except (OSError, ValueError, KeyError):
                continue
        return result[:100]

    def state(self, watch=True):
        self.check_health()
        with self.lock:
            now = time.monotonic()
            if watch:
                self.watched_at = now
            stale = now - self.last_frame_at > 3
            fps, max_gap_ms, search_refresh_ms = _deque_metrics(self.times, self.refresh)
            return dict(ready=self.ready and not stale and not self.error,
                        error=self.error, phase=self.phase, goal_color=self.goal_color,
                        source=self.identities['source'],
                        bundle=self.identities.get('bundle'),
                        identities=self.identities,
                        capabilities=dict(rehearsal=True, capture_series=True, data_purpose=True),
                        rehearsal=dict(self.rehearsal.snapshot(now, None if stale else self.last_row,
                                            source=self.identities['source'], frame_sequence=self.sequence),
                                       recent_events=list(self.rehearsal.recent),
                                       pending_events=len(self.rehearsal.pending), event_log=self.event_log_name),
                        flight_telemetry=self.flight_telemetry if not stale else None,
                        frame=None if not watch or self.capture.state in BUSY else self.frame,
                        frame_age_ms=(now - self.last_frame_at) * 1000 if self.last_frame_at else None,
                        acquisition_age_ms=((now - self.last_frame_time) * 1000
                                            if self.last_frame_time is not None else None),
                        metrics=dict(fps=fps, max_gap_ms=max_gap_ms,
                                     search_refresh_ms=search_refresh_ms,
                                     search_count=self.search_count,
                                     worker_errors=self.pipeline.worker.errors,
                                     worker_restarts=self.pipeline.worker.restarts),
                        capture=self.capture.status(now), sessions=[{k: s.get(k) for k in
                            ('id', 'scene', 'phase', 'distance_m', 'target_label', 'frames',
                             'created_at', 'summary_url', 'view_url', 'download_url',
                             'complete', 'export_complete', 'capture_error')}
                            for s in self.sessions])

    def check_health(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if (self.capture.state == 'capturing' and now - self.last_frame_at > 1
                    and now - self.capture.started > 1):
                self.error = 'Camera frame stream stalled; restart the viewer before another take'
                self.ready, self.running = False, False
                self.capture.finish(self.error, now=now)

    # Called with self.lock held by the camera loop.
    def _refresh_snapshot(self, rgb, now):
        if self.capture.state == 'exporting' or now - self.snapshot_requested_at >= SNAPSHOT_IDLE_S:
            self.snapshot_frame = self.snapshot_jpeg = None
        elif now - self.snapshot_frame_at >= SNAPSHOT_INTERVAL_S:
            self.snapshot_frame = rgb.copy()
            self.snapshot_frame_at = now

    def _snapshot_error(self):
        if not self.running:
            return 'Camera loop stopped'
        if self.capture.state == 'exporting':
            return 'Capture export in progress'
        if self.snapshot_frame is None:
            return 'Waiting for a camera frame'

    def snapshot(self):
        with self.snapshot_encode_lock:
            with self.lock:
                now = time.monotonic()
                if now - self.snapshot_requested_at >= SNAPSHOT_IDLE_S:
                    self.snapshot_frame = self.snapshot_jpeg = None
                self.snapshot_requested_at = now
                error = self._snapshot_error()
                if error:
                    return None, error
                if self.snapshot_jpeg is not None and now - self.snapshot_jpeg_at < SNAPSHOT_INTERVAL_S:
                    return self.snapshot_jpeg, None
                rgb = self.snapshot_frame
            try:
                image = jpeg_bytes(rgb)
            except (OSError, cv2.error):
                return None, 'Camera frame encoding failed'
            with self.lock:
                error = self._snapshot_error()
                if error:
                    return None, error
                self.snapshot_jpeg, self.snapshot_jpeg_at = image, time.monotonic()
                return image, None

    def loop(self):
        try:
            while self.running:
                with self.lock:
                    if self.pending_config is not None:
                        self.phase, self.goal_color = self.pending_config
                        self.pipeline.configure(self.phase, self.goal_color, time.monotonic())
                        self.pending_config = None
                        self.times.clear()
                        self.refresh.clear()
                    if self.pending_mission_event is not None:
                        self.pipeline.trigger_mission_event(self.pending_mission_event, time.monotonic())
                        self.phase = 'goal' if self.pipeline.mission.search_phase == 'goal' else 'balloon'
                        self.pending_mission_event = None
                rgb, now = self.source.read()
                if not self.running:
                    break
                started = time.perf_counter()
                with self.lock:
                    applied_events = self._apply_rehearsal(now)
                    row = self.pipeline.step(rgb, now)
                    self.phase = 'goal' if self.pipeline.mission.search_phase == 'goal' else 'balloon'
                    if self.capture.state == 'capturing':
                        row['rehearsal'] = self.rehearsal.snapshot(now, row,
                            source=self.identities['source'], frame_sequence=self.sequence + 1)
                        row['rehearsal']['applied_event_ids'] = applied_events
                row['pipeline_ms'] = (time.perf_counter() - started) * 1000
                row['frame_time'] = now
                metadata = getattr(self.source, 'last_metadata', {})
                row['sensor_timestamp_ns'] = metadata.get('SensorTimestamp')
                row['exposure_us'] = metadata.get('ExposureTime')
                row['analogue_gain'] = metadata.get('AnalogueGain')
                row['loop_completed'] = time.monotonic()
                row['worker_errors'] = self.pipeline.worker.errors
                row['worker_restarts'] = self.pipeline.worker.restarts
                row['worker_state'] = self.pipeline.worker.state
                with self.lock:
                    self.last_frame_at = time.monotonic()
                    self.flight_telemetry = row.get('flight_telemetry')
                    self.last_row, self.last_frame_time = row, now
                    self.sequence += 1
                    preview_seq = self.sequence
                    self.times.append(row['loop_completed'])
                    if row['search_result'] is not None:
                        self.refresh.append(now)
                        self.search_count += 1
                    self.ready = self.pipeline.worker.state in ('idle', 'busy') and self.pending_config is None
                    busy_before = self.capture.state in BUSY
                    copied = time.perf_counter()
                    self.capture.append(rgb, row, now)
                    if self.capture.state == 'capturing' and self.capture.frames:
                        self.capture.frames[-1][1]['record_copy_ms'] = (time.perf_counter() - copied) * 1000
                    exporting = self.capture.state == 'exporting'
                    if exporting:
                        self.ready = False
                    self._refresh_snapshot(rgb, self.last_frame_at)
                    preview = (self.capture_mode == "legacy" and not busy_before and not exporting and now - self.preview_at >= .5
                               and now - self.watched_at < 3)
                if exporting:
                    # No image encoding/export I/O inside the timed interval.
                    if self.capture_mode == "raw":
                        if self.capture.state == "exporting" and (self.spool_thread is None or not self.spool_thread.is_alive()):
                            self.spool_thread = threading.Thread(target=self._spool, daemon=True)
                            self.spool_thread.start()
                    else:
                        self._export()
                        with self.lock:
                            self.times.clear()
                            self.refresh.clear()
                elif preview:
                    # Compute preview mask and JPEG encoding outside self.lock so
                    # /api/telemetry (10 Hz) is never stalled behind preview I/O.
                    mask = preview_mask(rgb, row)
                    frame_payload = dict(jpeg=jpeg(rgb), mask_jpeg=jpeg(mask), sequence=preview_seq,
                                         tracks=row['tracks'], message=row['message'],
                                         flight_telemetry=row.get('flight_telemetry'))
                    with self.lock:
                        if self.capture.state not in BUSY:
                            self.frame = frame_payload
                            self.preview_at = now
        except Exception as error:
            with self.lock:
                self.error, self.ready = f'{type(error).__name__}: {error}', False
                self.capture.finish(self.error)
        finally:
            with self.lock:
                self.running = False
                self.snapshot_frame = self.snapshot_jpeg = None
                self.capture.finish('Camera loop stopped before the take finished')
                try:
                    self.rehearsal.cancel_pending(time.monotonic())
                except (OSError, RuntimeError):
                    self.error = 'Could not persist pending rehearsal shutdown status'
            self.source.close()
            self.pipeline.worker.close()

    def _spool(self):
        try:
            result = spool_capture(self.capture, self.root, self.identities, publish=False)
            with self.lock:
                self.capture.result = result
                self.capture.frames = []
                self.capture.state = "complete"
        except Exception as error:
            with self.lock:
                self.capture.error = f"Raw spool failed: {error}"
                self.capture.state = "failed"

    def _export(self):
        try:
            summary = export_capture(self.capture, self.root, self.identities)
            with self.lock:
                self.sessions.insert(0, summary)
                self.sessions = self.sessions[:100]
        except Exception:
            # Catch even an unexpected exporter setup failure so the UI can retry.
            with self.lock:
                if self.capture.state == 'exporting':
                    self.capture.error = 'Export failed before completion'
                    self.capture.state = 'failed'


def review_page(ident):
    # All user text is assigned through textContent. Playback uses actual frame offsets.
    return '''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Recorded flight take</title><style>body{font:16px system-ui;background:#edf3fa;color:#172c45;max-width:1050px;margin:32px auto;padding:16px}img{width:100%;image-rendering:auto;background:#142337}button,select,a{font:inherit;margin:8px;padding:8px}pre{white-space:pre-wrap;overflow-wrap:anywhere}input{width:100%}</style>
<a href="/">Back to Flight lab</a><h1>Recorded take</h1><p id="meta"></p>
<select id="mode" aria-label="Image view"><option value="overlay">Selection boxes</option><option value="raw">Raw camera</option><option value="mask">Search colour masks</option><option value="tracker_mask">Tracker colour bands</option></select>
<button id="play">Play</button><span id="position"></span><img id="image" alt="Recorded frame"><input id="seek" type="range" min="0" value="0" aria-label="Recorded frame">
<p>Masks are reconstructed after capture. Boxes and messages are the results recorded during the live run.</p>
<a href="download.zip">Download complete take</a><a href="summary.json">Results JSON</a><a href="wire-v1.jsonl">Exact v1 wire log</a><a href="esp32-draft.jsonl">XYZ draft log</a><a href="clip.avi" id="video">AVI preview</a><h2>Recorded frame telemetry</h2><pre id="frameTelemetry"></pre><h2>Take results</h2><pre id="result"></pre>
<script>const base='/sessions/IDENT/';let rows=[],index=0,playing=false,timer;
const $=id=>document.getElementById(id);function show(){if(!rows.length)return;$('image').src=base+rows[index][$('mode').value];$('seek').value=index;$('frameTelemetry').textContent=JSON.stringify(rows[index].flight_telemetry||{status:'Legacy take: no coordinate telemetry recorded'},null,2);$('position').textContent=`Frame ${index+1}/${rows.length}, ${rows[index].offset_s.toFixed(3)} s`;}
function tick(){show();if(!playing)return;if(index+1>=rows.length){playing=false;$('play').textContent='Play';return;}const delay=(rows[index+1].offset_s-rows[index].offset_s)*1000;index++;timer=setTimeout(tick,Math.max(1,delay));}
$('play').onclick=()=>{playing=!playing;clearTimeout(timer);$('play').textContent=playing?'Pause':'Play';if(playing){if(index===rows.length-1)index=0;tick();}};$('seek').oninput=()=>{index=+$('seek').value;show();};$('mode').onchange=show;
Promise.all([fetch(base+'summary.json').then(r=>r.json()),fetch(base+'frames.jsonl').then(r=>r.text())]).then(([s,t])=>{rows=t.trim().split('\\n').map(l=>JSON.parse(l));$('seek').max=rows.length-1;$('meta').textContent=`${s.scene} / ${s.target_label} / measured ${s.distance_m} m (lens to target centre) / ${s.frames} frames`;$('result').textContent=JSON.stringify(s,null,2);$('video').hidden=!s.video_available;show();}).catch(e=>{$('meta').textContent='Could not load take: '+e.message;});</script></html>'''.replace('IDENT', ident)


def make_handler(lab, port):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def setup(self):
            super().setup()
            if self.connection is not None:
                self.connection.settimeout(15)

        def log_message(self, *_):
            pass

        def reply(self, code, body, content_type='application/json'):
            if isinstance(body, (dict, list)):
                body = json.dumps(body, allow_nan=False).encode()
            elif isinstance(body, str):
                body = body.encode()
            try:
                self.send_response(code)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                self.close_connection = True

        def valid_host(self):
            return self.headers.get('Host') in (f'localhost:{port}', f'127.0.0.1:{port}')

        def do_GET(self):
            if not self.valid_host():
                return self.reply(403, dict(error='Use the localhost SSH tunnel'))
            path = unquote(urlsplit(self.path).path)
            if path == '/':
                return self.reply(200, PAGE.read_bytes(), 'text/html; charset=utf-8')
            if path == '/api/telemetry':
                return self.reply(200, lab.telemetry())
            if path == '/api/raw-captures':
                return self.reply(200, dict(captures=lab.raw_captures()))
            if path == '/api/state':
                return self.reply(200, lab.state())
            if path == '/api/snapshot.jpg':
                image, error = lab.snapshot()
                if error:
                    return self.reply(503, dict(error=error))
                return self.reply(200, image, 'image/jpeg')
            if path == '/api/mapping':
                telemetry = getattr(lab.pipeline, 'telemetry', None)
                if telemetry is None:
                    return self.reply(503, dict(error='Coordinate mapping is not configured'))
                return self.reply(200, telemetry.mapping())
            parts = path.strip('/').split('/')
            if len(parts) == 3 and parts[0] == 'raw-captures' and SESSION_ID.fullmatch(parts[1]) and parts[2] == 'capture.tar':
                with lab.lock:
                    if lab.capture.state in BUSY:
                        return self.reply(409, dict(error='Wait until capture/spooling finishes'))
                    lab.active_transfers += 1
                try:
                    folder = lab.root / parts[1]
                    summary_file = folder / 'raw-summary.json'
                    file = folder / 'capture.tar'
                    valid = False
                    if (not folder.is_symlink() and not summary_file.is_symlink()
                            and summary_file.is_file() and not file.is_symlink() and file.is_file()):
                        try:
                            entry = json.loads(summary_file.read_text())
                            valid = entry.get('id') == parts[1]
                        except (OSError, ValueError):
                            valid = False
                    if not valid:
                        return self.reply(404, dict(error='Not found'))
                    try:
                        with file.open('rb') as stream:
                            self.send_response(200)
                            self.send_header('Content-Type', 'application/x-tar')
                            self.send_header('Content-Length', str(file.stat().st_size))
                            self.end_headers()
                            shutil.copyfileobj(stream, self.wfile, 64 * 1024)
                    except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                        self.close_connection = True
                    return
                finally:
                    with lab.lock:
                        lab.active_transfers -= 1
            if len(parts) < 3 or parts[0] != 'sessions' or not SESSION_ID.fullmatch(parts[1]):
                return self.reply(404, dict(error='Not found'))
            with lab.lock:
                if lab.capture.state in BUSY:
                    return self.reply(409, dict(error='Playback and downloads pause during capture'))
                lab.active_transfers += 1
            try:
                return self.session_file(parts)
            finally:
                with lab.lock:
                    lab.active_transfers -= 1

        def session_file(self, parts):
            folder = lab.root / parts[1]
            if not (folder / 'summary.json').is_file():
                return self.reply(404, dict(error='Take is not complete'))
            if parts[2:] == ['view']:
                return self.reply(200, review_page(parts[1]), 'text/html; charset=utf-8')
            relative = Path(*parts[2:])
            allowed = (str(relative) in ('summary.json', 'scene.json', 'frames.jsonl', 'clip.avi', 'download.zip',
                                        'wire-v1.jsonl', 'wire-v2.jsonl', 'esp32-draft.jsonl', 'mapping.json',
                                        'rehearsal.jsonl', 'events.jsonl')
                       or (len(relative.parts) == 2 and relative.parts[0] in
                           ('raw', 'masks', 'overlay', 'tracker-masks')
                           and re.fullmatch(r'\d{4}\.png', relative.name)))
            file = folder / relative
            if not allowed or not file.is_file():
                return self.reply(404, dict(error='Not found'))
            types = {'.png': 'image/png', '.json': 'application/json', '.jsonl': 'application/x-ndjson',
                     '.avi': 'video/x-msvideo', '.zip': 'application/zip'}
            try:
                self.send_response(200)
                self.send_header('Content-Type', types.get(file.suffix, 'application/octet-stream'))
                self.send_header('Content-Length', str(file.stat().st_size))
                if file.suffix in ('.zip', '.avi'):
                    self.send_header('Content-Disposition', f'attachment; filename="{parts[1]}{file.suffix}"')
                self.end_headers()
                with file.open('rb') as stream:
                    shutil.copyfileobj(stream, self.wfile, 64 * 1024)
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                self.close_connection = True

        def do_POST(self):
            if not self.valid_host() or self.headers.get('X-Lab-Request') != '1':
                return self.reply(403, dict(error='Invalid lab request'))
            if self.headers.get('Origin') not in (None, 'http://' + self.headers.get('Host', '')):
                return self.reply(403, dict(error='Origin does not match lab page'))
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 4096:
                    raise ValueError('Request must be at most 4096 bytes')
                payload = json.loads(self.rfile.read(size))
                if not isinstance(payload, dict):
                    raise ValueError('Settings must be an object')
                if self.path == '/api/config':
                    lab.configure(payload)
                    return self.reply(200, dict(ok=True))
                if self.path == '/api/mission-event':
                    return self.reply(200, lab.mission_event(payload))
                if self.path == '/api/capture':
                    return self.reply(202, lab.start_capture(payload))
                if self.path == '/api/rehearsal':
                    return self.reply(202, lab.record_rehearsal(payload))
                return self.reply(404, dict(error='Not found'))
            except (ValueError, TypeError, UnicodeDecodeError) as error:
                return self.reply(400, dict(error=str(error)))
            except RuntimeError as error:
                return self.reply(409, dict(error=str(error)))
            except OSError:
                return self.reply(503, dict(error='Could not persist rehearsal event; acceptance is unknown'))

    return Handler


class LabHTTPServer(ThreadingHTTPServer):
    daemon_threads = True

    def service_actions(self):
        self.lab.check_health()


MAX_THREADS = 8


def resolve_cv_threads(value=None):
    """Explicit --cv-threads, else optional DTR_CV_THREADS, else None (OpenCV default)."""
    if value is None:
        raw = os.environ.get('DTR_CV_THREADS')
        if raw is None or not raw.strip():
            return None
        try:
            value = int(raw.strip())
        except ValueError:
            raise ValueError(f'DTR_CV_THREADS must be an integer, got {raw!r}') from None
    if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= MAX_THREADS:
        raise ValueError(f'OpenCV threads must be from 1 to {MAX_THREADS}, got {value!r}')
    return value


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture-mode', choices=('raw', 'legacy'), default='raw')
    parser.add_argument('--balloon-model', required=True)
    parser.add_argument('--goal-model', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--port', type=int, default=8770)
    parser.add_argument('--balloon-limit', type=int, default=DEFAULT_BALLOON_LIMIT)
    parser.add_argument('--wall-clock-offset-s', type=float, default=0.,
                        help='Mac-derived offset for labels only; frame timing stays monotonic')
    parser.add_argument('--replay', help='Synthetic/stored frame glob for interface testing only')
    parser.add_argument('--search-niceness', type=int, default=19,
                        help='nice value for the search child, 0..19 (default 19)')
    parser.add_argument('--tflite-threads', type=int, default=None,
                        help='TFLite interpreter threads, 1..8 (default: DTR_TFLITE_THREADS or 1)')
    parser.add_argument('--cv-threads', type=int, default=None,
                        help='OpenCV threads, 1..8 (default: DTR_CV_THREADS or OpenCV default)')
    parser.add_argument('--triangle-point-up', action='store_true',
                        help='Use point-up for target elevation when triangle orientation is unknown')
    parser.add_argument('--exposure-ev', type=float, default=None,
                        help='Optional Picamera2 ExposureValue trim (e.g. +0.7 for dim venues)')
    parser.add_argument('--awb-mode', choices=('auto', 'indoor', 'fluorescent', 'tungsten', 'daylight'),
                        default=None, help='Optional Picamera2 AWB mode')
    parser.add_argument('--ultrasonic-trig', type=int, default=None,
                        help='Optional Elegoo HC-SR04 BCM TRIG GPIO pin (requires pigpiod)')
    parser.add_argument('--ultrasonic-echo', type=int, default=None,
                        help='Optional Elegoo HC-SR04 BCM ECHO GPIO pin (via 5V->3.3V divider)')
    parser.add_argument('--ultrasonic-capture-cm', type=float, default=25.0,
                        help='Close-range capture confirmation threshold in cm (default 25.0)')
    add_mapping_arguments(parser)
    return parser


def parse_args(argv=None):
    """Parse and validate; thread settings resolve from the environment when not given."""
    parser = build_parser()
    args = parser.parse_args(argv)
    if not 1 <= args.balloon_limit <= 64:
        parser.error('Balloon limit must be between 1 and 64')
    if not 1024 <= args.port <= 65535:
        parser.error('Choose a port from 1024 to 65535')
    if not 0 <= args.search_niceness <= 19:
        parser.error('Search niceness must be between 0 and 19')
    try:
        args.tflite_threads = resolve_tflite_threads(args.tflite_threads)
        args.cv_threads = resolve_cv_threads(args.cv_threads)
    except ValueError as error:
        parser.error(str(error))
    return args


def runtime_identities(args):
    """Process and thread settings recorded with every take."""
    return dict(search_niceness=args.search_niceness, tflite_threads=args.tflite_threads,
                cv_threads=args.cv_threads, machine=platform.machine(), cpu_count=os.cpu_count())


def main():
    args = parse_args()
    if args.cv_threads is not None:
        cv2.setNumThreads(args.cv_threads)
    root = Path(__file__).resolve().parents[1]
    files = [Path(args.balloon_model), Path(args.goal_model),
             Path(args.balloon_model).with_suffix('.json'), Path(args.goal_model).with_suffix('.json'),
             root / 'scripts/pi_flight_loop.py', Path(__file__), PAGE]
    files += list((root / 'src/dtr').glob('*.py'))
    files += mapping_identity_paths(args)
    telemetry = mapping_from_args(args)
    native = os.environ.get('DTR_TFLITE_LIBRARY')
    if native:
        files.append(Path(native))
    identities = dict(source='replay' if args.replay else 'camera', bundle=str(root), fps=20,
                      wall_clock_offset_s=args.wall_clock_offset_s,
                      sensor=[1296, 972], output=[320, 240], rotation_deg=180,
                      balloon_limit=args.balloon_limit,
                      mapping=telemetry.mapping(),
                      hashes={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
                      **runtime_identities(args))
    worker = SearchWorker(ModelSearch(args.balloon_model, args.goal_model, args.balloon_limit,
                                      num_threads=args.tflite_threads, cv_threads=args.cv_threads),
                          niceness=args.search_niceness)
    lab, thread, server, source, ultrasonic = None, None, None, None, None
    try:
        worker.start()
        source = (Replay(args.replay, 20) if args.replay
                  else Camera(20, exposure_ev=args.exposure_ev, awb_mode=args.awb_mode))
        worker.wait_ready()
        capture_gate = None
        if args.ultrasonic_trig is not None and args.ultrasonic_echo is not None:
            ultrasonic = PigpioHCSR04(args.ultrasonic_trig, args.ultrasonic_echo)
            if ultrasonic.start():
                capture_gate = CaptureProximityGate(threshold_cm=args.ultrasonic_capture_cm)
        mission = Mission('yellow', target_sizes=telemetry.geometry.sizes,
                          vector=telemetry.vector_creator(
                              triangle_point_down=not args.triangle_point_up))
        lab = Lab(source, FlightPipeline(worker, ColorTracker(), mission, telemetry=telemetry,
                                         ultrasonic=ultrasonic, capture_gate=capture_gate),
                  args.output, identities, capture_mode=args.capture_mode)
        server = LabHTTPServer(('127.0.0.1', args.port), make_handler(lab, args.port))
        server.lab = lab
        thread = threading.Thread(target=lab.loop, daemon=True)
        thread.start()
        def stop(*_):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, stop)
        print(json.dumps(dict(url=f'http://127.0.0.1:{args.port}', source=identities['source'],
                              output=str(lab.root))), flush=True)
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        if lab:
            lab.running = False
        if server:
            server.server_close()
        if thread:
            thread.join(10)
        if thread is None or not thread.is_alive():
            if source and lab is None:
                source.close()
            worker.close()
        if ultrasonic is not None:
            ultrasonic.close()


if __name__ == '__main__':
    main()
