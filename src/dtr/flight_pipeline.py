"""The frame step shared by the flight runner and the lab recorder.

No camera, encoding, storage, HTTP, or actuator transport belongs in this step.
"""

from .flight import Mission


class FlightPipeline:
    def __init__(self, worker, tracker, mission, telemetry=None, ultrasonic=None, capture_gate=None):
        self.worker, self.tracker, self.mission = worker, tracker, mission
        self.telemetry = telemetry
        self.ultrasonic = ultrasonic
        self.capture_gate = capture_gate
        self._last_ultrasonic_samples = 0
        self.phase_since = float('-inf')

    def _sample_watermark(self):
        latest = getattr(self.ultrasonic, 'sample_watermark', None)
        if latest is not None:
            self._last_ultrasonic_samples = max(self._last_ultrasonic_samples, latest())
        return self._last_ultrasonic_samples

    def configure(self, phase, goal_color, now):
        if phase not in ('balloon', 'goal'):
            raise ValueError('Choose balloon or goal')
        # Keep the launch configuration (custom sizes and gates) across phase/colour changes.
        mission = Mission(goal_color, self.tracker.width, self.tracker.height,
                          config=self.mission.config, target_sizes=self.mission.target_sizes, vector=self.mission.vector)
        if phase == 'goal':
            mission.captured()
        self.mission = mission
        self.tracker.clear()
        if self.capture_gate is not None:
            self.capture_gate.reset(last_samples=self._sample_watermark())
        self.phase_since = now

    def trigger_mission_event(self, event, now):
        """Apply an explicit capture/score transition (operator button or sensor)."""
        phase = self.mission.phase
        if event == 'captured':
            self.mission.captured()
        elif event == 'scored':
            self.mission.scored()
        elif event == 'capture_failed':
            self.mission.capture_failed()
        else:
            raise ValueError('Choose captured, scored, or capture_failed')
        if self.mission.phase == phase:
            return
        self.tracker.clear()
        if self.capture_gate is not None:
            self.capture_gate.reset(last_samples=self._sample_watermark())
        self.phase_since = now

    def step(self, rgb, now, on_message=None):
        self.tracker.update(rgb, now)
        result = self.worker.poll()
        if (result is not None and result['phase'] == self.mission.search_phase
                and self.phase_since <= result['frame_time'] <= now):
            self.tracker.merge(result['detections'], result['frame_time'], now)
        tracks = [dict(id=t.id, label=t.label, box=list(t.box), score=float(t.score),
                       center_h=t.center_h, confirmed=float(t.confirmed), seen=float(t.seen), misses=t.misses)
                  for t in self.tracker.tracks]
        phase = self.mission.phase
        ultrasonic_reading = self.ultrasonic.snapshot(now) if self.ultrasonic is not None else None
        if ultrasonic_reading is not None:
            self._last_ultrasonic_samples = max(self._last_ultrasonic_samples,
                                                ultrasonic_reading.samples)
        ultrasonic_triggered = False
        if self.capture_gate is not None:
            gate_phase = phase
            if (phase == 'capture'
                    and now > self.mission.capture_started + self.mission.config.capture_timeout_s):
                gate_phase = 'balloon'
            balloon_visible = any(
                t.misses == 0 and t.label in ('green_balloon', 'purple_balloon')
                for t in self.tracker.tracks
            )
            if self.capture_gate.update(gate_phase, balloon_visible, ultrasonic_reading, now,
                                        capture_started_at=self.mission.capture_started):
                self.trigger_mission_event('captured', now)
                ultrasonic_triggered = True
                phase = self.mission.phase
                tracks = []
        message = self.mission.step(self.tracker.tracks, now)
        if on_message is not None:
            on_message(message)
        if self.mission.phase != phase:
            if self.capture_gate is not None:
                if self.mission.phase == 'capture':
                    self.capture_gate.start_capture(self._sample_watermark())
                elif phase == 'capture':
                    self.capture_gate.reset(last_samples=self._sample_watermark())
            if phase == 'balloon' and self.mission.phase == 'capture':
                active = self.mission.selected_track_id
                self.tracker.tracks[:] = [track for track in self.tracker.tracks if track.id == active]
            else:
                self.tracker.clear()
            self.phase_since = now
        submitted = self.worker.submit(rgb, now, self.mission.search_phase)
        row = dict(message=message, tracks=tracks, search_result=result,
                   submitted=submitted, phase_before=phase,
                   selected_track_id=getattr(self.mission, 'selected_track_id', None))
        if ultrasonic_reading is not None:
            row['ultrasonic'] = ultrasonic_reading.to_dict()
            if ultrasonic_triggered:
                row['ultrasonic_capture_triggered'] = True
        if self.telemetry is not None:
            row['flight_telemetry'] = self.telemetry.observe(row, now)
        return row
