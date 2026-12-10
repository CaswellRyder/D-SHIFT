"""The frame step shared by the flight runner and the lab recorder.

No camera, encoding, storage, HTTP, or actuator transport belongs in this step.
"""

from .flight import PHASE_LABELS, Mission


class FlightPipeline:
    """`adaptive_schedule` (opt-in, default off) is True for a default SparseSchedule
    or a SparseSchedule instance: the pipeline then passes each submit() a context
    (ROI confirmation tick or full scan with a protected slot). Off, submit() gets the
    original three arguments, so existing workers and results are unchanged.

    Every configure(), explicit mission event and mission phase transition starts a
    new `generation`. Each submission records the generation it was made in, and a
    result submitted under an older generation is dropped before tracker fusion and
    schedule bookkeeping, even when its phase and timestamp look current.
    """

    MAX_INFLIGHT = 8  # Submission records kept; the worker runs one job at a time.

    def __init__(self, worker, tracker, mission, telemetry=None, ultrasonic=None, capture_gate=None,
                 adaptive_schedule=False):
        self.worker, self.tracker, self.mission = worker, tracker, mission
        if adaptive_schedule is True:
            from .search_worker import SparseSchedule
            adaptive_schedule = SparseSchedule()
        self.schedule = adaptive_schedule or None
        self.telemetry = telemetry
        self.ultrasonic = ultrasonic
        self.capture_gate = capture_gate
        self._last_ultrasonic_samples = 0
        self.phase_since = float('-inf')
        self.generation = 0
        self._submitted = {}  # frame_time -> generation of that submission.

    def _new_generation(self, now):
        self.generation += 1
        self.phase_since = now
        if self.schedule is not None:
            self.schedule.reset()

    def _accepts(self, result, now):
        """A polled result that belongs to the current phase and configuration."""
        if result is None:
            return False
        generation = self._submitted.pop(result['frame_time'], None)
        if generation is not None and generation != self.generation:
            return False  # Submitted before a reset; never let it undo the reset.
        return (result['phase'] == self.mission.search_phase
                and self.phase_since <= result['frame_time'] <= now)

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
        self._new_generation(now)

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
        self._new_generation(now)

    def step(self, rgb, now, on_message=None):
        self.tracker.update(rgb, now)
        result = self.worker.poll()
        if self._accepts(result, now):
            if self.schedule is not None:
                self.schedule.observed(result, now)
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
            self._new_generation(now)  # A new phase starts with a full discovery scan.
        context = None
        if self.schedule is None:
            submitted = self.worker.submit(rgb, now, self.mission.search_phase)
        else:
            context = self.schedule.plan(
                now, self.mission.search_phase, message.get('cmd'),
                getattr(self.mission, 'selected_track_id', None), self.tracker.tracks,
                labels=PHASE_LABELS.get(self.mission.phase))
            submitted = self.worker.submit(rgb, now, self.mission.search_phase, context=context)
            if submitted:
                self.schedule.committed(context, now)
        if submitted:
            self._submitted[now] = self.generation
            while len(self._submitted) > self.MAX_INFLIGHT:
                self._submitted.pop(next(iter(self._submitted)))
        row = dict(message=message, tracks=tracks, search_result=result,
                   submitted=submitted, phase_before=phase,
                   selected_track_id=getattr(self.mission, 'selected_track_id', None))
        if context is not None:
            row['search_context_mode'] = context['mode'] if submitted else None
        if ultrasonic_reading is not None:
            row['ultrasonic'] = ultrasonic_reading.to_dict()
            if ultrasonic_triggered:
                row['ultrasonic_capture_triggered'] = True
        if self.telemetry is not None:
            row['flight_telemetry'] = self.telemetry.observe(row, now)
        return row
