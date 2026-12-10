"""Full search in a low-priority child process, so the per-frame tracker never waits.

On the single-core Pi Zero, `nice 19` lets the kernel pause the search whenever
the tracker has a frame. The caller never blocks: submit() refuses while busy
and poll() returns a finished result or None. If the child dies, poll()
restarts it in the background.
"""

import multiprocessing as mp
from multiprocessing import shared_memory
import os
import sys
import time

import numpy as np

FRAME_SHAPE = (240, 320, 3)
DEFAULT_BALLOON_LIMIT = 4
MAX_CONTEXT_TRACKS = 8  # Bounds the pickled context and the ROI crops one tick can add.
_MAX_COORD = 1e5
_BALLOON_LABELS = ("green_balloon", "purple_balloon")
_GOAL_LABELS = tuple(f"{color}_{shape}" for color in ("orange", "yellow")
                     for shape in ("circle", "square", "triangle"))
_PHASE_LABELS = {"balloon": _BALLOON_LABELS, "capture": _BALLOON_LABELS, "goal": _GOAL_LABELS}


def validate_context(context, phase=None):
    """A primitive copy of a search context, or ValueError for anything malformed.

    Schema: {"mode": "full"|"confirm", "phase"?: str, "protect" (full) or "tracks"
    (confirm): at most MAX_CONTEXT_TRACKS rows {"label", "box", "id"?,
    "triangle_point_down"?}}. Labels must belong to the phase and boxes must be finite
    and ordered. A context `phase` must equal the submitted `phase`.
    """
    if not isinstance(context, dict):
        raise ValueError("Search context must be a dict")
    unknown = set(context) - {"mode", "phase", "tracks", "protect"}
    if unknown:
        raise ValueError(f"Unknown search context keys {sorted(map(str, unknown))}")
    mode = context.get("mode", "full")
    if mode not in ("full", "confirm"):
        raise ValueError(f"Unknown search mode {mode!r}")
    out = dict(mode=mode)
    if "phase" in context:
        if not isinstance(context["phase"], str) or (phase is not None and context["phase"] != phase):
            raise ValueError("Search context phase does not match the submitted phase")
        out["phase"] = context["phase"]
    key, other = ("tracks", "protect") if mode == "confirm" else ("protect", "tracks")
    if other in context:
        raise ValueError(f"{other!r} is not valid in {mode} mode")
    rows = context.get(key, ())
    if not isinstance(rows, (list, tuple)) or len(rows) > MAX_CONTEXT_TRACKS:
        raise ValueError(f"Search context {key!r} must be a list of at most {MAX_CONTEXT_TRACKS} tracks")
    allowed = _PHASE_LABELS.get(phase if phase is not None else out.get("phase"),
                                _BALLOON_LABELS + _GOAL_LABELS)
    out[key] = [_validate_track(row, allowed) for row in rows]
    return out


def _validate_track(row, labels):
    if not isinstance(row, dict) or set(row) - {"id", "label", "box", "triangle_point_down"}:
        raise ValueError("Context tracks are dicts of id, label, box and triangle_point_down")
    label = row.get("label")
    if not isinstance(label, str) or label not in labels:
        raise ValueError(f"Context track label {label!r} is not valid in this phase")
    box = row.get("box")
    if not isinstance(box, (list, tuple)) or len(box) != 4:
        raise ValueError("Context track box must have four numbers")
    if any(isinstance(v, bool) or not isinstance(v, (int, float, np.integer, np.floating)) for v in box):
        raise ValueError("Context track box must have four numbers")
    box = [float(v) for v in box]
    if (not all(np.isfinite(v) and abs(v) <= _MAX_COORD for v in box)
            or box[0] >= box[2] or box[1] >= box[3]):
        raise ValueError("Context track box must be finite and ordered")
    out = dict(label=label, box=box)
    if row.get("id") is not None:
        track_id = row["id"]
        if isinstance(track_id, bool) or not isinstance(track_id, (int, np.integer)) or not 0 <= track_id < 2**62:
            raise ValueError("Context track id must be a nonnegative integer")
        out["id"] = int(track_id)
    if "triangle_point_down" in row:
        if row["triangle_point_down"] not in (None, True, False):
            raise ValueError("triangle_point_down must be a bool or None")
        out["triangle_point_down"] = (None if row["triangle_point_down"] is None
                                      else bool(row["triangle_point_down"]))
    return out


def _serve(conn, shm_name, shape, factory, niceness):
    shm = shared_memory.SharedMemory(name=shm_name)
    frame = np.ndarray(shape, np.uint8, buffer=shm.buf)
    frame.flags.writeable = False
    try:
        search = factory()
        search(np.zeros(shape, np.uint8), "balloon")  # Load and warm up before reporting ready.
        if niceness:
            os.nice(niceness)
        conn.send(("ready",))
        while True:
            message = conn.recv()
            if message is None:
                break
            frame_time = phase = None
            # Everything about the request is checked inside the handler: a malformed
            # message is reported as an error and the worker keeps serving.
            try:
                # (frame_time, phase), or (frame_time, phase, context) from submit(context=...).
                if not isinstance(message, tuple) or len(message) not in (2, 3):
                    raise ValueError("Malformed search request")
                frame_time, phase = message[0], message[1]
                context = message[2] if len(message) > 2 else None
                if context is not None:
                    context = validate_context(context, phase)
                start = time.perf_counter()
                detections = search(frame, phase) if context is None else search(frame, phase, context)
                elapsed = (time.perf_counter() - start) * 1000
            except Exception as error:  # Report and keep serving; the tracker decides what to do.
                conn.send(("error", frame_time, phase, repr(error)))
                continue
            if context is None:
                conn.send(("result", frame_time, phase, detections, elapsed))
            else:
                conn.send(("result", frame_time, phase, detections, elapsed, context["mode"]))
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        del frame
        shm.close()


def default_start_method():
    """`forkserver` on Linux, `spawn` elsewhere; never a plain fork.

    poll() may restart the child from inside the running capture loop, after OpenCV,
    libcamera and HTTP threads exist. Forking that multithreaded process can copy a
    held lock into the child and deadlock it. The forkserver helper is a fresh,
    single-threaded process, so children forked from it are safe; macOS cannot fork
    safely once TensorFlow has started, so it spawns.
    """
    return "forkserver" if sys.platform.startswith("linux") else "spawn"


class SearchWorker:
    """`factory()` runs in the child and returns `search(rgb, phase) -> [detection, ...]`.

    The child never inherits the parent's memory, so `factory` must be picklable
    (ModelSearch is).
    """

    def __init__(self, factory, shape=FRAME_SHAPE, niceness=19, restart_delay=1.0, max_failed_starts=3,
                 start_method=None):
        self.factory, self.shape, self.niceness = factory, tuple(shape), niceness
        self.start_method = start_method or default_start_method()
        self.context = mp.get_context(self.start_method)
        if self.start_method == "forkserver":
            # Imported once in the helper, so each (re)started child skips the NumPy import.
            self.context.set_forkserver_preload(["dtr.search_worker"])
        self.shm = shared_memory.SharedMemory(create=True, size=int(np.prod(self.shape)))
        self.frame = np.ndarray(self.shape, np.uint8, buffer=self.shm.buf)
        self.state, self.process, self.conn = "stopped", None, None
        self.restarts, self.errors, self.last_error = 0, 0, None
        self.restart_delay, self.max_failed_starts = restart_delay, max_failed_starts
        self.failed_starts, self.died_at = 0, None

    def start(self):
        parent, child = self.context.Pipe()
        proc = self.context.Process(
            target=_serve, args=(child, self.shm.name, self.shape, self.factory, self.niceness),
            daemon=True)
        try:
            proc.start()
        except BaseException:
            child.close()
            parent.close()
            raise
        child.close()
        self.conn, self.process = parent, proc
        self.state = "starting"

    def wait_ready(self, timeout=60.0):
        """Block until the child has loaded its models. Call before flight, not in the loop."""
        end = time.monotonic() + timeout
        while self.state != "idle":
            if self.state == "failed":
                raise RuntimeError(f"Search worker failed to start: {self.last_error}")
            if time.monotonic() > end:
                raise TimeoutError("Search worker did not become ready")
            self.poll(wait=min(0.1, max(0.0, end - time.monotonic())))
        return self

    @property
    def ready(self):
        return self.state == "idle"

    def submit(self, rgb, frame_time, phase, context=None):
        """Hand the child a frame. Returns False (and does nothing) unless it is idle.

        `context` (optional picklable dict, e.g. from SparseSchedule.plan) is passed to
        the child's `search(rgb, phase, context)`; without it the child calls the
        two-argument `search(rgb, phase)` exactly as before.
        """
        if self.state != "idle":
            return False
        if rgb.shape != self.shape or rgb.dtype != np.uint8:
            raise ValueError("Frame does not match the worker's shared buffer")
        if (isinstance(frame_time, bool) or not isinstance(frame_time, (int, float, np.integer, np.floating))
                or not np.isfinite(frame_time) or not isinstance(phase, str)):
            raise ValueError("frame_time must be a finite number and phase a string")
        if context is not None:
            context = validate_context(context, phase)  # Bounded primitives only cross the pipe.
        self.frame[:] = rgb  # Safe: the child only reads the buffer while busy.
        try:
            self.conn.send((frame_time, phase) if context is None else (frame_time, phase, context))
        except (OSError, EOFError) as error:
            self._send_failed(error)  # Recoverable: poll() restarts the child after a delay.
            return False
        self.state = "busy"
        return True

    def _send_failed(self, error):
        self.errors += 1
        self.last_error = f"send failed: {error!r}"
        if self.process is not None and self.process.is_alive():
            self.process.terminate()
            self.process.join(1.0)
        self._died()

    def poll(self, wait=0.0):
        """A finished result dict, or None. Restarts a dead child after a short delay."""
        if self.state == "failed":
            return None
        if self.state == "dead":
            if time.monotonic() - self.died_at >= self.restart_delay:
                self.restarts += 1
                self.start()
            return None
        if self.process is None:
            return None
        try:
            ready = self.conn.poll(wait)
            message = self.conn.recv() if ready else None
        except (EOFError, OSError):
            message = None
        if message is None:
            if not self.process.is_alive():
                self._died()
            return None
        kind = message[0]
        if kind == "ready":
            self.state, self.failed_starts = "idle", 0
            return None
        self.state = "idle"
        if kind == "error":
            self.errors += 1
            self.last_error = message[3]
            return None
        _, frame_time, phase, detections, search_ms = message[:5]
        result = dict(frame_time=frame_time, phase=phase, detections=detections, search_ms=search_ms)
        if len(message) > 5:
            result["search_mode"] = message[5]
        return result

    def _died(self):
        self.process.join(0.1)
        self.conn.close()
        if self.state == "starting":
            self.failed_starts += 1
            self.last_error = f"child exited with code {self.process.exitcode} before ready"
        self.process, self.died_at = None, time.monotonic()
        # A child that cannot even load is not retried forever.
        self.state = "failed" if self.failed_starts >= self.max_failed_starts else "dead"

    def close(self):
        if self.process is not None:
            if self.process.pid is not None:
                try:
                    if self.conn is not None:
                        self.conn.send(None)
                except (BrokenPipeError, OSError):
                    pass
                self.process.join(2)
                if self.process.is_alive():
                    self.process.terminate()
                    self.process.join(2)
            if self.conn is not None:
                self.conn.close()
                self.conn = None
            self.process = None
        self.state = "stopped"
        if self.shm is not None:
            del self.frame
            self.shm.close()
            self.shm.unlink()
            self.shm = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class ModelSearch:
    """Picklable factory for the real models; loads them inside the child process.

    Defaults reproduce the deployed search exactly. Opt-in knobs (see SearchCore):
    `goal_max_crops` (goal crop budget; the wave-1 ablation favours 6),
    `solid_triangle_max_side` (orient small solid triangles; wave 1 favours 32),
    `provisional_threshold` (also emit sub-threshold detections flagged
    `provisional=True`, for a ColorTracker with `provisional_hits` set) and
    `confirm_fallback` (in ROI confirmation ticks, classify the tracked box itself when
    no local proposal matches it). The returned search also accepts the optional
    SparseSchedule context: ROI confirmation ticks and protected full-scan slots.
    """

    def __init__(self, balloon_model, goal_model, balloon_limit=DEFAULT_BALLOON_LIMIT,
                 num_threads=None, cv_threads=None, goal_max_crops=None,
                 solid_triangle_max_side=None, provisional_threshold=None, confirm_fallback=True):
        self.balloon_model, self.goal_model = str(balloon_model), str(goal_model)
        self.balloon_limit = balloon_limit
        self.num_threads, self.cv_threads = num_threads, cv_threads
        self.goal_max_crops = goal_max_crops
        self.solid_triangle_max_side = solid_triangle_max_side
        self.provisional_threshold = provisional_threshold
        self.confirm_fallback = confirm_fallback

    def __call__(self):
        from .runtime import Predictor

        if self.cv_threads is not None:
            import cv2
            cv2.setNumThreads(self.cv_threads)
        balloons = Predictor(self.balloon_model, allow_unvalidated=True, num_threads=self.num_threads)
        goals = Predictor(self.goal_model, allow_unvalidated=True, num_threads=self.num_threads)
        # Warm up both TFLite interpreters directly; an all-black full frame yields 0 proposals.
        for model in (balloons, goals):
            predict = getattr(model, "predict", None)
            meta = getattr(model, "metadata", None)
            if callable(predict) and isinstance(meta, dict) and "size" in meta:
                size = int(meta["size"])
                predict(np.zeros((size, size, 3), np.uint8))
        return SearchCore(balloons, goals, self.balloon_limit, goal_max_crops=self.goal_max_crops,
                          solid_triangle_max_side=self.solid_triangle_max_side,
                          provisional_threshold=self.provisional_threshold,
                          confirm_fallback=self.confirm_fallback)


def _slim_goal(d):
    detection = dict(label=d["label"], box=list(map(float, d["box"])), score=d["score"])
    if "triangle_point_down" in d:
        detection["triangle_point_down"] = d["triangle_point_down"]
    return detection


def _slim_balloon(d):
    return dict(label=d["label"], box=[float(v) for v in d["box"]], score=float(d["score"]))


def _covers(box, target):
    """A proposal box that already gives `target` a crop of its own."""
    from .tracking import iou

    overlap = iou(box, target)
    tx, ty = (target[0] + target[2]) / 2, (target[1] + target[3]) / 2
    return overlap >= 0.3 or (overlap >= 0.1 and box[0] <= tx <= box[2] and box[1] <= ty <= box[3])


class SearchCore:
    """`search(rgb, phase, context=None)` over two loaded predictors.

    With no context and no provisional threshold this is the deployed search
    (find_goals / observe: all shapes, both goal colours). Context modes:
    - {"mode": "confirm", "tracks": [{id?, label, box, triangle_point_down?}, ...]}:
      no full-frame colour search; each tracked box gets a padded local ROI, the best
      local proposal of the track's own colour (and, for goals, shape) there and one
      crop. With `confirm_fallback`, a track with no such proposal gets one crop around
      its own box instead; that row is flagged `geometry_measured=False` because the
      frame did not measure its box. Detections carry `source` "roi_confirm" or
      "roi_fallback".
    - {"mode": "full", "protect": [track, ...]}: the normal full search plus, for each
      protected track no identity-compatible proposal covers, one local crop (`source`
      "protected") so clutter elsewhere cannot push a locked target out of the crop
      budget.
    Confirmation and protected rows carry the originating `track_id` (when the context
    gave one) and only keep a classification whose label equals the track's label, so
    ColorTracker.merge() binds them to that track instead of discovering new ones.
    Contexts are checked with validate_context(). `last_stats` records the mode and
    crop count of the latest call.
    """

    def __init__(self, balloons, goals, balloon_limit=DEFAULT_BALLOON_LIMIT, goal_max_crops=None,
                 solid_triangle_max_side=None, provisional_threshold=None, confirm_fallback=True,
                 roi_scale=2.5, min_roi=32):
        from .goal_square import DEFAULT_MAX_CROPS

        self.balloons, self.goals, self.balloon_limit = balloons, goals, balloon_limit
        self.goal_max_crops = DEFAULT_MAX_CROPS if goal_max_crops is None else goal_max_crops
        if (not isinstance(self.goal_max_crops, int) or isinstance(self.goal_max_crops, bool)
                or self.goal_max_crops < 0):
            raise ValueError("goal_max_crops must be a nonnegative integer")
        if solid_triangle_max_side is not None and not (
                np.isfinite(solid_triangle_max_side) and solid_triangle_max_side > 0):
            raise ValueError("solid_triangle_max_side must be a positive pixel size")
        if not (np.isfinite(roi_scale) and 1 <= roi_scale <= 8 and 4 <= min_roi <= 320):
            raise ValueError("Invalid ROI scale")
        self.solid_triangle_max_side = solid_triangle_max_side
        self.provisional_threshold = provisional_threshold
        self.confirm_fallback = confirm_fallback
        self.roi_scale, self.min_roi = roi_scale, min_roi
        self.last_stats = {}

    def __call__(self, rgb, phase, context=None):
        if context is None and self.provisional_threshold is None:
            return self._deployed(rgb, phase)
        context = validate_context({} if context is None else context, phase)
        if context["mode"] == "confirm":
            return self._confirm(rgb, phase, context["tracks"])
        return self._full(rgb, phase, context["protect"])

    def _deployed(self, rgb, phase):
        """The production path, unchanged apart from the opt-in goal knobs."""
        from .goal_square import find_goals
        from .vision import GREEN_PURPLE_PROFILE, observe

        if phase == "goal":
            found = find_goals(rgb, self.goals, max_crops=self.goal_max_crops,
                               solid_triangle_max_side=self.solid_triangle_max_side)
            self.last_stats = dict(mode="full", neural_calls=found["neural_calls"], protected=0)
            return [_slim_goal(d) for d in found["detections"]]  # Ours and the opponent's.
        found = observe(rgb, self.balloons, limit=self.balloon_limit, profile=GREEN_PURPLE_PROFILE)
        self.last_stats = dict(mode="full", neural_calls=len(found["observations"]), protected=0)
        return [_slim_balloon(d) for d in found["observations"] if d["accepted"] and not d["suppressed"]]

    def _roi(self, box, shape):
        height, width = shape[:2]
        x1, y1, x2, y2 = box
        half = max(self.min_roi, self.roi_scale * max(x2 - x1, y2 - y1, 1.0)) / 2
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        return (max(0, int(cx - half)), max(0, int(cy - half)),
                min(width, int(np.ceil(cx + half))), min(height, int(np.ceil(cy + half))))

    @staticmethod
    def _compatible(phase, label):
        """Predicate: a proposal that could be the same object as a `label` track."""
        if phase == "goal":
            color, _, shape = label.partition("_")
            return lambda c: c.get("color") == color and shape in c.get("shapes", ())
        group = _BALLOON_LABELS.index(label) if label in _BALLOON_LABELS else -1
        return lambda c: c.get("color_group") == group

    def _local_candidates(self, rgb, phase, track):
        """At most one crop for `track`: the best local proposal of the track's identity,
        else (opt-in) an unmeasured crop around the tracked box itself."""
        from .detail_vision import balloon_proposals_scaled, goal_candidates_scaled
        from .goal_square import GOAL_COLORS, SHAPES
        from .tracking import iou

        label, box = track["label"], [float(v) for v in track["box"]]
        identity = dict(track_label=label)
        if track.get("id") is not None:
            identity["track_id"] = track["id"]
        roi = self._roi(box, rgb.shape)
        if roi[2] - roi[0] < 4 or roi[3] - roi[1] < 4:
            return []
        height, width = rgb.shape[:2]
        compatible = self._compatible(phase, label)
        if phase == "goal":
            color, _, shape = label.partition("_")
            if color not in GOAL_COLORS or shape not in SHAPES:
                return []
            # Confirm the track's own shape only; full scans revise shapes.
            local = [dict(c, shapes=(shape,)) for c in goal_candidates_scaled(rgb, 1.0, (color,), region=roi)
                     if compatible(c)]
        else:
            if label not in _BALLOON_LABELS:
                return []
            local = [c for c in balloon_proposals_scaled(rgb, 1.0, 4, region=roi) if compatible(c)]
        tx, ty = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
        size = max(box[2] - box[0], box[3] - box[1], 1.0)
        best = None
        for candidate in local:
            c = candidate["box"]
            overlap = iou(c, box)
            distance = float(np.hypot((c[0] + c[2]) / 2 - tx, (c[1] + c[3]) / 2 - ty))
            if overlap < 0.1 and distance > size:
                continue
            if best is None or (overlap, -distance) > best[0]:
                best = ((overlap, -distance), candidate)
        if best is not None:
            return [dict(best[1], source="roi_confirm", **identity)]
        if not self.confirm_fallback:
            return []
        x1, y1 = max(0, int(round(box[0]))), max(0, int(round(box[1])))
        x2, y2 = min(width, int(round(box[2]))), min(height, int(round(box[3])))
        w, h = x2 - x1, y2 - y1
        if min(w, h) < 4:
            return []
        pad = int(max(w, h) * 0.12)
        crop_box = [max(0, x1 - pad), max(0, y1 - pad), min(width, x2 + pad), min(height, y2 + pad)]
        if phase == "goal":
            # The track's last full-search orientation; unknown means the upright view.
            return [dict(box=[x1, y1, x2, y2], crop_box=crop_box, color=color, shape=shape,
                         shapes=(shape,), corners=[], hollow=0.0, area=float(w * h),
                         range_proxy=0.0, point_down=track.get("triangle_point_down"),
                         source="roi_fallback", geometry_measured=False, **identity)]
        return [dict(box=[x1, y1, x2, y2], crop_box=crop_box, area=float(w * h),
                     color_group=_BALLOON_LABELS.index(label), proposal_score=0.0,
                     source="roi_fallback", geometry_measured=False, **identity)]

    def _classify(self, rgb, phase, candidates):
        from .detail_vision import classify_balloon_candidates, classify_goal_candidates

        if phase == "goal":
            strong, weak = classify_goal_candidates(
                rgb, self.goals, candidates, solid_triangle_max_side=self.solid_triangle_max_side,
                provisional_threshold=self.provisional_threshold)
            slim = _slim_goal
        else:
            strong, weak = classify_balloon_candidates(rgb, self.balloons, candidates,
                                                       self.provisional_threshold)
            slim = _slim_balloon
        out = []
        for detection, provisional in [(d, False) for d in strong] + [(d, True) for d in weak]:
            if "track_label" in detection and detection["label"] != detection["track_label"]:
                continue  # Confirmation must re-identify the originating track, nothing else.
            row = slim(detection)
            if provisional:
                row["provisional"] = True
            for key in ("source", "track_id", "geometry_measured"):
                if key in detection:
                    row[key] = detection[key]
            out.append(row)
        return out

    def _confirm(self, rgb, phase, tracks):
        candidates = []
        for track in tracks:
            candidates += self._local_candidates(rgb, phase, track)
        self.last_stats = dict(mode="confirm", neural_calls=len(candidates), protected=0)
        return self._classify(rgb, phase, candidates)

    def _full(self, rgb, phase, protect):
        from .goal_square import goal_candidates
        from .vision import GREEN_PURPLE_PROFILE, proposals

        if phase == "goal":
            candidates = goal_candidates(rgb)[:self.goal_max_crops]
        else:
            candidates = proposals(rgb, "balloon", self.balloon_limit, profile=GREEN_PURPLE_PROFILE)
        protected = 0
        for track in protect:
            compatible = self._compatible(phase, track["label"])
            if any(_covers(c["box"], track["box"]) for c in candidates if compatible(c)):
                continue
            extra = [dict(c, source="protected") for c in self._local_candidates(rgb, phase, track)]
            candidates = candidates + extra
            protected += len(extra)
        self.last_stats = dict(mode="full", neural_calls=len(candidates), protected=protected)
        return self._classify(rgb, phase, candidates)


class SparseSchedule:
    """Dual-cadence search planner for FlightPipeline (opt-in).

    While Mission acts on a live target (cmd in `confirm_commands`, e.g. TRACK or
    FAN_ON), ticks between full-frame discovery scans only re-confirm the active
    track(s) in local ROIs: a few crops instead of a full colour search. The next full
    scan is due `full_interval_s` after the previous one *returned* (or was submitted,
    if its result has not been seen), so the cadence holds even when a full scan takes
    longer than the interval; new targets and opponent hoops (AVOID) keep being found,
    and each full scan protects the selected track with its own crop slot. Without an
    active target every tick is a full scan.
    """

    def __init__(self, full_interval_s=0.3, max_confirm_tracks=2,
                 confirm_commands=("TRACK", "FAN_ON", "ENTER"), protect=True):
        if not full_interval_s > 0 or not 1 <= max_confirm_tracks <= MAX_CONTEXT_TRACKS:
            raise ValueError("Invalid sparse schedule")
        self.full_interval_s, self.max_confirm_tracks = full_interval_s, max_confirm_tracks
        self.confirm_commands, self.protect = tuple(confirm_commands), protect
        self.last_full = float("-inf")

    def reset(self):
        self.last_full = float("-inf")

    @staticmethod
    def _describe(track):
        row = dict(id=track.id, label=track.label, box=[float(v) for v in track.box])
        if getattr(track, "triangle_point_down", None) is not None:
            row["triangle_point_down"] = track.triangle_point_down
        return row

    @staticmethod
    def _sendable(track, phase):
        try:
            _validate_track(SparseSchedule._describe(track), _PHASE_LABELS.get(phase, _BALLOON_LABELS + _GOAL_LABELS))
        except ValueError:
            return False
        return True

    def plan(self, now, phase, cmd, selected_track_id, tracks, labels=None):
        """The context dict for this tick's submit(); always passes validate_context()."""
        live = [t for t in tracks if t.misses == 0 and (labels is None or t.label in labels)
                and self._sendable(t, phase)]
        selected = next((t for t in live if t.id == selected_track_id), None)
        if (selected is not None and cmd in self.confirm_commands
                and now - self.last_full < self.full_interval_s):
            ordered = [selected] + [t for t in live if t.id != selected.id]
            return dict(mode="confirm", phase=phase,
                        tracks=[self._describe(t) for t in ordered[:self.max_confirm_tracks]])
        protect = [self._describe(selected)] if self.protect and selected is not None else []
        return dict(mode="full", phase=phase, protect=protect)

    def committed(self, context, now):
        """Record a submitted context; call only when submit() returned True."""
        if context.get("mode") == "full":
            self.last_full = now

    def observed(self, result, now):
        """Record a worker result the caller accepted for the current phase and
        configuration; a full scan's interval restarts on its return. Never pass a
        stale result: it would undo a reset()."""
        if result is not None and result.get("search_mode") == "full":
            self.last_full = max(self.last_full, now)
