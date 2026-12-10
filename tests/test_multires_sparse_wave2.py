"""Wave 2: sparse dual-cadence search, provisional hysteresis, multi-resolution helpers."""

import time

import cv2
import numpy as np
import pytest

from dtr import detail_vision as dv
from dtr.flight import ColorTracker, Mission, Track
from dtr.flight_pipeline import FlightPipeline
from dtr.goal_square import find_goals, goal_candidates
from dtr.search_worker import MAX_CONTEXT_TRACKS, SearchCore, SearchWorker, SparseSchedule, validate_context
from dtr.vision import GREEN_PURPLE_PROFILE, observe, proposals

GOAL_CLASSES = ["background", "orange_circle", "orange_square", "orange_triangle",
                "yellow_circle", "yellow_square", "yellow_triangle"]


class GoalPredictor:
    """Scores one goal class; counts crops so tests can see the crop budget."""

    metadata = {"task": "goal", "classes": GOAL_CLASSES, "threshold": 0.8}

    def __init__(self, label="yellow_square", score=0.95, min_side=0):
        self.label, self.score, self.min_side = label, score, min_side
        self.crops = []

    def predict(self, crop):
        assert crop.size > 0
        self.crops.append(crop.shape)
        scores = [0.0] * 7
        if min(crop.shape[:2]) >= self.min_side:
            scores[GOAL_CLASSES.index(self.label)] = self.score
            scores[0] = 1 - self.score
        else:
            scores[0] = 1.0
        return {"scores": scores}


class BalloonPredictor:
    metadata = {"task": "balloon", "classes": ["background", "green_balloon", "purple_balloon"],
                "threshold": 0.8}

    def __init__(self, score=0.95, min_side=0, label="green_balloon"):
        self.score, self.min_side, self.label = score, min_side, label
        self.crops = []

    def predict(self, crop):
        self.crops.append(crop.shape)
        ok = min(crop.shape[:2]) >= self.min_side
        score = self.score if ok else 0.0
        label = self.label if ok and score > 0.5 else "background"
        return {"label": label, "score": score if ok else 1.0,
                "scores": [1 - score, score, 0.0] if ok else [1.0, 0.0, 0.0],
                "accepted": bool(ok and score >= 0.8)}


def hsv_rgb(hue, sat=220, val=230):
    return tuple(int(v) for v in cv2.cvtColor(np.uint8([[[hue, sat, val]]]), cv2.COLOR_HSV2RGB)[0, 0])


YELLOW, ORANGE, GREEN = hsv_rgb(30), hsv_rgb(6), hsv_rgb(60)


def frame(size=(320, 240)):
    return np.full((size[1], size[0], 3), 128, np.uint8)


def square(rgb, x, y, side, color=YELLOW, thick=None):
    thick = thick or max(2, side // 10)
    cv2.rectangle(rgb, (x, y), (x + side, y + side), color, thick)
    return rgb


def disc(rgb, cx, cy, r, color=GREEN):
    cv2.circle(rgb, (cx, cy), r, color, -1)
    return rgb


# ----------------------------------------------------------------- SearchWorker context


def context_factory():
    def search(rgb, phase, context=None):
        return [dict(label="green_balloon", box=[0, 0, 1, 1], score=1.0,
                     mode=None if context is None else context["mode"])]
    return search


def wait_result(worker, timeout=10.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        result = worker.poll(wait=0.05)
        if result is not None:
            return result
    raise TimeoutError


def test_worker_passes_context_and_keeps_two_argument_calls():
    with SearchWorker(context_factory, niceness=0) as worker:
        worker.start()
        worker.wait_ready(20)
        assert worker.submit(frame(), 1.0, "balloon")
        plain = wait_result(worker)
        assert plain["detections"][0]["mode"] is None and "search_mode" not in plain
        assert worker.submit(frame(), 2.0, "balloon", context=dict(mode="confirm", tracks=[]))
        tagged = wait_result(worker)
        assert tagged["detections"][0]["mode"] == "confirm" and tagged["search_mode"] == "confirm"
        assert tagged["frame_time"] == 2.0


# -------------------------------------------------------------------------- SearchCore


def goal_scene():
    rgb = frame()
    square(rgb, 40, 60, 60)  # Near (large) hoop: first in range order.
    square(rgb, 200, 80, 30)  # Far hoop: the locked target in these tests.
    return rgb


def test_default_core_is_the_deployed_search():
    rgb = goal_scene()
    goals, balloons = GoalPredictor(), BalloonPredictor()
    core = SearchCore(balloons, goals)
    expected = [dict(label=d["label"], box=list(map(float, d["box"])), score=d["score"])
                for d in find_goals(rgb, GoalPredictor())["detections"]]
    assert core(rgb, "goal") == expected
    assert core.last_stats["mode"] == "full"
    scene = disc(frame(), 100, 100, 12)
    found = observe(scene, BalloonPredictor(), limit=4, profile=GREEN_PURPLE_PROFILE)["observations"]
    assert core(scene, "balloon") == [
        dict(label=d["label"], box=[float(v) for v in d["box"]], score=float(d["score"]))
        for d in found if d["accepted"] and not d["suppressed"]]


def test_goal_knobs_reach_find_goals():
    rgb = frame()
    for i in range(6):
        square(rgb, 10 + 50 * i, 100, 30 + 2 * i)
    small, large = GoalPredictor(), GoalPredictor()
    assert len(SearchCore(None, small)(rgb, "goal")) == 4 and len(small.crops) == 4
    assert len(SearchCore(None, large, goal_max_crops=6)(rgb, "goal")) == 6 and len(large.crops) == 6
    with pytest.raises(ValueError):
        SearchCore(None, large, goal_max_crops=-1)


def test_confirm_tick_crops_only_the_tracked_roi():
    rgb = goal_scene()
    goals = GoalPredictor()
    core = SearchCore(None, goals)
    found = core(rgb, "goal", dict(mode="confirm", tracks=[dict(label="yellow_square", box=[201, 81, 230, 110])]))
    assert len(goals.crops) == 1 and core.last_stats == dict(mode="confirm", neural_calls=1, protected=0)
    (det,) = found
    assert det["label"] == "yellow_square" and det["source"] == "roi_confirm"
    assert abs(det["box"][0] - 200) <= 2 and abs(det["box"][2] - 231) <= 2


def test_confirm_fallback_classifies_the_tracked_box():
    rgb = frame()
    cv2.rectangle(rgb, (150, 100), (170, 140), YELLOW, -1)  # Solid bar: no hoop proposal.
    track = dict(label="yellow_square", box=[150, 100, 171, 141])
    goals = GoalPredictor()
    (det,) = SearchCore(None, goals)(rgb, "goal", dict(mode="confirm", tracks=[track]))
    assert det["source"] == "roi_fallback" and det["box"] == [150.0, 100.0, 171.0, 141.0]
    assert det["geometry_measured"] is False and "track_id" not in det  # No id was given.
    assert SearchCore(None, GoalPredictor(), confirm_fallback=False)(
        rgb, "goal", dict(mode="confirm", tracks=[track])) == []


def hoop_tracker(box=(150.0, 100.0, 171.0, 121.0)):
    """A tracker holding one yellow_square track whose full search measured `box`."""
    tracker = ColorTracker()
    tracker.merge([dict(label="yellow_square", box=list(box), score=0.95)], 0.0, 0.0)
    (track,) = tracker.tracks
    return tracker, track


def test_fallback_never_fabricates_geometry_on_an_empty_frame():
    # A classifier that says "yes" to anything, on a frame with no yellow at all.
    empty = frame()
    tracker, track = hoop_tracker()
    tracker.update(empty, 0.05)
    context = dict(mode="confirm", phase="goal", tracks=[SparseSchedule._describe(track)])
    rows = SearchCore(None, GoalPredictor())(empty, "goal", context)
    (row,) = rows
    assert row["source"] == "roi_fallback" and row["geometry_measured"] is False
    assert row["track_id"] == track.id and row["box"] == track.box
    before = (list(track.box), track.confirmed_wh, track.confirmed, len(tracker.tracks))
    tracker.merge(rows, 0.05, 0.1)
    # The track lost its colour blob: no refresh, no new measured box, no new track.
    assert (list(track.box), track.confirmed_wh, track.confirmed, len(tracker.tracks)) == before
    shifted = [dict(row, box=[100.0, 100.0, 140.0, 140.0])]  # Even a different claimed box.
    tracker.merge(shifted, 0.05, 0.1)
    assert (track.confirmed_wh, len(tracker.tracks)) == (before[1], 1)
    orphan = [dict(row, track_id=None)]
    tracker.merge(orphan, 0.05, 0.1)
    assert len(tracker.tracks) == 1


def test_fallback_only_refreshes_the_confirmation_of_a_live_track():
    rgb = square(frame(), 150, 100, 21)  # The hoop the tracker is following.
    tracker, track = hoop_tracker()
    tracker.update(rgb, 0.05)
    assert track.misses == 0
    box, measured = list(track.box), track.confirmed_wh
    fallback = dict(label="yellow_square", box=[150.0, 100.0, 200.0, 150.0], score=0.9,
                    source="roi_fallback", geometry_measured=False, track_id=track.id)
    tracker.merge([fallback], 0.05, 0.1)
    assert track.confirmed == 0.05 and track.box == box and track.confirmed_wh == measured
    assert len(tracker.tracks) == 1
    other = dict(fallback, label="orange_square")  # A different identity never refreshes.
    tracker.update(rgb, 0.15)
    tracker.merge([other], 0.15, 0.2)
    assert track.confirmed == 0.05


def test_bound_rows_confirm_only_their_own_track():
    tracker, track = hoop_tracker()
    measured = dict(label="yellow_square", box=[151.0, 101.0, 172.0, 122.0], score=0.9,
                    source="roi_confirm", track_id=track.id)
    tracker.merge([measured], 0.1, 0.1)
    assert track.confirmed == 0.1 and track.confirmed_wh == (21.0, 21.0)
    stray = dict(measured, box=[10.0, 10.0, 31.0, 31.0])  # Far from its track: dropped.
    gone = dict(measured, track_id=999)  # Its track no longer exists: dropped.
    tracker.merge([stray, gone], 0.2, 0.2)
    assert len(tracker.tracks) == 1 and track.confirmed == 0.1


def test_full_scan_protects_a_starved_track():
    rgb = goal_scene()
    target = dict(label="yellow_square", box=[200, 80, 231, 111])
    starved = SearchCore(None, GoalPredictor(), goal_max_crops=1)
    plain = starved(rgb, "goal", dict(mode="full"))
    assert len(plain) == 1 and plain[0]["box"][0] < 100  # Clutter (the near hoop) wins.
    protected = starved(rgb, "goal", dict(mode="full", protect=[target]))
    assert starved.last_stats["protected"] == 1
    assert {d.get("source") for d in protected} == {None, "protected"}
    covered = SearchCore(None, GoalPredictor(), goal_max_crops=4)
    covered(rgb, "goal", dict(mode="full", protect=[target]))
    assert covered.last_stats["protected"] == 0  # Already has a crop of its own.


def test_provisional_detections_are_flagged_and_strong_ones_unchanged():
    rgb = goal_scene()
    weak = SearchCore(None, GoalPredictor(score=0.7), provisional_threshold=0.55)(rgb, "goal")
    assert weak and all(d["provisional"] for d in weak)
    assert SearchCore(None, GoalPredictor(score=0.7))(rgb, "goal") == []
    strong = SearchCore(None, GoalPredictor(), provisional_threshold=0.55)(rgb, "goal")
    assert strong == SearchCore(None, GoalPredictor())(rgb, "goal")
    with pytest.raises(ValueError):
        SearchCore(None, GoalPredictor(), provisional_threshold=0.9)(rgb, "goal")


def test_balloon_confirm_and_unknown_mode():
    rgb = disc(frame(), 100, 100, 10)
    core = SearchCore(BalloonPredictor(), None)
    (det,) = core(rgb, "balloon", dict(mode="confirm", tracks=[dict(id=3, label="green_balloon", box=[91, 91, 110, 110])]))
    assert det["label"] == "green_balloon" and det["source"] == "roi_confirm" and det["track_id"] == 3
    with pytest.raises(ValueError, match="mode"):
        core(rgb, "balloon", dict(mode="bogus"))
    with pytest.raises(ValueError):
        core(rgb, "balloon", [])  # Not silently the default context.


PURPLE = hsv_rgb(130)


def test_confirmation_is_identity_aware():
    rgb = disc(frame(), 100, 100, 10, PURPLE)  # Only a purple balloon where green was tracked.
    green = dict(id=4, label="green_balloon", box=[91, 91, 110, 110])
    strict = SearchCore(BalloonPredictor(label="purple_balloon"), None, confirm_fallback=False)
    assert strict(rgb, "balloon", dict(mode="confirm", tracks=[green])) == []
    # The fallback crop's classifier says purple: not the green track, so nothing is returned.
    assert SearchCore(BalloonPredictor(label="purple_balloon"), None)(
        rgb, "balloon", dict(mode="confirm", tracks=[green])) == []
    # A coincident purple proposal does not count as the green track's protected slot.
    core = SearchCore(BalloonPredictor(), None)
    core(rgb, "balloon", dict(mode="full", protect=[green]))
    assert core.last_stats["protected"] == 1
    # Goals: a same-colour square does not cover a protected yellow_triangle.
    hoop = square(frame(), 200, 80, 30)
    triangle = dict(id=5, label="yellow_triangle", box=[200, 80, 231, 111])
    goal_core = SearchCore(None, GoalPredictor(), goal_max_crops=4)
    goal_core(hoop, "goal", dict(mode="full", protect=[triangle]))
    assert goal_core.last_stats["protected"] == 1
    goal_core(hoop, "goal", dict(mode="full", protect=[dict(triangle, label="yellow_square")]))
    assert goal_core.last_stats["protected"] == 0


def test_contextual_balloon_paths_refuse_red_blue_models():
    class RedBlue(BalloonPredictor):
        metadata = {"task": "balloon", "classes": ["background", "red_balloon", "blue_balloon"],
                    "threshold": 0.8}

    rgb = disc(frame(), 100, 100, 10)
    track = dict(label="green_balloon", box=[91, 91, 110, 110])
    with pytest.raises(ValueError, match="(?i)red/blue|green/purple"):
        SearchCore(RedBlue(), None)(rgb, "balloon", dict(mode="confirm", tracks=[track]))
    with pytest.raises(ValueError, match="(?i)red/blue|green/purple"):
        SearchCore(RedBlue(), None, provisional_threshold=0.6)(rgb, "balloon")
    with pytest.raises(ValueError, match="(?i)red/blue|green/purple"):
        dv.search_scaled(rgb, "balloon", RedBlue())


@pytest.mark.parametrize("context", [
    [], "full", dict(mode="full", extra=1), dict(mode="confirm", protect=[]),
    dict(mode="full", phase="goal"), dict(mode="confirm", tracks="x"),
    dict(mode="confirm", tracks=[dict(label="green_balloon", box=[0, 0, 1, 1])] * (MAX_CONTEXT_TRACKS + 1)),
    dict(mode="confirm", tracks=[dict(label="yellow_square", box=[0, 0, 1, 1])]),  # Wrong phase.
    dict(mode="confirm", tracks=[dict(label="green_balloon", box=[0, 0, float("nan"), 1])]),
    dict(mode="confirm", tracks=[dict(label="green_balloon", box=[5, 0, 1, 1])]),
    dict(mode="confirm", tracks=[dict(label="green_balloon", box=[0, 0, 1])]),
    dict(mode="confirm", tracks=[dict(label="green_balloon", box=[0, 0, 1, 1], id=True)]),
    dict(mode="confirm", tracks=[dict(label="green_balloon", box=[0, 0, 1, 1], extra=2)]),
    dict(mode="confirm", tracks=[["green_balloon", [0, 0, 1, 1]]]),
])
def test_malformed_contexts_are_rejected(context):
    with pytest.raises(ValueError):
        validate_context(context, "balloon")


def test_validated_context_is_a_primitive_copy():
    tracks = [dict(id=np.int64(2), label="green_balloon", box=np.array([1, 2, 3, 4], np.int32).tolist())]
    out = validate_context(dict(mode="confirm", phase="balloon", tracks=tracks), "balloon")
    assert out == dict(mode="confirm", phase="balloon",
                       tracks=[dict(id=2, label="green_balloon", box=[1.0, 2.0, 3.0, 4.0])])
    assert type(out["tracks"][0]["id"]) is int


def test_malformed_requests_never_kill_the_worker():
    with SearchWorker(context_factory, niceness=0) as worker:
        worker.start()
        worker.wait_ready(20)
        with pytest.raises(ValueError):
            worker.submit(frame(), 1.0, "balloon", context=[])  # Refused before the pipe.
        assert worker.ready
        worker.conn.send((1.0, "balloon", []))  # Bypass the parent check.
        worker.state = "busy"
        assert wait_until_idle(worker) and worker.errors == 1
        worker.conn.send(("not", "a", "request", "tuple"))
        worker.state = "busy"
        assert wait_until_idle(worker) and worker.errors == 2
        assert worker.submit(frame(), 2.0, "balloon", context=dict(mode="full"))
        assert wait_result(worker)["search_mode"] == "full"


def wait_until_idle(worker, timeout=10.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        worker.poll(wait=0.05)
        if worker.state == "idle":
            return True
    return False


class BrokenConnection:
    def __init__(self, conn):
        self.conn = conn

    def send(self, message):
        raise BrokenPipeError("pipe closed")

    def close(self):
        self.conn.close()


def test_send_failure_is_a_recoverable_worker_failure():
    with SearchWorker(context_factory, niceness=0, restart_delay=0.0) as worker:
        worker.start()
        worker.wait_ready(20)
        worker.conn = BrokenConnection(worker.conn)
        assert worker.submit(frame(), 1.0, "balloon") is False
        assert worker.state == "dead" and worker.errors == 1 and "send failed" in worker.last_error
        worker.poll()  # Restarts the child.
        worker.wait_ready(20)
        assert worker.submit(frame(), 2.0, "balloon")
        assert wait_result(worker)["frame_time"] == 2.0


# ---------------------------------------------------------------------- SparseSchedule


def live_track(track_id, label="yellow_square", box=(10, 10, 30, 30), misses=0):
    return Track(track_id, label, list(box), confirmed=0.0, seen=0.0, misses=misses)


def test_schedule_alternates_confirm_and_full():
    schedule = SparseSchedule(full_interval_s=0.3)
    tracks = [live_track(1), live_track(2, box=(100, 10, 120, 30)), live_track(3, misses=2)]
    first = schedule.plan(0.0, "goal", "TRACK", 1, tracks)
    assert first["mode"] == "full" and [p["id"] for p in first["protect"]] == [1]
    schedule.committed(first, 0.0)
    tick = schedule.plan(0.1, "goal", "TRACK", 2, tracks)
    assert tick["mode"] == "confirm" and [t["id"] for t in tick["tracks"]] == [2, 1]
    assert schedule.plan(0.1, "goal", "AVOID", 1, tracks)["mode"] == "full"
    assert schedule.plan(0.1, "goal", "TRACK", 3, tracks)["mode"] == "full"  # Not a live track.
    assert schedule.plan(0.31, "goal", "TRACK", 1, tracks)["mode"] == "full"
    schedule.observed(dict(search_mode="full"), 0.5)  # Interval restarts on the result.
    assert schedule.plan(0.7, "goal", "TRACK", 1, tracks)["mode"] == "confirm"
    schedule.observed(dict(search_mode="confirm"), 0.9)
    assert schedule.plan(0.85, "goal", "TRACK", 1, tracks)["mode"] == "full"
    schedule.reset()
    assert schedule.plan(0.86, "goal", "TRACK", 1, tracks)["mode"] == "full"
    assert SparseSchedule(protect=False).plan(0, "goal", "TRACK", 1, tracks)["protect"] == []
    with pytest.raises(ValueError):
        SparseSchedule(full_interval_s=0)
    with pytest.raises(ValueError):
        SparseSchedule(max_confirm_tracks=MAX_CONTEXT_TRACKS + 1)
    degenerate = [live_track(1, box=(10, 10, 10, 30))]  # Never sent: it would fail validation.
    assert SparseSchedule().plan(0, "goal", "TRACK", 1, degenerate) == dict(mode="full", phase="goal", protect=[])
    for plan in (first, tick):
        assert validate_context(plan, "goal") == plan


# ---------------------------------------------------------------------- FlightPipeline


class ThreeArgWorker:
    def __init__(self):
        self.calls = []

    def poll(self):
        return None

    def submit(self, rgb, frame_time, phase):
        self.calls.append((frame_time, phase))
        return True


class ContextWorker:
    def __init__(self):
        self.calls, self.busy = [], False

    def poll(self):
        return None

    def submit(self, rgb, frame_time, phase, context=None):
        self.calls.append((frame_time, phase, context))
        return True


def test_pipeline_default_submits_three_arguments():
    worker = ThreeArgWorker()
    pipeline = FlightPipeline(worker, ColorTracker(), Mission("yellow"))
    row = pipeline.step(frame(), 0.1)
    assert worker.calls == [(0.1, "balloon")] and "search_context_mode" not in row


def test_pipeline_adaptive_schedule_sends_context_and_resets_on_configure():
    worker = ContextWorker()
    pipeline = FlightPipeline(worker, ColorTracker(), Mission("yellow"), adaptive_schedule=True)
    assert isinstance(pipeline.schedule, SparseSchedule)
    row = pipeline.step(frame(), 0.1)
    assert worker.calls[-1][2]["mode"] == "full" and row["search_context_mode"] == "full"
    pipeline.schedule.last_full = 0.1
    pipeline.configure("goal", "yellow", 0.2)
    assert pipeline.schedule.last_full == float("-inf")
    custom = SparseSchedule(full_interval_s=1.0)
    assert FlightPipeline(worker, ColorTracker(), Mission("yellow"), adaptive_schedule=custom).schedule is custom


class QueueWorker(ContextWorker):
    def __init__(self):
        super().__init__()
        self.results = []

    def poll(self):
        return self.results.pop(0) if self.results else None


class SpySchedule(SparseSchedule):
    def __init__(self):
        super().__init__()
        self.seen = []

    def observed(self, result, now):
        self.seen.append(result["frame_time"])
        super().observed(result, now)


def balloon_result(when, phase="balloon"):
    return dict(frame_time=when, phase=phase, search_ms=1.0, search_mode="full",
                detections=[dict(label="green_balloon", box=[100.0, 100.0, 120.0, 120.0], score=0.95)])


def test_stale_results_never_undo_a_reset():
    worker, schedule = QueueWorker(), SpySchedule()
    tracker = ColorTracker()
    pipeline = FlightPipeline(worker, tracker, Mission("yellow"), adaptive_schedule=schedule)
    pipeline.step(frame(), 0.2)
    assert worker.calls[-1][0] == 0.2 and pipeline.generation == 0
    # Reconfigured at the same timestamp while that scan is still running.
    pipeline.configure("balloon", "yellow", 0.2)
    worker.results.append(balloon_result(0.2))
    pipeline.step(frame(), 0.25)
    assert tracker.tracks == [] and schedule.seen == []  # Neither fused nor counted.
    worker.results.append(balloon_result(0.25))  # Submitted after the reset: accepted.
    pipeline.step(frame(), 0.3)
    assert len(tracker.tracks) == 1 and schedule.seen == [0.25]


def test_phase_change_drops_the_previous_phase_full_scan():
    worker, schedule = QueueWorker(), SpySchedule()
    pipeline = FlightPipeline(worker, ColorTracker(), Mission("yellow"), adaptive_schedule=schedule)
    pipeline.step(frame(), 0.1)
    pipeline.trigger_mission_event("captured", 0.15)
    assert pipeline.generation == 1 and schedule.last_full == float("-inf")
    worker.results.append(balloon_result(0.1))
    pipeline.step(square(frame(), 200, 80, 30), 0.2)
    assert schedule.seen == [] and worker.calls[-1][2]["mode"] == "full"
    unchanged = FlightPipeline(QueueWorker(), ColorTracker(), Mission("yellow"))
    unchanged.trigger_mission_event("scored", 0.1)  # No phase change: same generation.
    assert unchanged.generation == 0


def test_pipeline_confirms_a_tracked_goal_between_full_scans():
    rgb = goal_scene()
    worker = ContextWorker()
    tracker = ColorTracker()
    pipeline = FlightPipeline(worker, tracker, Mission("yellow"), adaptive_schedule=True)
    pipeline.configure("goal", "yellow", 0.0)
    tracker.merge([dict(label="yellow_square", box=[200.0, 80.0, 231.0, 111.0], score=0.9)], 0.05, 0.05)
    pipeline.step(rgb, 0.1)
    assert worker.calls[-1][2]["mode"] == "full"
    row = pipeline.step(rgb, 0.15)
    assert row["message"]["cmd"] == "TRACK"
    assert worker.calls[-1][2]["mode"] == "confirm"
    assert worker.calls[-1][2]["tracks"][0]["label"] == "yellow_square"


# ------------------------------------------------------------ ColorTracker hysteresis


def weak(box, label="green_balloon", score=0.6):
    return dict(label=label, box=list(box), score=score, provisional=True)


def test_default_tracker_ignores_provisional_detections():
    tracker = ColorTracker()
    tracker.merge([weak((10, 10, 20, 20))], 1.0, 1.0)
    tracker.merge([weak((10, 10, 20, 20))], 1.1, 1.1)
    assert tracker.tracks == [] and tracker.pending == []
    tracker.merge([dict(label="green_balloon", box=[10, 10, 20, 20], score=0.9)], 1.2, 1.2)
    assert len(tracker.tracks) == 1


def test_weak_refresh_binds_to_an_unclaimed_track_only():
    # A strong box claims the track; a shifted weak box must not start
    # a second track after one observation.
    tracker = ColorTracker(provisional_hits=3, provisional_refresh=True)
    tracker.merge([dict(label="green_balloon", box=[10, 10, 30, 30], score=0.9)], 1.0, 1.0)
    tracker.merge([dict(label="green_balloon", box=[10, 10, 30, 30], score=0.9),
                   weak((26, 10, 46, 30))], 1.1, 1.1)
    assert len(tracker.tracks) == 1 and len(tracker.pending) == 1
    # Unclaimed, the same weak evidence refreshes that track instead.
    tracker.merge([weak((12, 10, 32, 30))], 1.2, 1.2)
    assert len(tracker.tracks) == 1 and tracker.tracks[0].confirmed == 1.2


def test_provisional_window_runs_from_first_to_last_hit():
    tracker = ColorTracker(provisional_hits=3, provisional_window_s=0.5)
    for when in (1.0, 1.4, 1.8):  # Each gap is 0.4 s, but first-to-last is 0.8 s.
        tracker.merge([weak((100, 100, 110, 110))], when, when)
    assert tracker.tracks == []
    for when in (3.0, 3.2, 3.4):
        tracker.merge([weak((100, 100, 110, 110))], when, when)
    assert len(tracker.tracks) == 1
    with pytest.raises(ValueError):
        ColorTracker(provisional_window_s=float("nan"))


def test_provisional_tracks_need_two_hits_from_distinct_frames():
    tracker = ColorTracker(provisional_hits=2, provisional_window_s=0.5)
    tracker.merge([weak((10, 10, 20, 20)), weak((10, 10, 20, 20))], 1.0, 1.0)
    assert tracker.tracks == [] and len(tracker.pending) == 1
    tracker.merge([weak((12, 10, 22, 20))], 1.2, 1.2)
    (track,) = tracker.tracks
    assert track.label == "green_balloon" and track.confirmed == 1.2 and tracker.pending == []
    tracker.clear()
    tracker.merge([weak((100, 100, 110, 110))], 2.0, 2.0)
    tracker.merge([weak((100, 100, 110, 110))], 2.6, 2.6)  # Outside the window: restart.
    assert tracker.tracks == [] and len(tracker.pending) == 1
    tracker.merge([weak((200, 100, 210, 110))], 2.7, 2.7)  # Elsewhere: a separate candidate.
    assert tracker.tracks == [] and len(tracker.pending) == 2


def test_provisional_evidence_refreshes_tracks_only_when_enabled():
    for refresh, expected in ((False, 1.0), (True, 1.5)):
        tracker = ColorTracker(provisional_hits=2, provisional_refresh=refresh)
        tracker.merge([dict(label="green_balloon", box=[10, 10, 20, 20], score=0.9)], 1.0, 1.0)
        tracker.merge([weak((10, 10, 20, 20))], 1.5, 1.5)
        assert tracker.tracks[0].confirmed == expected and tracker.pending == []
    with pytest.raises(ValueError):
        ColorTracker(provisional_hits=-1)


def test_single_hit_promotion():
    tracker = ColorTracker(provisional_hits=1)
    tracker.merge([weak((10, 10, 20, 20))], 1.0, 1.0)
    assert len(tracker.tracks) == 1


# ------------------------------------------------------------------- detail_vision v2


def test_scale_params_and_kernels():
    assert dv.scaled_kernel(3, 1.0) == 3 and dv.scaled_kernel(3, 2.0) == 5
    assert dv.scaled_kernel(5, 2.0) == 9 and dv.scaled_kernel(3, 0.5) == 3 and dv.scaled_kernel(1, 4) == 1
    p = dv.ScaleParams.for_scale(2.0)
    assert (p.goal_min_side, p.goal_small_side, p.goal_close) == (16, 32, 5)
    assert (p.balloon_min_side, p.balloon_min_area, p.balloon_close) == (10, 24, 5)
    assert dv.ScaleParams.for_scale(1) == dv.ScaleParams()
    with pytest.raises(ValueError):
        dv.ScaleParams.for_scale(0)


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_scale_one_matches_production_candidates(seed):
    rng = np.random.default_rng(seed)
    rgb = frame()
    for _ in range(5):
        x, y, s = int(rng.integers(0, 260)), int(rng.integers(0, 180)), int(rng.integers(8, 50))
        square(rgb, x, y, s, YELLOW if rng.random() < 0.5 else ORANGE)
        disc(rgb, int(rng.integers(10, 310)), int(rng.integers(10, 230)), int(rng.integers(3, 15)),
             GREEN if rng.random() < 0.5 else hsv_rgb(130))
    noise = rng.integers(-20, 20, rgb.shape)
    rgb = np.clip(rgb.astype(int) + noise, 0, 255).astype(np.uint8)
    prod = goal_candidates(rgb)
    mine = dv.goal_candidates_scaled(rgb)
    assert [{k: c[k] for k in p} for c, p in zip(mine, prod)] == prod and len(mine) == len(prod)
    prod = proposals(rgb, "balloon", 4, profile=GREEN_PURPLE_PROFILE)
    mine = dv.balloon_proposals_scaled(rgb, 1.0, 4)
    assert [{k: c[k] for k in p} for c, p in zip(mine, prod)] == prod and len(mine) == len(prod)
    goals = GoalPredictor()
    strong, _ = dv.classify_goal_candidates(rgb, goals, goal_candidates(rgb)[:4])
    assert [d["label"] for d in strong] == [d["label"] for d in find_goals(rgb, GoalPredictor())["detections"]]


def test_scaled_search_keeps_physical_thresholds():
    # A ~6 px hoop at 320x240 is below MIN_SIDE; the same hoop at 640x480 is ~12 px.
    small = square(frame(), 100, 100, 5, thick=1)
    detail = square(frame((640, 480)), 200, 200, 10, thick=2)
    assert goal_candidates(small) == []
    assert dv.goal_candidates_scaled(detail, 2.0) == []  # Scaled minimum side (16) agrees.
    assert goal_candidates(detail)  # Naive 320 thresholds on 640 admit it: not the same physics.
    hoop = square(frame((640, 480)), 200, 200, 40, thick=4)
    (cand,) = dv.goal_candidates_scaled(hoop, 2.0)
    assert cand["canonical_box"] == [v / 2 for v in cand["box"]] and cand["scale"] == 2.0
    reference = dv.goal_candidates_scaled(square(frame(), 100, 100, 20, thick=2))[0]
    assert cand["range_proxy"] == pytest.approx(reference["range_proxy"], rel=0.1)


def test_region_search_reports_full_frame_boxes():
    rgb = square(frame((640, 480)), 400, 300, 50, thick=5)
    (whole,) = dv.goal_candidates_scaled(rgb, 2.0)
    (part,) = dv.goal_candidates_scaled(rgb, 2.0, region=(320, 240, 640, 480))
    assert part["box"] == whole["box"] and part["crop_box"] == whole["crop_box"]
    assert dv.goal_candidates_scaled(rgb, 2.0, region=(0, 0, 320, 240)) == []
    with pytest.raises(ValueError):
        dv.goal_candidates_scaled(rgb, 2.0, region=(0, 0, 2, 2))
    balloon = disc(frame((640, 480)), 500, 100, 20)
    (b,) = dv.balloon_proposals_scaled(balloon, 2.0, 4, region=(320, 0, 640, 240))
    assert b["box"][0] >= 470 and b["canonical_box"][0] == b["box"][0] / 2


def test_search_scaled_and_merge():
    rgb = square(frame((640, 480)), 100, 100, 60, thick=6)
    out = dv.search_scaled(rgb, "goal", GoalPredictor(), 2.0)
    (det,) = out["detections"]
    assert det["label"] == "yellow_square" and out["pixels"] == 640 * 480
    assert dv.slim_detection(det)["box"] == [v / 2 for v in det["box"]]
    duplicate = dict(det, score=0.5)
    other = dict(det, label="yellow_circle")
    assert dv.merge_detections([[det], [duplicate, other]]) == [det, other]
    with pytest.raises(ValueError):
        dv.search_scaled(rgb, "drone", GoalPredictor(), 2.0)


def test_bounded_configuration():
    with pytest.raises(ValueError):
        dv.ScaleParams.for_scale(dv.MAX_SCALE * 2)
    assert dv.ScaleParams.for_scale(dv.MAX_SCALE).goal_close <= dv.MAX_KERNEL
    with pytest.raises(ValueError):
        dv._kernel(dv.MAX_KERNEL + 2)
    with pytest.raises(ValueError):
        ColorTracker(goal_close=11)
    for bad in (dict(step=0), dict(step=65), dict(step=2.0), dict(y_bins=0), dict(y_bins=300)):
        with pytest.raises(ValueError):
            dv.hsv_yuv_lut([((20, 80, 80), (35, 255, 255))], **bad)


def reference_lut(bands, step, y_bins):
    """The original one-shot hsv_yuv_lut build, for the chunked version to match."""
    levels = np.arange(0, 256, step, dtype=np.uint8)
    r, g, b = np.meshgrid(levels, levels, levels, indexing="ij")
    rgb = np.stack([r.ravel(), g.ravel(), b.ravel()], axis=1)
    n, columns = len(rgb), 256
    rows = -(-n // columns)
    grid = np.concatenate([rgb, np.zeros((rows * columns - n, 3), np.uint8)]).reshape(rows, columns, 3)
    hsv = cv2.cvtColor(grid, cv2.COLOR_RGB2HSV)
    inside = np.zeros(grid.shape[:2], bool)
    for lo, hi in bands:
        inside |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8)) > 0
    blocks = np.repeat(np.repeat(grid, 2, axis=0), 2, axis=1)
    y, u, v = dv.i420_planes(cv2.cvtColor(blocks, cv2.COLOR_RGB2YUV_I420), (columns * 2, rows * 2))
    y = y[::2, ::2]
    index = ((y.astype(np.int32) * y_bins // 256) * 64 + (u.astype(np.int32) >> 2)) * 64 + (v.astype(np.int32) >> 2)
    index, inside = index.ravel()[:n], inside.ravel()[:n]
    votes = np.bincount(index, weights=inside, minlength=y_bins * 64 * 64)
    totals = np.bincount(index, minlength=y_bins * 64 * 64)
    return (np.where(totals > 0, votes * 2 > totals, False).reshape(y_bins, 64, 64).astype(np.uint8) * 255)


@pytest.mark.parametrize("step,limit", [(4, 1 << 16), (8, 1 << 16), (8, 1 << 10)])
def test_chunked_lut_matches_the_one_shot_build(monkeypatch, step, limit):
    from dtr.vision import HSV_RANGES
    monkeypatch.setattr(dv, "LUT_MAX_SAMPLES", limit)
    bands = HSV_RANGES["goal"]
    assert np.array_equal(dv.hsv_yuv_lut(bands, step=step), reference_lut(bands, step, 32))


def test_tile_crop_and_mask_inputs_are_validated():
    with pytest.raises(ValueError):
        dv.SparseTileScheduler((8, 8), (4, 4), overlap=0)  # 2x2 tiles: unsearchable.
    with pytest.raises(ValueError):
        dv.horizon_band((480, 640), (0.5, 0.501))  # Rounds to an empty band.
    rgb = square(frame(), 100, 100, 40)
    for bad in (dict(max_crops=-1), dict(max_crops=1.5), dict(solid_triangle_max_side=float("nan")),
                dict(solid_triangle_max_side=0)):
        with pytest.raises(ValueError):
            dv.search_scaled(rgb, "goal", GoalPredictor(), **bad)
    with pytest.raises(ValueError):
        dv.goal_candidates_scaled(rgb, masks=[np.zeros((10, 10), np.uint8), None])
    with pytest.raises(ValueError):
        dv.balloon_proposals_scaled(rgb, masks=[np.zeros((240, 320), np.uint8)])
    (candidate,) = dv.goal_candidates_scaled(rgb)
    for crop_box in ([0, 0, 0, 10], [300, 200, 400, 300], [0.5, 0, 10, 10]):
        with pytest.raises(ValueError):
            dv.classify_goal_candidates(rgb, GoalPredictor(), [dict(candidate, crop_box=crop_box)])
    with pytest.raises(ValueError):
        SearchCore(None, GoalPredictor(), solid_triangle_max_side=float("inf"))


def test_horizon_band_and_tiles_cover_the_frame():
    assert dv.horizon_band((480, 640), (0.2, 0.8)) == (0, 96, 640, 384)
    with pytest.raises(ValueError):
        dv.horizon_band((480, 640), (0.8, 0.2))
    tiles = dv.SparseTileScheduler((640, 480), (2, 2), overlap=32)
    covered = np.zeros((480, 640), bool)
    for x1, y1, x2, y2 in tiles.tiles:
        covered[y1:y2, x1:x2] = True
    assert covered.all() and len(tiles) == 4
    assert tiles.max_tile_pixels == 336 * 256
    assert [tiles.next()[0] for _ in range(5)] == [0, 1, 2, 3, 0]
    tiles.reset()
    assert tiles.next()[0] == 0
    band = dv.SparseTileScheduler((640, 480), (2, 1), overlap=0, band=(0.25, 0.75))
    assert band.tiles == [(0, 120, 320, 360), (320, 120, 640, 360)]
    with pytest.raises(ValueError):
        dv.SparseTileScheduler(grid=(0, 1))


def test_coarse_to_fine_rescues_a_crop_too_small_for_the_classifier():
    detail = square(frame((640, 480)), 300, 200, 30, thick=4)
    scan = cv2.resize(detail, (320, 240), interpolation=cv2.INTER_AREA)
    (coarse_candidate,) = dv.goal_candidates_scaled(scan)
    x1, y1, x2, y2 = coarse_candidate["box"]
    assert max(x2 - x1, y2 - y1) < 20, "the hoop must be a small coarse candidate"
    picky = GoalPredictor(min_side=30)  # Accepts only crops with real detail.
    coarse = dv.search_scaled(scan, "goal", picky, 1.0)
    assert coarse["detections"] == []
    result = dv.coarse_to_fine(scan, detail, "goal", GoalPredictor(min_side=30))
    (det,) = result["detections"]
    assert result["rescued"] == 1 and det["source"] == "detail_verify"
    # One coordinate space for `box` on every row: canonical scan pixels.
    assert det["box"] == det["canonical_box"] and abs(det["box"][0] - 150) <= 2
    assert det["detail_box"] == pytest.approx([v * 2 for v in det["box"]])
    assert det["crop_box"] == pytest.approx([v / 2 for v in det["detail_crop_box"]])
    assert det["size_px"] == pytest.approx(max(det["box"][2] - det["box"][0], det["box"][3] - det["box"][1]))
    kept = dv.coarse_to_fine(scan, detail, "goal", GoalPredictor(), small_side=0, borderline=None)
    (coarse_row,) = kept["detections"]
    assert coarse_row["box"] == coarse_row["canonical_box"] and "detail_box" not in coarse_row
    with pytest.raises(ValueError):
        dv.coarse_to_fine(scan, np.zeros((500, 640, 3), np.uint8), "goal", picky)


def test_coarse_to_fine_seed_rescues_a_rim_with_no_coarse_candidate():
    # A slightly soft 16 px hoop rim at 640: downsampling blurs it past the coarse gates.
    detail = cv2.GaussianBlur(square(frame((640, 480)), 300, 200, 16), (0, 0), 1.0)
    scan = cv2.resize(detail, (320, 240), interpolation=cv2.INTER_AREA)
    assert dv.goal_candidates_scaled(scan) == []
    plain = dv.coarse_to_fine(scan, detail, "goal", GoalPredictor(), seed_limit=0)
    assert plain["detections"] == [] and plain["detail_jobs"] == 0
    seeded = dv.coarse_to_fine(scan, detail, "goal", GoalPredictor(), seed_limit=2)
    assert seeded["detail_jobs"] == 1 and seeded["rescued"] == 1
    (det,) = seeded["detections"]
    assert det["source"] == "detail_verify" and det["label"] == "yellow_square"
    assert det["box"] == pytest.approx([149, 99, 159.5, 109.5], abs=1)
    with pytest.raises(ValueError):
        dv.coarse_to_fine(scan, detail, "goal", GoalPredictor(), seed_limit=-1)


def test_compact_blobs_below_the_scan_minimum_are_outside_the_seed_envelope():
    detail = disc(frame((640, 480)), 300, 200, 3)  # ~3.5 px canonical: under every scaled gate.
    scan = cv2.resize(detail, (320, 240), interpolation=cv2.INTER_AREA)
    seeded = dv.coarse_to_fine(scan, detail, "balloon", BalloonPredictor(), seed_limit=2)
    assert seeded["detail_jobs"] == 1 and seeded["detections"] == []


def test_dual_stream_contract():
    config = dv.DualStreamConfig()
    assert config.scale == 2.0 and config.main_channel_order == "BGR"
    assert config.colour_space == "Smpte170m"
    assert config.picamera2_streams() == dict(main=dict(size=(640, 480), format="RGB888"),
                                              lores=dict(size=(320, 240), format="YUV420"))
    for bad in (dict(lores_size=(800, 600)), dict(lores_size=(320, 200)), dict(lores_size=(321, 241)),
                dict(lores_format="RGB888"), dict(lores_format="XBGR8888"), dict(main_format="YUV420"),
                dict(colour_space="Sycc"), dict(main_size=(2880, 2160), lores_size=(320, 240))):
        with pytest.raises(ValueError):
            dv.DualStreamConfig(**bad)
    main = square(frame((640, 480)), 100, 100, 60, thick=6)
    capture = dv.DualStreamFrame.simulate(main, 1.5)
    y, u, v = capture.planes()
    assert y.shape == (240, 320) and u.shape == v.shape == (120, 160)
    scan = capture.scan_rgb()
    assert scan.shape == (240, 320, 3)
    reference = cv2.resize(main, (320, 240), interpolation=cv2.INTER_AREA)
    assert np.abs(scan.astype(int) - reference).mean() < 4  # Only YUV420 rounding/subsampling.
    assert capture.to_detail([1, 2, 3, 4]) == [2, 4, 6, 8]
    assert capture.to_canonical([2, 4, 6, 8]) == [1, 2, 3, 4]
    rgb_capture = dv.DualStreamFrame.simulate(main, yuv=False)
    assert rgb_capture.scan_rgb() is rgb_capture.lores_rgb
    with pytest.raises(ValueError):
        rgb_capture.planes()
    with pytest.raises(ValueError):
        dv.DualStreamFrame(frame())
    with pytest.raises(ValueError):
        dv.i420_planes(np.zeros((10, 10), np.uint8), (320, 240))


def padded_i420(rgb, stride):
    """Picamera2's YUV420 array for `rgb`: rows padded to `stride` (chroma to stride/2)."""
    height, width = rgb.shape[:2]
    y, u, v = dv.i420_planes(cv2.cvtColor(rgb, cv2.COLOR_RGB2YUV_I420), (width, height))
    pad = lambda plane, w: np.pad(plane, ((0, 0), (0, w - plane.shape[1])), constant_values=77)  # noqa: E731
    flat = np.concatenate([pad(y, stride).ravel(), pad(u, stride // 2).ravel(), pad(v, stride // 2).ravel()])
    return flat.reshape(height * 3 // 2, stride)


def test_padded_lores_stride_and_bgr_main_from_one_request():
    config = dv.DualStreamConfig(main_size=(688, 480), lores_size=(344, 240))
    main_rgb = square(frame((688, 480)), 100, 100, 60, thick=6)
    lores_rgb = cv2.resize(main_rgb, (344, 240), interpolation=cv2.INTER_AREA)
    buffer = padded_i420(lores_rgb, 384)
    assert buffer.shape == (360, 384)
    y, u, v = dv.i420_planes(buffer, (344, 240))
    assert y.shape == (240, 344) and u.shape == v.shape == (120, 172)
    assert not (y == 77).all(axis=0).any()  # No padding column leaks into the planes.

    class Request:  # Picamera2 CompletedRequest stand-in: RGB888 main arrives as BGR bytes.
        def make_array(self, name):
            return dict(main=cv2.cvtColor(main_rgb, cv2.COLOR_RGB2BGR), lores=buffer)[name]

    capture = dv.DualStreamFrame.from_request(Request(), config, 2.5)
    assert np.array_equal(capture.main, main_rgb) and capture.frame_time == 2.5
    scan = capture.scan_rgb()
    assert scan.shape == (240, 344, 3)
    assert np.abs(scan.astype(int) - lores_rgb).mean() < 4
    rgb_order = dv.DualStreamConfig(main_size=(688, 480), lores_size=(344, 240), main_format="BGR888")
    assert np.array_equal(rgb_order.to_rgb(main_rgb), main_rgb)
    for bad in (buffer[:, :343], buffer[:-1], buffer.astype(np.uint16)):
        with pytest.raises(ValueError):
            dv.DualStreamFrame(main_rgb, lores_yuv=bad, config=config)
    with pytest.raises(ValueError):
        dv.i420_planes(buffer, (344, 240), stride=344)


def test_yuv_lut_reproduces_hsv_on_flat_colours():
    from dtr.vision import HSV_RANGES
    lut = dv.hsv_yuv_lut([HSV_RANGES["goal"][1]])  # Yellow band.
    rgb = frame()
    rgb[:, :160] = YELLOW
    rgb[:, 160:] = (90, 90, 90)
    y, u, v = dv.i420_planes(cv2.cvtColor(rgb, cv2.COLOR_RGB2YUV_I420), (320, 240))
    mask = dv.yuv_mask(y, u, v, lut)
    assert mask.shape == (120, 160)
    assert (mask[:, :75] == 255).all() and (mask[:, 85:] == 0).all()
    with pytest.raises(ValueError):
        dv.yuv_mask(y, u[:, :10], v, lut)
    with pytest.raises(ValueError):
        dv.yuv_mask(y, u, v[:, :10], lut)  # V must match U.
    with pytest.raises(ValueError):
        dv.yuv_mask(y, u.astype(np.uint16), v, lut)
    with pytest.raises(ValueError):
        dv.yuv_mask(y, u, v, lut[:, :32])
    wide = np.zeros((256, 64, 64), np.uint8)
    wide[255] = 255  # Top luma bin: needs wide index arithmetic (255 * 256 > uint8).
    bright = np.full((4, 4), 255, np.uint8)
    assert (dv.yuv_mask(bright, np.zeros((2, 2), np.uint8), np.zeros((2, 2), np.uint8), wide) == 255).all()
