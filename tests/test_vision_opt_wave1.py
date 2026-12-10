"""Wave-1 proposal hot-path speedups are bit-identical; tracker goal close and yaw hook."""

import math

import cv2
import numpy as np
import pytest

from dtr import goal_square, vision
from dtr.flight import ColorTracker
from dtr.goal_square import goal_candidates, goal_color_masks
from dtr.vision import GREEN_PURPLE_PROFILE, PROPOSAL_PROFILES, box_chroma, color_masks, mask_roi, proposals, roi_contours

ORANGE = (240, 110, 20)
YELLOW = (230, 220, 30)
GREEN = (40, 200, 60)
PURPLE = (150, 60, 200)


def full_frame_roi(raw, kernel):
    """The pre-wave-1 behaviour: close and trace the whole frame."""
    return None if not cv2.countNonZero(raw) else (0, 0, raw.shape[1], raw.shape[0])


def scene(seed, edge=True):
    """Noisy coloured clutter, rims, disks and blobs that touch every frame edge."""
    rng = np.random.default_rng(seed)
    rgb = rng.integers(0, 256, (240, 320, 3), dtype=np.uint8)
    rgb = cv2.GaussianBlur(rgb, (0, 0), 3)
    for color in (ORANGE, YELLOW, GREEN, PURPLE):
        for _ in range(4):
            cx, cy, r = int(rng.integers(0, 320)), int(rng.integers(0, 240)), int(rng.integers(3, 30))
            if rng.random() < 0.5:
                cv2.circle(rgb, (cx, cy), r, color, int(rng.choice([-1, 1, 2, 3])))
            else:
                cv2.rectangle(rgb, (cx - r, cy - r), (cx + r, cy + r), color, int(rng.choice([-1, 1, 3])))
    if edge:
        cv2.circle(rgb, (0, 120), 14, GREEN, -1)
        cv2.circle(rgb, (319, 239), 10, PURPLE, -1)
        cv2.rectangle(rgb, (150, 0), (180, 20), ORANGE, 2)
        cv2.rectangle(rgb, (300, 100), (319, 130), YELLOW, 1)
        cv2.rectangle(rgb, (100, 225), (130, 239), ORANGE, -1)
    return rgb


@pytest.mark.parametrize("kernel", [1, 3, 5, 9])
@pytest.mark.parametrize("retrieval", [cv2.RETR_LIST, cv2.RETR_CCOMP, cv2.RETR_EXTERNAL])
def test_roi_close_and_contours_equal_full_frame(kernel, retrieval):
    rng = np.random.default_rng(kernel * 10 + retrieval)
    for trial in range(40):
        raw = np.zeros((240, 320), np.uint8)
        for _ in range(int(rng.integers(1, 6))):
            x, y = int(rng.integers(-5, 320)), int(rng.integers(-5, 240))
            w, h = int(rng.integers(1, 40)), int(rng.integers(1, 40))
            cv2.rectangle(raw, (x, y), (x + w, y + h), 255, int(rng.choice([-1, 1, 2])))
        if trial % 3 == 0:  # Speckle, including single pixels on the frame border.
            raw[rng.integers(0, 240, 30), rng.integers(0, 320, 30)] = 255
            raw[0, int(rng.integers(0, 320))] = raw[239, int(rng.integers(0, 320))] = 255
        full = raw if kernel == 1 else cv2.morphologyEx(raw, cv2.MORPH_CLOSE, np.ones((kernel, kernel), np.uint8))
        want, want_h = cv2.findContours(full, retrieval, cv2.CHAIN_APPROX_SIMPLE)
        got, got_h = roi_contours(raw, kernel, retrieval, mask_roi(raw, kernel))
        assert len(got) == len(want)
        assert all(np.array_equal(a, b) for a, b in zip(got, want))
        assert (got_h is None and want_h is None) or np.array_equal(got_h, want_h)


def test_mask_roi_is_none_only_for_empty_masks_and_clamps_to_frame():
    assert mask_roi(np.zeros((240, 320), np.uint8), 3) is None
    raw = np.zeros((240, 320), np.uint8)
    raw[0, 0] = raw[239, 319] = 255
    assert mask_roi(raw, 5) == (0, 0, 320, 240)
    raw[:] = 0
    raw[100:110, 150:160] = 255
    assert mask_roi(raw, 5) == (145, 95, 165, 115)


def test_box_chroma_equals_full_frame_chroma():
    rgb = scene(1)
    r, g, b = cv2.split(rgb)
    full = cv2.subtract(cv2.max(cv2.max(r, g), b), cv2.min(cv2.min(r, g), b))
    for x, y, w, h in ((0, 0, 320, 240), (10, 20, 5, 7), (300, 200, 20, 40), (0, 233, 9, 7)):
        assert np.array_equal(box_chroma(rgb, x, y, w, h), full[y:y + h, x:x + w])


@pytest.mark.parametrize("seed", range(6))
def test_goal_color_masks_match_color_masks_and_skip_unrequested(seed):
    rgb = scene(seed)
    orange, yellow = color_masks(rgb, "goal", "v2")
    both = goal_color_masks(rgb)
    assert np.array_equal(both[0], orange) and np.array_equal(both[1], yellow)
    only_orange, none = goal_color_masks(rgb, ("orange",))
    assert none is None and np.array_equal(only_orange, orange)
    none, only_yellow = goal_color_masks(rgb, ("yellow",))
    assert none is None and np.array_equal(only_yellow, yellow)


@pytest.mark.parametrize("seed", range(8))
@pytest.mark.parametrize("colors", [("orange", "yellow"), ("orange",), ("yellow",)])
def test_goal_candidates_roi_is_bit_identical(monkeypatch, seed, colors):
    rgb = scene(seed)
    fast = goal_candidates(rgb, colors)
    monkeypatch.setattr(goal_square, "mask_roi", full_frame_roi)
    assert goal_candidates(rgb, colors) == fast


@pytest.mark.parametrize("seed", range(6))
@pytest.mark.parametrize("task,profile", [
    ("balloon", GREEN_PURPLE_PROFILE), ("balloon", "v2"), ("balloon", "balloon_external"),
    ("balloon", "balloon_components"), ("balloon", "balloon_red_blue"), ("goal", "v2"),
    ("goal", "goal_gap9"), ("goal", "orange_local"), ("goal", "rim_budget"),
])
def test_proposals_roi_and_lazy_chroma_are_bit_identical(monkeypatch, seed, task, profile):
    assert profile in PROPOSAL_PROFILES
    rgb = scene(seed)
    fast = proposals(rgb, task, 64, profile=profile)
    monkeypatch.setattr(vision, "mask_roi", full_frame_roi)
    monkeypatch.setattr(vision, "_BOX_CHROMA_LIMIT", 0)  # Always the full-frame chroma pass.
    assert proposals(rgb, task, 64, profile=profile) == fast
    monkeypatch.setattr(vision, "_BOX_CHROMA_LIMIT", 10**6)  # Always per-box chroma.
    assert proposals(rgb, task, 64, profile=profile) == fast


def test_green_purple_scores_use_true_chroma_with_many_balloons(monkeypatch):
    rgb = np.full((240, 320, 3), 90, np.uint8)
    for i in range(12):  # More boxes than the per-box chroma budget.
        cv2.circle(rgb, (20 + 25 * i, 60 + (i % 3) * 50), 6 + i % 4, GREEN if i % 2 else PURPLE, -1)
    fast = proposals(rgb, "balloon", 64, profile=GREEN_PURPLE_PROFILE)
    assert len(fast) == 12
    monkeypatch.setattr(vision, "_BOX_CHROMA_LIMIT", 0)
    assert proposals(rgb, "balloon", 64, profile=GREEN_PURPLE_PROFILE) == fast


# ------------------------------------------------------------------------ tracker


def dashed_rim(rgb, cx, cy, r, color, dash=5):
    """One-pixel hoop rim broken by 1-px gaps every `dash` pixels (distant, thin frame)."""
    for x in range(cx - r, cx + r + 1):
        if (x - cx) % (dash + 1):
            rgb[cy - r, x] = rgb[cy + r, x] = color
    for y in range(cy - r, cy + r + 1):
        if (y - cy) % (dash + 1):
            rgb[y, cx - r] = rgb[y, cx + r] = color
    return rgb


def seeded(label, box, **kwargs):
    tracker = ColorTracker(**kwargs)
    tracker.merge([dict(label=label, box=box, score=0.95)], frame_time=0.0, now=0.0)
    return tracker


def test_goal_close_keeps_a_broken_thin_rim_as_one_hoop():
    rgb = dashed_rim(np.full((240, 320, 3), 128, np.uint8), 160, 120, 10, ORANGE)
    box = [150, 110, 171, 131]
    closed = seeded("orange_square", box)
    closed.update(rgb, 0.05)
    (track,) = closed.tracks
    assert track.misses == 0 and track.box == [150.0, 110.0, 171.0, 131.0]
    split = seeded("orange_square", box, goal_close=0)
    split.update(rgb, 0.05)
    assert all(t.misses > 0 for t in split.tracks)  # Fragments are below the size gate.


def test_goal_close_does_not_touch_balloon_tracks():
    rgb = dashed_rim(np.full((240, 320, 3), 128, np.uint8), 160, 120, 10, GREEN)
    box = [150, 110, 171, 131]
    for goal_close in (0, 3):
        tracker = seeded("green_balloon", box, goal_close=goal_close)
        tracker.update(rgb, 0.05)
        assert all(t.misses > 0 for t in tracker.tracks)


@pytest.mark.parametrize("bad", [-1, 2.0, True, "3"])
def test_goal_close_validates_kernel(bad):
    with pytest.raises(ValueError):
        ColorTracker(goal_close=bad)


def disk_frame(cx, cy=120, r=5, color=GREEN):
    rgb = np.full((240, 320, 3), 128, np.uint8)
    cv2.circle(rgb, (int(cx), int(cy)), r, color, -1)
    return rgb


def test_yaw_rate_leads_the_window_during_a_turn():
    # Nose turning right at 3 rad/s: a static target slides left fx*w*dt px per frame.
    fx, yaw, dt = 160.0, 3.0, 0.05
    du = -fx * yaw * dt  # -24 px, beyond the 24 px minimum window's half width.
    box = [195.0, 115.0, 206.0, 126.0]
    plain = seeded("green_balloon", box)
    plain.update(disk_frame(200), 0.0)
    plain.update(disk_frame(200 + du), dt)
    assert plain.tracks[0].misses > 0
    gyro = seeded("green_balloon", box, fx_px=fx)
    gyro.update(disk_frame(200), 0.0, yaw_rate_rad_s=yaw)
    gyro.update(disk_frame(200 + du), dt, yaw_rate_rad_s=yaw)
    (track,) = gyro.tracks
    assert track.misses == 0 and abs((track.box[0] + track.box[2]) / 2 - (200.5 + du)) <= 1
    assert abs(track.velocity[0]) < 1.0  # Velocity is the target's own (zero) motion.


def test_yaw_rate_shifts_coasting_tracks_and_fx_override():
    box = [100.0, 100.0, 110.0, 110.0]
    empty = np.full((240, 320, 3), 128, np.uint8)
    tracker = seeded("green_balloon", box)
    tracker.update(empty, 0.0)
    tracker.update(empty, 0.1, yaw_rate_rad_s=-0.5, fx_px=200.0)
    (track,) = tracker.tracks
    assert track.box == pytest.approx([110.0, 100.0, 120.0, 110.0])  # du = +10 px.


def test_zero_yaw_is_identical_to_the_legacy_update():
    frames = [disk_frame(60 + 4 * i) for i in range(12)]
    legacy, explicit = seeded("green_balloon", [55, 115, 66, 126]), seeded("green_balloon", [55, 115, 66, 126])
    for i, rgb in enumerate(frames):
        legacy.update(rgb, i / 20)
        explicit.update(rgb, i / 20, yaw_rate_rad_s=0.0, fx_px=999.0)
        a, b = legacy.tracks[0], explicit.tracks[0]
        assert (a.box, a.velocity, a.misses) == (b.box, b.velocity, b.misses)


def test_default_fx_is_the_lens_model_focal_length():
    tracker = ColorTracker()
    assert tracker.fx_px == pytest.approx(math.hypot(320, 240) / 2 / math.radians(60))
    with pytest.raises(ValueError):
        tracker.update(np.zeros((240, 320, 3), np.uint8), 0.0, yaw_rate_rad_s=float("nan"))


# ------------------------------------------------------- opt-in solid triangle flip


class TriangleOnlyWhenFlipped:
    """yellow_triangle only for the model's point-down view of the drawn crop."""

    metadata = {"task": "goal", "classes": ["background", "orange_circle", "orange_square",
                                            "orange_triangle", "yellow_circle", "yellow_square",
                                            "yellow_triangle"]}

    def __init__(self, upright_crop):
        self.upright_crop = upright_crop

    def predict_many(self, crops):
        triangle = [0.02, 0, 0, 0, 0, 0, 0.98]
        background = [1.0, 0, 0, 0, 0, 0, 0]
        return [dict(scores=triangle if np.array_equal(c, cv2.flip(self.upright_crop, 0)) else background)
                for c in crops]


def solid_point_up(width):
    rgb = np.full((240, 320, 3), 128, np.uint8)
    yellow = tuple(map(int, cv2.cvtColor(np.uint8([[[30, 220, 230]]]), cv2.COLOR_HSV2RGB)[0, 0]))
    left, base = 160 - width // 2, 120 + width // 2
    cv2.fillConvexPoly(rgb, np.array([[left, base], [160, base - int(width * .87)], [left + width, base]]), yellow)
    (candidate,) = goal_candidates(rgb)
    assert candidate["shape"] == "triangle" and candidate["hollow"] == 0
    x1, y1, x2, y2 = candidate["crop_box"]
    return rgb, candidate, rgb[y1:y2, x1:x2]


def test_small_solid_point_up_triangle_flips_only_when_opted_in():
    rgb, candidate, crop = solid_point_up(24)
    predictor = TriangleOnlyWhenFlipped(crop)
    assert not goal_square.find_goals(rgb, predictor)["detections"]  # Default: unchanged.
    (detection,) = goal_square.find_goals(rgb, predictor, solid_triangle_max_side=32)["detections"]
    assert detection["label"] == "yellow_triangle" and detection["triangle_point_down"] is False
    assert detection["box"] == candidate["box"]


def test_near_solid_triangle_clutter_stays_unflipped_with_the_opt_in():
    rgb, _, crop = solid_point_up(120)
    predictor = TriangleOnlyWhenFlipped(crop)
    assert not goal_square.find_goals(rgb, predictor, solid_triangle_max_side=32)["detections"]


@pytest.mark.parametrize("bad", [0, -4, float("nan"), float("inf")])
def test_solid_triangle_max_side_is_validated(bad):
    rgb, _, crop = solid_point_up(24)
    with pytest.raises(ValueError):
        goal_square.find_goals(rgb, TriangleOnlyWhenFlipped(crop), solid_triangle_max_side=bad)


# ------------------------------------------------- hardening: close geometry, fx, kernels


def thin_rim(rgb, x, y, side=8, color=YELLOW):
    """An unbroken one-pixel square rim whose top-left corner is (x, y)."""
    cv2.rectangle(rgb, (x, y), (x + side - 1, y + side - 1), color, 1)
    return rgb


def rim_hit(goal_close, rim_xy, track_box):
    rgb = thin_rim(np.full((240, 320, 3), 128, np.uint8), *rim_xy)
    tracker = seeded("yellow_square", track_box, goal_close=goal_close)
    tracker.update(rgb, 0.05)
    (track,) = tracker.tracks
    assert track.misses == 0
    return track.box, track.center_h


@pytest.mark.parametrize("rim_xy,track_box", [
    ((156, 109), [156, 116, 164, 124]),  # Rim top one row inside the window's top edge.
    ((156, 125), [156, 116, 164, 124]),  # Bottom of the rim one row inside the window.
    ((149, 116), [156, 116, 164, 124]),  # Left side one column inside the window.
    ((156, 1), [156, 1, 164, 9]),  # One row inside the sensor's top edge.
    ((311, 100), [311, 100, 319, 108]),  # One column inside the sensor's right edge.
])
def test_goal_close_never_moves_a_thin_rims_measured_edges(rim_xy, track_box):
    # The close used to pull an 8x8 one-pixel rim one row toward the
    # window or frame edge (top 109 -> 108, centre-line height 8 -> 9 px).
    x, y = rim_xy
    expected = [float(x), float(y), float(x + 8), float(y + 8)]
    assert rim_hit(0, rim_xy, track_box) == (expected, 8.0)
    assert rim_hit(3, rim_xy, track_box) == (expected, 8.0)
    assert rim_hit(9, rim_xy, track_box) == (expected, 8.0)


def test_goal_close_range_matches_the_unclosed_measurement():
    from dtr.flight import Mission
    mission = Mission("yellow")
    travel = []
    for goal_close in (0, 3):
        rgb = thin_rim(np.full((240, 320, 3), 128, np.uint8), 156, 109)
        tracker = seeded("yellow_square", [156, 116, 164, 124], goal_close=goal_close)
        tracker.update(rgb, 0.05)
        travel.append(mission.describe(tracker.tracks[0], 0.05)["travel_m"])
    assert travel[0] == travel[1]


@pytest.mark.parametrize("bad", [0, -191.0, float("nan"), float("inf"), "x"])
def test_focal_length_must_be_finite_and_positive(bad):
    with pytest.raises(ValueError):
        ColorTracker(fx_px=bad)
    tracker = seeded("green_balloon", [100.0, 100.0, 110.0, 110.0])
    empty = np.full((240, 320, 3), 128, np.uint8)
    tracker.update(empty, 0.0)
    state = (tracker.last_update, list(tracker.tracks[0].box), tracker.tracks[0].misses)
    with pytest.raises(ValueError):
        tracker.update(empty, 0.1, yaw_rate_rad_s=1.0, fx_px=bad)
    assert (tracker.last_update, list(tracker.tracks[0].box), tracker.tracks[0].misses) == state


def test_nonfinite_time_or_displacement_leaves_the_tracker_untouched():
    tracker = seeded("green_balloon", [100.0, 100.0, 110.0, 110.0])
    empty = np.full((240, 320, 3), 128, np.uint8)
    tracker.update(empty, 0.0)
    state = (tracker.last_update, list(tracker.tracks[0].box))
    for now, kwargs in ((float("nan"), {}), (float("inf"), {}),
                        (1e308, dict(yaw_rate_rad_s=1e308, fx_px=1e308))):
        with pytest.raises(ValueError):
            tracker.update(empty, now, **kwargs)
        assert (tracker.last_update, list(tracker.tracks[0].box)) == state


def test_roi_contours_rejects_unsupported_kernels_and_handles_no_roi():
    raw = np.zeros((20, 20), np.uint8)
    raw[5:10, 5:10] = 255
    with pytest.raises(ValueError, match="kernel"):
        roi_contours(raw, 11, cv2.RETR_LIST, (0, 0, 20, 20))
    assert roi_contours(raw, 3, cv2.RETR_LIST, None) == ((), None)
