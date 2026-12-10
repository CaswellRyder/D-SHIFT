"""Per-frame color tracker, mission phases and the Pi -> ESP32 message.

Guidance only: the ESP32 owns flight control, arena limits and failsafes.
Full-search results arrive late (about 0.5 s on the Pi); the tracker matches
them against where each track was when that frame was captured.
"""

from collections import deque
from dataclasses import dataclass, field
import json
import struct
import math

import cv2
import numpy as np

from .lens import LensModel
from .target_vector import VectorCreator
from .goal_square import GOAL_COLORS, GOAL_LABELS, LABELS_BY_COLOR
from .target_geometry import load_target_sizes, relative_range
from .vision import GREEN_PURPLE_HSV, HSV_RANGES

BALLOON_LABELS = ("green_balloon", "purple_balloon")
TRACK_HSV = {
    "green_balloon": GREEN_PURPLE_HSV[:1],
    "purple_balloon": GREEN_PURPLE_HSV[1:],
    # Same bands the goal search uses; orange also wraps through red hues.
    **{label: (HSV_RANGES["goal"][0], ((170, 45, 30), (179, 255, 255)))
       for label in LABELS_BY_COLOR["orange"]},
    **{label: (HSV_RANGES["goal"][1],) for label in LABELS_BY_COLOR["yellow"]},
}
PHASE_LABELS = {"balloon": BALLOON_LABELS, "capture": BALLOON_LABELS,
                "goal": GOAL_LABELS}
LABELS = BALLOON_LABELS + tuple(GOAL_LABELS)
PHASES = ("balloon", "capture", "goal")
COMMANDS = ("SEARCH", "TRACK", "LOST", "FAN_ON", "ENTER", "AVOID")
PROTOCOL_VERSION = 1
MIN_CENTER_FRACTION = 0.6  # Below this centre-line/box height ratio, trust the box height.
MAX_GOAL_CLOSE = 9  # Bounds the tracker's close kernel (and its halo) on the Pi.


def _focal_length(value):
    """A finite, positive focal length in pixels, or ValueError."""
    try:
        value = float(value)
    except (TypeError, ValueError):
        raise ValueError("fx_px must be a finite positive number") from None
    if not (math.isfinite(value) and value > 0):
        raise ValueError("fx_px must be a finite positive number")
    return value


def iou(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    inter = max(0.0, w) * max(0.0, h)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def same_target(a, b):
    """Same tracked object identity: equal labels, or one goal colour whose shape was revised."""
    return a == b or (a in GOAL_LABELS and b in GOAL_LABELS
                      and a.split("_")[0] == b.split("_")[0])


def center(box):
    return (box[0] + box[2]) / 2, (box[1] + box[3]) / 2


def side(box):
    return max(box[2] - box[0], box[3] - box[1])


def dims(box):
    return box[2] - box[0], box[3] - box[1]


@dataclass
class Track:
    id: int
    label: str
    box: list
    confirmed: float  # Capture time of the newest frame a full search confirmed it in.
    seen: float  # Time of the last color hit (or confirmation).
    score: float = 0.0
    velocity: tuple = (0.0, 0.0)  # Pixels per second.
    misses: int = 0
    history: deque = field(default_factory=lambda: deque(maxlen=40))
    confirmed_wh: tuple = (0.0, 0.0)  # Width and height the full search measured, in pixels.

    last_miss: float = float("-inf")  # Last miss or continuity break (jump to another blob).
    follow_start: float = float("inf")
    center_h: float | None = None
    triangle_point_down: bool | None = None  # Orientation from the last full search.

    def box_at(self, when):
        """Where the track was at `when`; the oldest kept box if `when` predates it."""
        best = self.box
        for stamp, box in reversed(self.history):
            best = box
            if stamp <= when:
                break
        return best


class ColorTracker:
    def __init__(self, width=320, height=240, min_pixels=4, max_misses=4, confirm_timeout=2.5,
                 window_scale=2.5, min_window=24, max_tracks=6, alpha=0.5, max_growth=1.6,
                 min_match_iou=0.3, max_size_ratio=1.5, follow_jump=0.5, goal_close=3,
                 fx_px=None, provisional_hits=0, provisional_window_s=1.0, provisional_iou=0.2,
                 provisional_refresh=False):
        self.width, self.height = width, height
        # Opt-in hysteresis for sub-threshold detections flagged `provisional`: an
        # unmatched one only becomes a track after `provisional_hits` matching hits from
        # distinct search frames, the first and last no more than `provisional_window_s`
        # apart. 0 (default) ignores provisional detections entirely. With
        # `provisional_refresh`, a provisional detection that associates with an existing
        # track nothing stronger claimed in the same result also refreshes that track;
        # one whose track was already claimed goes through the hysteresis instead.
        if not isinstance(provisional_hits, int) or isinstance(provisional_hits, bool) or provisional_hits < 0:
            raise ValueError("provisional_hits must be a nonnegative integer")
        if not (math.isfinite(provisional_window_s) and provisional_window_s >= 0):
            raise ValueError("provisional_window_s must be a finite nonnegative number")
        self.provisional_hits, self.provisional_window_s = provisional_hits, provisional_window_s
        self.provisional_iou, self.provisional_refresh = provisional_iou, provisional_refresh
        self.pending = []
        # Bridge 1-px breaks in thin, distant hoop rims so one hoop stays one blob
        # (k x k close on the window mask, goal labels only; 0 or 1 disables it). The
        # close only picks the component; box and centre-line height are measured on the
        # unclosed colour pixels of that component, so closing never inflates a hoop.
        if (not isinstance(goal_close, int) or isinstance(goal_close, bool)
                or not 0 <= goal_close <= MAX_GOAL_CLOSE):
            raise ValueError(f"goal_close must be an integer kernel size from 0 to {MAX_GOAL_CLOSE}")
        self.goal_close = goal_close
        self._goal_kernel = np.ones((goal_close, goal_close), np.uint8) if goal_close > 1 else None
        # Horizontal focal length (px) for yaw-rate prediction; the uncalibrated lens
        # model's equidistant f maps angle to radius linearly, so it holds off axis too.
        self.fx_px = (float(LensModel.ideal_equidistant(width, height).K[0, 0])
                      if fx_px is None else _focal_length(fx_px))
        # A hit this far (x target size) from the predicted centre may be a different
        # same-colour object: keep tracking, but require a new full-search confirmation
        # before Mission treats the track as followed (see Mission.freshness).
        self.follow_jump = follow_jump
        self.min_pixels, self.max_misses = min_pixels, max_misses
        self.confirm_timeout = confirm_timeout
        self.window_scale, self.min_window = window_scale, min_window
        self.max_tracks, self.alpha = max_tracks, alpha
        # Per-hit size change limit: real approach grows a target slowly at 20 fps, so a
        # sudden jump means the window latched onto other same-colored clutter.
        self.max_growth = max_growth
        self.min_match_iou, self.max_size_ratio = min_match_iou, max_size_ratio
        self.tracks, self.next_id, self.last_update = [], 1, None

    def clear(self):
        self.tracks = []
        self.pending = []

    def _window(self, track, dt, du=0.0):
        cx, cy = center(track.box)
        cx, cy = cx + track.velocity[0] * dt + du, cy + track.velocity[1] * dt
        w, h = track.box[2] - track.box[0], track.box[3] - track.box[1]
        # Search wider after misses so a fast or late-confirmed target is re-found.
        half = max(self.min_window, self.window_scale * max(w, h) * (1 + 0.5 * track.misses)) / 2
        x1, y1 = int(max(0, cx - half)), int(max(0, cy - half))
        x2, y2 = int(min(self.width, cx + half)), int(min(self.height, cy + half))
        return (x1, y1, x2, y2), (cx, cy)

    def _hit(self, source, label, window, predicted, size, growth, *, is_hsv=True):
        """Box of the label-colored blob nearest the predicted center, or None."""
        x1, y1, x2, y2 = window
        if x2 - x1 < 2 or y2 - y1 < 2:
            return None
        close = self._goal_kernel is not None and label in GOAL_LABELS
        # Close over a halo of real neighbouring pixels so the window edge never acts as
        # a neutral border that pulls a rim outward; only the frame edge remains.
        pad = 2 * (self.goal_close // 2) if close else 0
        hx1, hy1 = max(0, x1 - pad), max(0, y1 - pad)
        hx2, hy2 = min(self.width, x2 + pad), min(self.height, y2 + pad)
        patch = source[hy1:hy2, hx1:hx2]
        if not is_hsv:
            patch = cv2.cvtColor(patch, cv2.COLOR_RGB2HSV)
        ranges = TRACK_HSV[label]
        raw = cv2.inRange(patch, *ranges[0])
        for lo, hi in ranges[1:]:
            raw |= cv2.inRange(patch, lo, hi)
        if close:
            closed = cv2.morphologyEx(raw, cv2.MORPH_CLOSE, self._goal_kernel)
            inner = (slice(y1 - hy1, y2 - hy1), slice(x1 - hx1, x2 - hx1))
            raw, mask = raw[inner], closed[inner]
        else:
            mask = raw
        count, components, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
        best, best_dist2 = None, None
        px, py = predicted
        min_side, max_side = size / growth, size * growth + 2
        for index in range(1, count):
            if stats[index, cv2.CC_STAT_AREA] < self.min_pixels:
                continue
            side = max(stats[index, cv2.CC_STAT_WIDTH], stats[index, cv2.CC_STAT_HEIGHT])
            if not min_side <= side <= max_side:
                continue
            dx = float(centroids[index][0]) + x1 - px
            dy = float(centroids[index][1]) + y1 - py
            dist2 = dx * dx + dy * dy
            if best is None or dist2 < best_dist2:
                best, best_dist2 = index, dist2
        if best is None:
            return None
        self._hit_distance = float(math.sqrt(best_dist2))
        bx, by, bw, bh = stats[best, :4]
        if close:
            # Measure only the original colour pixels of the chosen closed component.
            sub = (slice(by, by + bh), slice(bx, bx + bw))
            support = (components[sub] == best) & (raw[sub] > 0)
            rows, cols = np.flatnonzero(support.any(axis=1)), np.flatnonzero(support.any(axis=0))
            if not len(rows):
                return None
            bx, by = int(bx + cols[0]), int(by + rows[0])
            bw, bh = int(cols[-1] - cols[0]) + 1, int(rows[-1] - rows[0]) + 1
            mid, band = int(bx + bw // 2), max(1, round(0.05 * bw))
            sub = (slice(by, by + bh), slice(max(0, mid - band), mid + band + 1))
            in_band = (components[sub] == best) & (raw[sub] > 0)
        else:
            mid, band = int(bx + bw // 2), max(1, round(0.05 * bw))
            in_band = components[by:by+bh, max(0, mid-band):mid+band+1] == best
        rows = np.flatnonzero(np.any(in_band, axis=1))
        self._center_h = float(rows[-1] - rows[0] + 1) if len(rows) else float(bh)
        return [float(x1 + bx), float(y1 + by), float(x1 + bx + bw), float(y1 + by + bh)]

    def update(self, rgb, now, yaw_rate_rad_s=0.0, fx_px=None):
        """Follow every track into this frame with a cheap color check.

        `yaw_rate_rad_s` (optional gyro, positive = nose turning right) predicts the
        horizontal image shift du = -fx * yaw_rate * dt the turn adds to every track, so
        the search window leads the target during a yaw. Track velocity stays the
        target's own image motion. `fx_px` overrides the tracker's focal length.
        """
        if rgb.shape[:2] != (self.height, self.width):
            raise ValueError("Frame size does not match the tracker")
        # Validate everything before any tracker state changes.
        yaw_rate_rad_s = float(yaw_rate_rad_s)
        if not math.isfinite(yaw_rate_rad_s):
            raise ValueError("yaw_rate_rad_s must be finite")
        if not math.isfinite(now):
            raise ValueError("now must be finite")
        fx = self.fx_px if fx_px is None else _focal_length(fx_px)
        dt = 0.0 if self.last_update is None else max(0.0, now - self.last_update)
        du = -fx * yaw_rate_rad_s * dt if yaw_rate_rad_s else 0.0
        if not (math.isfinite(dt) and math.isfinite(du)):
            raise ValueError("Yaw displacement must be finite")
        self.last_update = now
        if not self.tracks:
            return []
        windows = [self._window(track, dt, du) for track in self.tracks]
        roi_area = sum(max(0, w[0][2] - w[0][0]) * max(0, w[0][3] - w[0][1]) for w in windows)
        use_full_hsv = roi_area >= 0.5 * self.width * self.height
        source = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV) if use_full_hsv else rgb
        kept = []
        for track, (window, predicted) in zip(self.tracks, windows):
            size = max(track.box[2] - track.box[0], track.box[3] - track.box[1])
            # Allow more scale change after misses (e.g. a snap to a late, smaller box);
            # Mission still refuses to act on growth the full search has not confirmed.
            growth = self.max_growth * (1 + 0.25 * track.misses)
            box = self._hit(source, track.label, window, predicted, size, growth, is_hsv=use_full_hsv)
            if box is None:
                track.misses += 1
                track.last_miss = now
                dx, dy = track.velocity[0] * dt + du, track.velocity[1] * dt
                track.box = [track.box[0] + dx, track.box[1] + dy, track.box[2] + dx, track.box[3] + dy]
            else:
                track.center_h = self._center_h
                if self._hit_distance > self.follow_jump * max(size, 1.0):
                    track.last_miss = now  # Continuity break, not a miss: tracking goes on.
                if dt > 0:
                    (ox, oy), (nx, ny) = center(track.box), center(box)
                    a = self.alpha
                    # Remove the predicted yaw shift: velocity is the target's own motion.
                    track.velocity = (a * (nx - ox - du) / dt + (1 - a) * track.velocity[0],
                                      a * (ny - oy) / dt + (1 - a) * track.velocity[1])
                track.box, track.seen, track.misses = box, now, 0
            track.history.append((now, list(track.box)))
            if track.misses <= self.max_misses and now - track.confirmed <= self.confirm_timeout:
                kept.append(track)
        self.tracks = kept
        return self.tracks

    def _associate(self, det, frame_time, claimed, tracks=None):
        """(track, overlap, distance) for the best unclaimed same-target match, else None."""
        det_size = side(det["box"])
        dx, dy = center(det["box"])
        best, best_iou, best_distance = None, -1.0, float("inf")
        for track in self.tracks if tracks is None else tracks:
            if not same_target(track.label, det["label"]) or track.id in claimed:
                continue
            then = track.box_at(frame_time)
            overlap = iou(then, det["box"])
            tx, ty = center(then)
            distance = np.hypot(tx - dx, ty - dy)
            if overlap < 0.1 and distance > det_size:
                continue
            if (overlap, -distance) > (best_iou, -best_distance):
                best, best_iou, best_distance = track, overlap, distance
        return None if best is None else (best, best_iou, best_distance)

    def _apply(self, best, best_iou, best_distance, det, frame_time, now):
        """Fold one measured detection into the track it was associated with."""
        if frame_time < best.confirmed:
            return  # A newer search result already confirmed or corrected this track.
        det_size = side(det["box"])
        # A newer full search may revise a goal's shape; one hoop keeps one track.
        orientation = det.get("triangle_point_down")
        if best.label != det["label"] or orientation is not None:
            best.triangle_point_down = orientation
        best.label = det["label"]
        # Compare width and height separately: a box can swell along one axis only.
        ratio = max(max(a, b) / max(min(a, b), 1)
                    for a, b in zip(dims(best.box_at(frame_time)), dims(det["box"])))
        consistent = (ratio <= self.max_size_ratio
                      and (best_iou >= self.min_match_iou
                           or (det_size < 12 and best_distance <= 0.5 * det_size)))
        if consistent:
            # Keep the fresher color box only when historical geometry agrees.
            best.confirmed = frame_time
        else:
            # The classifier wins; motion from the drifting color track is unsafe.
            best.box = [float(v) for v in det["box"]]
            best.velocity, best.misses = (0.0, 0.0), 1
            best.follow_start = now
            best.confirmed = frame_time
            best.history.append((now, list(best.box)))
        best.confirmed_wh = dims(det["box"])
        best.score = float(det.get("score", best.score))

    def merge(self, detections, frame_time, now):
        """Fold in full-search detections made on the frame captured at `frame_time`.

        Rows carrying a `track_id` (ROI confirmation or a protected full-scan slot)
        confirm only that track and never start a new one. Rows with
        `geometry_measured=False` (a fallback crop classified around the track's own
        box) only refresh the confirmation time of a track that is still holding its
        live colour blob; its box and confirmed size stay as last measured.
        """
        strong = [d for d in detections if not d.get("provisional")]
        weak = [d for d in detections if d.get("provisional")] if self.provisional_hits else []
        bound = [d for d in strong if d.get("track_id") is not None]
        strong = [d for d in strong if d.get("track_id") is None]
        unmatched = []
        claimed = set()
        by_score = lambda d: -d.get("score", 0.0)  # noqa: E731
        for det in sorted(strong, key=by_score):
            if det.get("geometry_measured") is False:
                continue  # Unmeasured evidence without its originating track is meaningless.
            match = self._associate(det, frame_time, claimed)
            if match is None:
                unmatched.append(det)
                continue
            claimed.add(match[0].id)
            self._apply(*match, det, frame_time, now)
        for det in sorted(bound, key=by_score):
            track = next((t for t in self.tracks if t.id == det["track_id"]), None)
            if track is None or track.id in claimed:
                continue
            if det.get("geometry_measured") is False:
                if (same_target(track.label, det["label"]) and track.misses == 0
                        and track.confirmed <= frame_time <= track.seen):
                    claimed.add(track.id)
                    track.confirmed = frame_time
                    track.score = float(det.get("score", track.score))
                continue
            match = self._associate(det, frame_time, claimed, (track,))
            if match is not None:
                claimed.add(track.id)
                self._apply(*match, det, frame_time, now)
        if weak:
            unmatched += self._provisional(weak, frame_time, now, claimed)
        for det in unmatched:
            if len(self.tracks) >= self.max_tracks:
                break
            box = [float(v) for v in det["box"]]
            # Start where the object was; widened windows re-find it in the next frames.
            track = Track(self.next_id, det["label"], box, confirmed=frame_time, seen=frame_time,
                          score=float(det.get("score", 0.0)), misses=1, follow_start=now,
                          confirmed_wh=dims(box), center_h=box[3]-box[1],
                          triangle_point_down=det.get("triangle_point_down"))
            track.history.append((frame_time, list(box)))
            self.tracks.append(track)
            self.next_id += 1
        self._drop_duplicates()
        return self.tracks

    def _matches(self, det, box):
        overlap = iou(box, det["box"])
        (tx, ty), (dx, dy) = center(box), center(det["box"])
        size = max(side(det["box"]), 1.0)
        return overlap >= self.provisional_iou or np.hypot(tx - dx, ty - dy) <= 0.5 * size

    def _provisional(self, weak, frame_time, now, claimed):
        """Apply weak evidence; returns the detections the hysteresis promoted to new tracks.

        With refresh on, a weak detection that associates with an unclaimed track
        updates that track. Otherwise one that lies on a track is ignored (refresh off)
        or, when its track was already claimed by stronger evidence, must pass the
        hysteresis like any unmatched weak detection. Pending hits expire once the
        first hit is more than `provisional_window_s` older than the current frame.
        """
        self.pending = [p for p in self.pending if frame_time - p["first"] <= self.provisional_window_s]
        promoted = []
        for det in sorted(weak, key=lambda d: -d.get("score", 0.0)):
            if det.get("geometry_measured") is False:
                continue
            det = {k: v for k, v in det.items() if k != "provisional"}
            bound = det.get("track_id")
            tracks = [t for t in self.tracks if bound is None or t.id == bound]
            if self.provisional_refresh:
                match = self._associate(det, frame_time, claimed, tracks)
                if match is not None:
                    claimed.add(match[0].id)
                    self._apply(*match, det, frame_time, now)
                    continue
            elif self._associate(det, frame_time, set(), tracks) is not None:
                continue  # On a track: weak evidence neither refreshes it nor starts another.
            if bound is not None:
                continue  # Confirmation evidence never starts a track.
            match = next((p for p in self.pending if p["label"] == det["label"]
                          and p["last"] < frame_time and self._matches(det, p["box"])), None)
            if match is None and self.provisional_hits <= 1:
                promoted.append(det)
                continue
            if match is None:
                if not any(p["label"] == det["label"] and p["last"] == frame_time
                           and self._matches(det, p["box"]) for p in self.pending):
                    self.pending.append(dict(label=det["label"], box=list(det["box"]),
                                             first=frame_time, last=frame_time, hits=1))
                continue
            match.update(box=list(det["box"]), last=frame_time, hits=match["hits"] + 1)
            if match["hits"] >= self.provisional_hits:
                self.pending.remove(match)
                promoted.append(det)
        return promoted

    def _drop_duplicates(self):
        kept = []
        # Newest confirmation wins so a classifier correction is never discarded.
        for track in sorted(self.tracks, key=lambda t: (-t.confirmed, t.misses)):
            if all(not same_target(t.label, track.label) or iou(t.box, track.box) < 0.5
                   for t in kept):
                kept.append(track)
        self.tracks = sorted(kept, key=lambda t: t.id)


@dataclass
class MissionConfig:
    fresh_s: float = 0.8  # FAN_ON / ENTER need a full-search confirmation this recent.
    follow_s: float = 2.5
    lost_s: float = 2.0  # Send LOST (hold) this long after losing the target, then SEARCH.
    enter_commit_s: float = 3.0  # Allow time for the controller's pass-through and ejection.
    fan_size: float = 0.30  # Balloon width / frame width to trigger FAN_ON (provisional).
    enter_size: float = 0.45  # Square width / frame width; other goal widths scale this gate.
    centered: float = 0.25  # |x| and |y| limit for FAN_ON / ENTER.
    funnel_half_width_m: float = 0.18
    funnel_bottom_m: float = -0.080
    funnel_top_m: float = 0.156
    max_growth: float = 1.5  # Current side / full-search side limit for FAN_ON / ENTER.
    capture_timeout_s: float = 4.0  # Limit an unconfirmed capture attempt.
    auto_capture: bool = True
    capture_min_dwell_s: float = 1.6
    capture_confirm_s: float = 2.4
    capture_close_size: float = 0.25
    capture_miss_size: float = 0.14
    capture_miss_s: float = 1.5
    auto_score_reset: bool = True


class Mission:
    """balloon -> capture (FAN_ON) -> goal -> scored -> balloon. Emits one message per frame."""

    def __init__(self, goal_color, width=320, height=240, config=None, sizes_path=None,
                 target_sizes=None, vector=None):
        self.config = config or MissionConfig()
        self.target_sizes = (target_sizes if target_sizes is not None
                             else load_target_sizes(sizes_path))
        self.vector = vector or VectorCreator(LensModel.ideal_equidistant(width, height), self.target_sizes)
        self.last_description, self.last_cmd, self.search_dir = None, None, 0
        self.enter_at, self.enter_track_id = None, None
        self.width, self.height = width, height
        self.set_goal_color(goal_color)
        self.phase, self.fan, self.seq = "balloon", False, 0
        self.last_target_at = None
        self._clear_capture()
        self.selected_track_id = None

    def set_goal_color(self, color):
        if color not in GOAL_COLORS:
            raise ValueError(f"Goal color must be one of {GOAL_COLORS}")
        self.goal_color = color

    @property
    def search_phase(self):
        return self.phase

    def _enter(self, phase):
        self.phase, self.last_target_at = phase, None
        self.last_description, self.last_cmd, self.search_dir = None, None, 0
        self.enter_at, self.enter_track_id = None, None
        self._clear_capture()

    def _clear_capture(self):
        self.capture_started = None
        self.capture_track_id = self.capture_label = None
        self.capture_last_close_at = self.capture_miss_since = None

    def _observe_capture(self, track, target, now):
        c = self.config
        if now > self.capture_started + c.capture_timeout_s:
            self.capture_failed()
            return
        if track is None:
            self.capture_miss_since = None
        else:
            width = (track.box[2] - track.box[0]) / self.width
            close = (track.id == self.capture_track_id and width >= c.capture_close_size
                     and self.freshness(target, track))
            self.capture_last_close_at = now if close else None
            if width >= c.capture_miss_size:
                self.capture_miss_since = None
            elif self.capture_miss_since is None:
                self.capture_miss_since = now

        if (self.capture_last_close_at is not None
                and now >= self.capture_started + c.capture_min_dwell_s
                and (track is None or now >= self.capture_started + c.capture_confirm_s)):
            self.captured()
        elif ((self.capture_miss_since is not None
               and now >= self.capture_miss_since + c.capture_miss_s)
              or now >= self.capture_started + c.capture_timeout_s):
            self.capture_failed()

    def captured(self):
        if self.phase in ("balloon", "capture"):
            self.fan = True
            self._enter("goal")

    def capture_failed(self):
        self.fan = False
        self._enter("balloon")

    def scored(self):
        if self.phase == "goal":
            self.fan = False
            self._enter("balloon")

    def describe(self, track, now):
        x1, y1, x2, y2 = track.box
        cx, cy = center(track.box)
        # Centre-line height corrects fisheye/yaw bending by a modest fraction; far less
        # than the box means the column missed part of a hollow frame, so use the box.
        height = track.center_h
        if height is None or height < MIN_CENTER_FRACTION * (y2 - y1):
            height = None
        size = self.target_sizes.get(track.label, {})
        if track.label in BALLOON_LABELS and size.get("height_m"):
            # A specular highlight on top drops out of the colour mask, so the
            # balloon's vertical extent reads short. Its width, scaled to height
            # by the measured shape, is the steadier cue: take the larger.
            height = max(height or 0.0, y2 - y1, (x2 - x1) * size["height_m"] / size["width_m"])
        orientation = track.triangle_point_down
        if orientation is None:
            vector = self.vector.vector_for(track.label, track.box, height)
        else:
            vector = self.vector.vector_for(track.label, track.box, height,
                                            triangle_point_down=orientation)
        vector = vector or {}
        return dict(**{k: round(vector[k], digits) if k in vector else None
                       for k, digits in (("yaw_deg", 1), ("elev_m", 2), ("travel_m", 2))},
                    label=track.label,
                    x=round(2 * cx / self.width - 1, 3), y=round(2 * cy / self.height - 1, 3),
                    size=round((x2 - x1) / self.width, 3),
                    age_ms=int(max(0.0, now - track.confirmed) * 1000),
                    seen_ms=int(max(0.0, now - track.seen) * 1000),
                    follow=(now - track.confirmed > self.config.fresh_s
                            and self.freshness({"age_ms": int(max(0, now-track.confirmed)*1000)}, track)))

    def freshness(self, target, track):
        age = target["age_ms"]
        recent = age <= self.config.fresh_s * 1000
        followed = (age <= self.config.follow_s * 1000 and track.misses == 0
                    and track.last_miss <= track.confirmed
                    and track.follow_start <= track.confirmed)
        return recent or followed

    def _ready(self, target, track, size_limit=None, range_limit=None):
        c = self.config
        # A color box swollen past what the full search measured may be clutter.
        grown = all(now <= c.max_growth * then for now, then in zip(dims(track.box), track.confirmed_wh))
        if range_limit is not None:
            # Goals: the same yaw-tolerant range proxy that picks the nearest hoop.
            near = relative_range(track.label, track.box, self.target_sizes) <= range_limit
        else:
            # Use the measured width, not the rounded telemetry value, at the size gate.
            near = (track.box[2] - track.box[0]) / self.width >= size_limit
        if not (grown and self.freshness(target, track) and near):
            return False
        if getattr(self.vector, "mount", None) is None:
            return abs(target["x"]) <= c.centered and abs(target["y"]) <= c.centered
        yaw, up, travel = (target[key] for key in ("yaw_deg", "elev_m", "travel_m"))
        if yaw is None or up is None or travel is None:
            return False
        distance = travel - self.vector.PASS_THROUGH_MARGIN_M
        right = math.sin(math.radians(yaw)) * distance
        if distance <= 0.0 or abs(right) > c.funnel_half_width_m:
            return False
        if range_limit is None:
            return c.funnel_bottom_m <= up <= c.funnel_top_m
        # The estimated goal opening must meet the forward funnel envelope.
        return abs(up) <= (c.funnel_top_m - c.funnel_bottom_m) / 2

    def _best(self, tracks, labels, now):
        found = [t for t in tracks if t.label in labels and t.misses == 0]
        if not found:
            return None
        if self.phase == "goal":
            return min(found, key=lambda t: (relative_range(t.label, t.box, self.target_sizes),
                                             -t.confirmed))
        # Balloons share a physical size: biggest first, then newest confirmation.
        return max(found, key=lambda t: (t.box[2] - t.box[0], t.confirmed))

    def _committed(self, now):
        return self.enter_at is not None and now < self.enter_at + self.config.enter_commit_s

    def step(self, tracks, now):
        c = self.config
        cmd, target = None, None
        self.selected_track_id = None
        if (self.phase == "goal" and c.auto_score_reset
                and self.enter_at is not None and not self._committed(now)):
            self.scored()
            tracks = ()
        if self.phase in ("balloon", "capture"):
            if self.phase == "capture" and c.auto_capture:
                active = next((t for t in tracks if t.id == self.capture_track_id and t.misses == 0), None)
                track = active or self._best(tracks, (self.capture_label,), now)
            else:
                track = self._best(tracks, BALLOON_LABELS, now)
            target = self.describe(track, now) if track else None
            self.selected_track_id = track.id if track else None
            if self.phase == "capture":
                if c.auto_capture:
                    self._observe_capture(track, target, now)
                    if self.phase == "capture":
                        cmd = "FAN_ON"
                    else:
                        self.selected_track_id, target = None, None
                elif now > self.capture_started + c.capture_timeout_s:
                    self.capture_failed()
                    self.selected_track_id, target = None, None
                elif target and self._ready(target, track, c.fan_size):
                    cmd = "FAN_ON"
            elif target and self._ready(target, track, c.fan_size):
                self._enter("capture")
                self.fan, self.capture_started, cmd = True, now, "FAN_ON"
                self.capture_track_id, self.capture_label = track.id, track.label
                if (track.box[2] - track.box[0]) / self.width >= c.capture_close_size:
                    self.capture_last_close_at = now
        else:
            committed = self._committed(now)
            # A pass-through stays bound to the hoop that passed the gate.
            held = next((t for t in tracks if t.id == self.enter_track_id and t.misses == 0),
                        None) if committed else None
            ours = held if committed else self._best(tracks, LABELS_BY_COLOR[self.goal_color], now)
            if ours:
                self.selected_track_id = ours.id
                target = self.describe(ours, now)
                if not committed or not c.auto_score_reset:
                    # Every shape uses the range where a square spans enter_size of the frame.
                    range_limit = (self.target_sizes[f"{self.goal_color}_square"]["width_m"]
                                   / (c.enter_size * self.width))
                    if self._ready(target, ours, range_limit=range_limit):
                        self.enter_at, self.enter_track_id, committed = now, ours.id, True
                cmd = "ENTER" if committed else "TRACK"
            # A missing committed hoop keeps its frozen ENTER below.
            if target is None and not committed:
                selected = self._best(tracks, tuple(label for label in GOAL_LABELS
                                      if label not in LABELS_BY_COLOR[self.goal_color]), now)
                if selected:
                    self.selected_track_id = selected.id
                    target, cmd = self.describe(selected, now), "AVOID"
        if cmd is None:
            if target:
                cmd = "TRACK"
            elif self.last_target_at is not None and now - self.last_target_at < c.lost_s:
                cmd = "LOST"
            else:
                cmd = "SEARCH"
        lost_ms = None
        if target and cmd != "AVOID":
            self.last_target_at = now
            self.last_description = dict(target)
            self.last_cmd = cmd
            self.search_dir = 0
        elif target is None and self.last_target_at is not None:
            elapsed = now - self.last_target_at
            lost_ms = int(max(0, elapsed) * 1000)
            yaw = (self.last_description or {}).get('yaw_deg')
            self.search_dir = (1 if yaw > 0 else -1) if yaw is not None and abs(yaw) >= 2 else 0
            if self._committed(now):
                cmd = 'ENTER'
            if cmd in ('LOST', 'ENTER'):
                # Frozen sighting: it ages with the loss and is never "followed".
                target = dict(self.last_description, follow=False)
                for key in ('age_ms', 'seen_ms'):
                    if target.get(key) is not None:
                        target[key] += lost_ms
        self.seq += 1
        return dict(v=PROTOCOL_VERSION, seq=self.seq, t_ms=int(now * 1000), phase=self.phase,
                    goal_color=self.goal_color, cmd=cmd, fan=self.fan, target=target,
                    lost_ms=lost_ms, search_dir=self.search_dir)


def encode(message):
    """One compact JSON line, the wire format for the ESP32 link."""
    if message["cmd"] not in COMMANDS:
        raise ValueError("Unknown command")
    return json.dumps(message, separators=(",", ":")) + "\n"


def encode_v2(message):
    """Compact ESP32 guidance. t_ms - lost_ms is the frozen sighting time;
    the receiver can subtract its IMU yaw change since that sighting.
    """
    if message['cmd'] not in COMMANDS:
        raise ValueError('Unknown command')
    target = message.get('target') or {}
    if message['cmd'] == 'SEARCH':
        target = {}
    packet = dict(v=2, **{k: message[k] for k in
                          ('seq', 't_ms', 'cmd', 'phase', 'goal_color', 'fan')})
    packet.update({k: target.get(k) for k in ('label', 'yaw_deg', 'elev_m', 'travel_m', 'age_ms')})
    packet.update(lost_ms=message.get('lost_ms'), search_dir=message.get('search_dir', 0))
    return json.dumps(packet, separators=(',', ':'), allow_nan=False) + '\n'


def crc8(data):
    """CRC-8, polynomial 0x07, initial value zero."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 128 else 0)) & 255
    return crc


def encode_i2c(message):
    """Fixed 20-byte little-endian guidance packet (no I2C register prefix).
    Offset/type: 0 u8 magic D7; 1 u8 version 2; 2 u16 sequence;
    4 u8 COMMANDS index; 5 u8 PHASES index; 6 u8 LABELS index (FF none);
    7 u8 flags: bit0 fan, bit1 yellow goal, bit2 target, bit3 follow freshness;
    8 i16 yaw centidegrees (+right); 10 i16 elevation cm (+climb);
    12 u16 travel cm (FFFF none); 14 u16 age ms; 16 u16 lost ms;
    18 i8 search direction; 19 u8 CRC-8 over bytes 0..18 (poly 07, init 00).
    Age/lost saturate at FFFE; absent times also use FFFE. Other numbers
    saturate to their field range. Enum order is defined by the module tuples.
    """
    def number(value, low, high, scale=1):
        try:
            value = float(value) * scale
            if math.isnan(value):
                return low if low >= 0 else 0
            return int(max(low, min(high, round(value) if math.isfinite(value) else value)))
        except (TypeError, ValueError, OverflowError):
            return low if low >= 0 else 0
    def index(values, value, default=0):
        return values.index(value) if value in values else default
    target = (message.get("target") or {}) if message.get("cmd") != "SEARCH" else {}
    flags = (bool(message.get("fan")) | (int(message.get("goal_color") == "yellow") << 1)
             | (int(bool(target)) << 2) | (int(bool(target.get("follow"))) << 3))
    travel = target.get("travel_m")
    body = struct.pack("<BBHBBBBhhHHHb", 0xD7, 2,
        number(message.get("seq"), 0, 65535), index(COMMANDS, message.get("cmd")),
        index(PHASES, message.get("phase")), index(LABELS, target.get("label"), 255), flags,
        number(target.get("yaw_deg"), -32768, 32767, 100),
        number(target.get("elev_m"), -32768, 32767, 100),
        65535 if travel is None else number(travel, 0, 65534, 100),
        number(target.get("age_ms", 65534), 0, 65534),
        number(message.get("lost_ms") if message.get("lost_ms") is not None else 65534, 0, 65534),
        number(message.get("search_dir"), -1, 1))
    return body + bytes([crc8(body)])


def decode_i2c(packet):
    """Validate and decode a guidance packet; invalid input raises ValueError."""
    if len(packet) != 20 or packet[:2] != b"\xd7\x02" or crc8(packet[:-1]) != packet[-1]:
        raise ValueError("Invalid guidance packet")
    _, _, seq, cmd, phase, label, flags, yaw, elev, travel, age, lost, direction = struct.unpack("<BBHBBBBhhHHHb", packet[:-1])
    if cmd >= len(COMMANDS) or phase >= len(PHASES) or (label != 255 and label >= len(LABELS)):
        raise ValueError("Invalid guidance enum")
    return dict(seq=seq, cmd=COMMANDS[cmd], phase=PHASES[phase],
                label=None if label == 255 else LABELS[label], flags=flags,
                fan=bool(flags & 1), goal_color="yellow" if flags & 2 else "orange",
                follow=bool(flags & 8), yaw_deg=yaw/100, elev_m=elev/100,
                travel_m=None if travel == 65535 else travel/100,
                age_ms=age, lost_ms=lost, search_dir=direction)
