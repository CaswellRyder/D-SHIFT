"""Colour/geometry proposals for all hoops, confirmed by the seven-class crop model.

The historical module and square search names remain importable for callers.
Geometry thresholds describe complete silhouettes, not calibrated flight limits.
"""

import math
import time

import cv2
import numpy as np

from .vision import HSV_RANGES, mask_roi, roi_contours
from .goal_evidence import CLASSES, SHAPES, goal_evidence

GOAL_COLORS = ("orange", "yellow")  # Index matches the goal color_masks order.
SQUARE_LABELS = {"orange": "orange_square", "yellow": "yellow_square"}
GOAL_LABELS = tuple(f"{color}_{shape}" for color in GOAL_COLORS for shape in SHAPES)
LABELS_BY_COLOR = {color: tuple(f"{color}_{shape}" for shape in SHAPES) for color in GOAL_COLORS}
MIN_SIDE = 8
ASPECT_LIMITS = {"square": (1 / 1.8, 1.8), "circle": (0.6, 1.65),
                 "triangle": (0.6, 1.8)}  # Point-down triangle is nominally 1.15 w/h.
CORNER_EPS = 0.035  # Retains >=6 corners on circles, three on a triangle.
MIN_FILL = 0.65  # Hull area / min-area rectangle; triangles sit near 0.5.
# Thick frames and blur clip a far triangle's tips, so its hull often simplifies to 4-6
# corners. Test against the smallest enclosing triangle instead of a corner count:
# a triangle fills ~1.0 of it, a circle ~0.60 and a square ~0.50. Bounding-rectangle fill
# rises from 0.5 toward 0.7 as the frame thickens and blurs.
TRIANGLE_FILL = (0.40, 0.75)
MIN_TRIANGLE_RATIO = 0.80
MAX_TIP_GAP = 0.30  # Enclosing-vertex distance from the hull, fraction of mean side; far lab tips reach ~0.22.
MIN_CIRCULARITY = 0.82
MAX_PARALLEL_SINE = 0.25  # Opposite edge directions differ by at most ~14.5 degrees.
MIN_OPPOSITE_RATIO = 0.65
HOLLOW = 0.02  # A visible opening; hollow contours are classified first.
# Nominal outer width/height (m) from the DTR rules, used only to rank proposals by range
# before the crop budget; flight ranking reads configs/target_sizes.json.
NOMINAL_SIZES = {"circle": (1.130, 1.130), "square": (1.168, 1.168), "triangle": (1.613, 1.397)}
SMALL_SIDE = 16  # Rasterized circles and squares this small cannot be told apart reliably.
DEFAULT_MAX_CROPS = 4
DEFAULT_THRESHOLD = 0.8
DEFAULT_COLOR_THRESHOLD = 0.8


def order_corners(points):
    """Top-left, top-right, bottom-right, bottom-left in image coordinates."""
    points = np.asarray(points, np.float32).reshape(4, 2)
    total, diff = points.sum(1), points[:, 1] - points[:, 0]
    return [points[np.argmin(total)], points[np.argmin(diff)],
            points[np.argmax(total)], points[np.argmax(diff)]]


_CLOSE_SIZE = 3
_ORANGE_WRAP = (np.array((170, 45, 30), np.uint8), np.array((179, 255, 255), np.uint8))
_GOAL_BOUNDS = [(np.array(lo, np.uint8), np.array(hi, np.uint8)) for lo, hi in HSV_RANGES["goal"]]
_COARSE_ASPECT_MIN = min(lo for lo, _ in ASPECT_LIMITS.values())
_COARSE_ASPECT_MAX = max(hi for _, hi in ASPECT_LIMITS.values())


def shape_hint(hull):
    """Return shape and cyclic hull corners, rejecting fragments/trapezoids."""
    area, perimeter = cv2.contourArea(hull), cv2.arcLength(hull, True)
    _, (rw, rh), _ = cv2.minAreaRect(hull)
    if min(area, perimeter, rw, rh) <= 0:
        return None, None
    fill = area / (rw * rh)
    if TRIANGLE_FILL[0] <= fill <= TRIANGLE_FILL[1]:
        triangle_area, triangle = cv2.minEnclosingTriangle(hull.astype(np.float32))
        if triangle_area > 0 and area / triangle_area >= MIN_TRIANGLE_RATIO:
            triangle = triangle.reshape(-1, 2)
            p0, p1, p2 = triangle[0], triangle[1], triangle[2]
            side = (math.hypot(float(p1[0] - p0[0]), float(p1[1] - p0[1]))
                    + math.hypot(float(p2[0] - p1[0]), float(p2[1] - p1[1]))
                    + math.hypot(float(p0[0] - p2[0]), float(p0[1] - p2[1]))) / 3.0
            # Clipped tips stay near the enclosing vertex; a trapezoid's missing apex does not.
            gaps = [-cv2.pointPolygonTest(hull, (float(x), float(y)), True) for x, y in triangle]
            if max(gaps) <= MAX_TIP_GAP * side:
                return "triangle", triangle
    corners = cv2.approxPolyDP(hull, CORNER_EPS * perimeter, True).reshape(-1, 2)
    if len(corners) == 4 and fill >= MIN_FILL and max(rw / rh, rh / rw) <= 1.8:
        # Cyclic order avoids duplicate vertices from sum/difference corner ordering.
        c = [(float(pt[0]), float(pt[1])) for pt in corners]
        edges = [(c[(i + 1) & 3][0] - c[i][0], c[(i + 1) & 3][1] - c[i][1]) for i in range(4)]
        lengths = [math.hypot(ex, ey) for ex, ey in edges]
        for i in (0, 1):
            ax, ay = edges[i]
            bx, by = edges[i + 2]
            la, lb = lengths[i], lengths[i + 2]
            sine = abs(ax * by - ay * bx) / (la * lb)
            ratio = min(la, lb) / max(la, lb)
            if sine > MAX_PARALLEL_SINE or ratio < MIN_OPPOSITE_RATIO:
                return None, None
        return "square", corners
    if len(corners) >= 6 and fill >= MIN_FILL and 4 * np.pi * area / perimeter**2 >= MIN_CIRCULARITY:
        return "circle", corners
    return None, None


def goal_color_masks(rgb, colors=GOAL_COLORS):
    """The goal "v2" colour_masks, computed only for the requested colours.

    Returns one mask per GOAL_COLORS entry, None for colours not requested.
    """
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    masks = []
    for color, (lo, hi) in zip(GOAL_COLORS, _GOAL_BOUNDS):
        if color not in colors:
            masks.append(None)
            continue
        mask = cv2.inRange(hsv, lo, hi)
        if color == "orange":
            mask |= cv2.inRange(hsv, *_ORANGE_WRAP)  # Orange also wraps through red hues.
        masks.append(mask)
    return masks


def goal_candidates(rgb, colors=GOAL_COLORS):
    """Outer contours in the requested colours: hollow, then nearest, alternating colours."""
    unknown = set(colors) - set(GOAL_COLORS)
    if unknown or not colors:
        raise ValueError(f"Goal colors must be drawn from {GOAL_COLORS}")
    height, width = rgb.shape[:2]
    found = []
    for color, raw in zip(GOAL_COLORS, goal_color_masks(rgb, colors)):
        if raw is None:
            continue
        # Close and trace only around the foreground; bit-identical to a full-frame pass.
        roi = mask_roi(raw, _CLOSE_SIZE)
        if roi is None:
            continue
        contours, hierarchy = roi_contours(raw, _CLOSE_SIZE, cv2.RETR_CCOMP, roi)
        if hierarchy is None:
            continue
        hierarchy = hierarchy[0]
        # Holes are read from their parent below; only outer contours are candidates.
        for i in np.flatnonzero(hierarchy[:, 3] == -1).tolist():
            contour = contours[i]
            x, y, w, h = cv2.boundingRect(contour)
            if min(w, h) < MIN_SIDE:
                continue
            if w * h > 0.75 * width * height:
                continue
            aspect = w / h
            if not _COARSE_ASPECT_MIN <= aspect <= _COARSE_ASPECT_MAX:
                continue
            hull = cv2.convexHull(contour)
            hull_area = cv2.contourArea(hull)
            if hull_area <= 0:
                continue
            shape, corners = shape_hint(hull)
            if shape is None or not ASPECT_LIMITS[shape][0] <= aspect <= ASPECT_LIMITS[shape][1]:
                continue
            hole, child = 0.0, hierarchy[i][2]
            while child != -1:
                hole, child = max(hole, cv2.contourArea(contours[child])), hierarchy[child][0]
            pad = int(max(w, h) * 0.12)  # Same crop padding the goal model was trained on.
            # Small round/square blobs are ambiguous; let confident model evidence decide.
            shapes = (("circle", "square") if max(w, h) < SMALL_SIDE and shape != "triangle"
                      else (shape,))
            found.append(dict(
                box=[x, y, x + w, y + h],
                crop_box=[max(0, x - pad), max(0, y - pad),
                          min(width, x + w + pad), min(height, y + h + pad)],
                color=color,
                shape=shape,
                shapes=shapes,
                range_proxy=min(NOMINAL_SIZES[shape][0] / w, NOMINAL_SIZES[shape][1] / h),
                corners=corners.astype(float).tolist(),
                hollow=hole / hull_area,
                area=float(hull_area),
            ))
    # Hollow first, then nearest by physical size, alternating colours so the crop budget
    # covers both our goals and the opponent's.
    found.sort(key=lambda c: (c["hollow"] < HOLLOW, c["range_proxy"]))
    queues = [[c for c in found if c["color"] == color] for color in GOAL_COLORS]
    ordered = []
    while any(queues):
        for queue in queues:
            if queue:
                ordered.append(queue.pop(0))
    return ordered


def validate_goal_model(metadata):
    classes = (metadata or {}).get("classes", ())
    if (metadata or {}).get("task") != "goal" or len(classes) != 7 or set(classes) != set(CLASSES):
        raise ValueError("Goal search requires the seven-class goal model")


def _triangle_point_down(candidate, solid_max_side=None):
    """True/False for a clear apex below/above the base; None when unclear.

    Solid (non-hollow) triangles are left unflipped: near, they are usually clutter. With
    `solid_max_side` set, solid triangles no larger than that many pixels are oriented
    too, since a distant hoop's opening blurs shut (opt-in; see wave-1 ablation D).
    """
    if candidate["shape"] != "triangle":
        return None
    if candidate["hollow"] < HOLLOW:
        x1, y1, x2, y2 = candidate["box"]
        if solid_max_side is None or max(x2 - x1, y2 - y1) > solid_max_side:
            return None
    # A clear apex lies above or below the more level base and between its ends.
    (top_x, top_y), (mid_x, mid_y), (bottom_x, bottom_y) = sorted(
        candidate["corners"], key=lambda point: point[1])
    upper_gap, lower_gap = mid_y - top_y, bottom_y - mid_y
    if upper_gap > 1.5 * lower_gap and min(mid_x, bottom_x) < top_x < max(mid_x, bottom_x):
        return False
    if lower_gap > 1.5 * upper_gap and min(top_x, mid_x) < bottom_x < max(top_x, mid_x):
        return True
    return None


def find_goals(rgb, predictor, colors=GOAL_COLORS, threshold=DEFAULT_THRESHOLD,
                 max_crops=DEFAULT_MAX_CROPS, color_threshold=DEFAULT_COLOR_THRESHOLD,
                 solid_triangle_max_side=None):
    """Confirm matching shape and conditional colour evidence. Observational only.

    `solid_triangle_max_side` (px, default off) lets small solid triangles be flipped to
    the model's point-down view like hollow ones; see _triangle_point_down.
    """
    validate_goal_model(predictor.metadata)
    if not np.isfinite(threshold) or not 0.5 < threshold <= 1:
        raise ValueError("Invalid shape threshold")
    if not isinstance(max_crops, int) or isinstance(max_crops, bool) or max_crops < 0:
        raise ValueError("max_crops must be a nonnegative integer")
    if not np.isfinite(color_threshold) or not 0.5 <= color_threshold <= 1:
        raise ValueError("Invalid colour threshold")
    if solid_triangle_max_side is not None and not (
            np.isfinite(solid_triangle_max_side) and solid_triangle_max_side > 0):
        raise ValueError("solid_triangle_max_side must be a positive pixel size")
    classes = predictor.metadata["classes"]
    start = time.perf_counter()
    candidates = goal_candidates(rgb, colors)[:max_crops]
    searched = time.perf_counter()
    orientations = [_triangle_point_down(candidate, solid_triangle_max_side)
                    for candidate in candidates]
    crops = []
    for candidate, point_down in zip(candidates, orientations):
        x1, y1, x2, y2 = candidate["crop_box"]
        crop = rgb[y1:y2, x1:x2]
        # Confirm using the model's point-down view while keeping frame coordinates.
        crops.append(cv2.flip(crop, 0) if point_down is False else crop)
    results = (predictor.predict_many(crops) if hasattr(predictor, "predict_many")
               else [predictor.predict(crop) for crop in crops])
    classified = time.perf_counter()
    height, width = rgb.shape[:2]
    detections = []
    for candidate, result, point_down in zip(candidates, results, orientations):
        cached_ev = result.get("goal_evidence")
        evidence = (cached_ev if cached_ev is not None and cached_ev.get("threshold") == threshold
                    else goal_evidence(result["scores"], classes, threshold))
        shape, shape_score = evidence["shape"], evidence["shape_score"]
        scores = evidence["color_scores_given_shape"]
        color = max(scores, key=scores.get)
        color_score = scores[color]
        if (shape not in candidate["shapes"] or color_score < color_threshold
                or color not in colors or color != candidate["color"]):
            continue
        x1, y1, x2, y2 = candidate["box"]
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        detection = dict(
            candidate, label=f"{color}_{shape}", color=color,
            score=float(shape_score), color_score=float(color_score),
            center_normalized=[float(2 * cx / width - 1), float(2 * cy / height - 1)],
            size_px=float(max(x2 - x1, y2 - y1)),
        )
        if point_down is not None:
            detection["triangle_point_down"] = point_down
        detections.append(detection)
    return dict(
        detections=detections,
        neural_calls=len(crops),
        search_ms=(searched - start) * 1000,
        inference_ms=(classified - searched) * 1000,
        processing_ms=(time.perf_counter() - start) * 1000,
    )


# Legacy names now search all goal shapes. Flight callers use the explicit names.
square_candidates = goal_candidates
find_squares = find_goals
