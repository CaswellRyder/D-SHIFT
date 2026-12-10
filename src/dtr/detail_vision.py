"""Experimental low-resolution search with original-detail crop verification.

Retains the same candidate geometry/budget. Cannot recover missing candidates.
No camera or actuation. Not enabled by default in any existing application.
"""
import time

import cv2
import numpy as np

from .vision import proposals, suppress_duplicates, validate_model_profile


def validate_rgb(rgb):
    if (not isinstance(rgb, np.ndarray) or rgb.dtype != np.uint8 or rgb.ndim != 3
            or rgb.shape[2] != 3 or min(rgb.shape[:2]) < 8):
        raise ValueError("Expected HWC RGB uint8 image of at least 8x8")


def map_box(box, scale, shape):
    sx, sy = scale
    height, width = shape[:2]
    left, top, right, bottom = box
    return [max(0, int(np.floor(left*sx))), max(0, int(np.floor(top*sy))),
            min(width, int(np.ceil(right*sx))), min(height, int(np.ceil(bottom*sy)))]


def observe_detail(rgb, predictor, scan_rgb=None, scan_size=(320,240), limit=12,
                   profile="balloon_components", duplicate_policy="nested"):
    """Boxes use SOURCE pixels; normalized centers remain resolution independent.

    An optional scan_rgb must be the same frame/FOV as rgb (caller responsibility).
    This allows synchronized camera streams and exact frozen-proposal ablations.
    If omitted, search image is resized locally and its cost is included in timing.
    """
    validate_model_profile(predictor.metadata, profile)
    start = time.perf_counter()
    validate_rgb(rgb)
    if scan_rgb is None:
        if len(scan_size) != 2 or min(scan_size) < 8:
            raise ValueError("Invalid scan size")
        scan_rgb = cv2.resize(rgb, scan_size)
    validate_rgb(scan_rgb)
    height, width = rgb.shape[:2]
    sh, sw = scan_rgb.shape[:2]
    if sh > height or sw > width:
        raise ValueError("Detail source must not be smaller than search image")
    scale = (width/sw, height/sh)
    candidates = proposals(scan_rgb, predictor.metadata["task"], limit=limit, profile=profile)
    mapped = [dict(c, scan_box=c["box"], scan_crop_box=c["crop_box"],
                   box=map_box(c["box"], scale, rgb.shape),
                   crop_box=map_box(c["crop_box"], scale, rgb.shape),
                   area=c["area"]*scale[0]*scale[1]) for c in candidates]
    crops = [rgb[c["crop_box"][1]:c["crop_box"][3], c["crop_box"][0]:c["crop_box"][2]]
             for c in mapped]
    results = (predictor.predict_many(crops) if hasattr(predictor, "predict_many")
               else [predictor.predict(crop) for crop in crops])
    found = []
    for candidate, result in zip(mapped, results):
        left, top, right, bottom = candidate["box"]
        found.append(dict(candidate, **result,
                          center_normalized=[(left+right)/width-1, (top+bottom)/height-1]))
    observations = suppress_duplicates(found, duplicate_policy)
    return dict(observations=observations, accepted_count=sum(r["accepted"] for r in observations),
                suppressed_count=sum(r["suppressed"] for r in observations),
                coordinate_space="source_pixels", image_size=[width,height], scan_size=[sw,sh],
                proposal_profile=profile, duplicate_policy=duplicate_policy,
                processing_ms=(time.perf_counter()-start)*1000,
                flight_commands=None, deployment_approved=False)


# ---------------------------------------------------------------------------------------
# Multi-resolution v2: scale-adapted proposals, foveated bands, rotating sparse tiles,
# coarse-to-fine re-verification and a dual-stream (main + lores) frame contract.
#
# Conventions. `scale` is SOURCE pixels per CANONICAL pixel; the canonical frame is the
# 320x240 search image the flight tracker uses (scale 2.0 for a 640x480 detail frame).
# Every detection carries `box` in source pixels and `canonical_box` in canonical pixels.
# Pixel thresholds tuned at 320x240 (minimum sides, close kernels, areas) are scaled
# with the image so a 640x480 search sees the same physical geometry, not 2x-smaller
# thresholds. At scale 1.0 with no region these reproduce the production search exactly
# (tested against goal_square.goal_candidates / find_goals and vision.proposals).
# Observational only: nothing here commands flight.

from dataclasses import dataclass  # noqa: E402

from .goal_evidence import goal_evidence  # noqa: E402
from .goal_square import (  # noqa: E402
    ASPECT_LIMITS, DEFAULT_COLOR_THRESHOLD, DEFAULT_THRESHOLD, GOAL_COLORS, HOLLOW,
    MIN_SIDE, NOMINAL_SIZES, SMALL_SIDE, _COARSE_ASPECT_MAX, _COARSE_ASPECT_MIN,
    _triangle_point_down, goal_color_masks, shape_hint, validate_goal_model,
)
from .tracking import iou  # noqa: E402
from .vision import (  # noqa: E402
    BALLOON_MAX_ASPECT, BALLOON_MIN_COMPACTNESS, BALLOON_MIN_SIDE, GREEN_PURPLE_HSV,
    GREEN_PURPLE_PROFILE, box_chroma, mask_roi,
)

CANONICAL_SIZE = (320, 240)
MAX_SCALE = 8.0  # 2560x1920 detail over a 320x240 scan; bounds every scaled threshold.
MAX_KERNEL = 1 + 2 * int(MAX_SCALE * 4 + 0.5)  # Largest close any ScaleParams can ask for.
MIN_REGION = 4  # Smallest search region side, in pixels.
_KERNELS = {}


def scaled_kernel(kernel, scale):
    """Odd close kernel bridging gaps `scale` times wider: a k x k close bridges k-1 px."""
    if kernel <= 1:
        return 1
    return 1 + 2 * max(1, int((kernel - 1) / 2 * scale + 0.5))


def _kernel(size):
    # The cache holds at most MAX_KERNEL // 2 small arrays: sizes are bounded here.
    if not isinstance(size, int) or not 1 <= size <= MAX_KERNEL:
        raise ValueError(f"Close kernel must be an integer from 1 to {MAX_KERNEL}")
    if size not in _KERNELS:
        _KERNELS[size] = np.ones((size, size), np.uint8)
    return _KERNELS[size]


def _nonnegative_int(value, name):
    if not isinstance(value, int) or isinstance(value, bool) or value < 0:
        raise ValueError(f"{name} must be a nonnegative integer")
    return value


def _positive_size(value, name):
    if value is not None and not (np.isfinite(value) and value > 0):
        raise ValueError(f"{name} must be a positive pixel size")
    return value


def _validate_crop_boxes(candidates, shape):
    """Every crop_box is an in-image, nonempty integer box (checked before inference)."""
    height, width = shape[:2]
    for candidate in candidates:
        box = candidate.get("crop_box")
        if (not isinstance(box, (list, tuple)) or len(box) != 4
                or not all(isinstance(v, (int, np.integer)) and not isinstance(v, bool) for v in box)):
            raise ValueError("crop_box must be four integers")
        x1, y1, x2, y2 = box
        if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
            raise ValueError("crop_box must be a nonempty box inside the image")


def _validate_masks(masks, count, shape):
    if not isinstance(masks, (list, tuple)) or len(masks) != count:
        raise ValueError(f"Expected {count} masks")
    for mask in masks:
        if mask is not None and (not isinstance(mask, np.ndarray) or mask.dtype != np.uint8
                                 or mask.shape != shape):
            raise ValueError(f"Masks must be uint8 arrays of shape {shape}")


@dataclass(frozen=True)
class ScaleParams:
    """320x240-tuned proposal thresholds expressed at another image scale."""

    scale: float = 1.0
    goal_min_side: float = MIN_SIDE
    goal_small_side: float = SMALL_SIDE
    goal_close: int = 3
    balloon_min_dim: float = 4
    balloon_min_side: float = BALLOON_MIN_SIDE
    balloon_min_area: float = 6
    balloon_close: int = 3

    @classmethod
    def for_scale(cls, scale):
        scale = float(scale)
        if not np.isfinite(scale) or not 0 < scale <= MAX_SCALE:
            raise ValueError(f"scale must be a positive number no larger than {MAX_SCALE}")
        if scale == 1.0:
            return cls()
        return cls(scale=scale, goal_min_side=MIN_SIDE * scale, goal_small_side=SMALL_SIDE * scale,
                   goal_close=scaled_kernel(3, scale), balloon_min_dim=4 * scale,
                   balloon_min_side=BALLOON_MIN_SIDE * scale, balloon_min_area=6 * scale * scale,
                   balloon_close=scaled_kernel(3, scale))


def _region(rgb, region):
    height, width = rgb.shape[:2]
    if region is None:
        return 0, 0, width, height
    if len(region) != 4 or not all(np.isfinite(v) for v in region):
        raise ValueError("Search region must be four finite numbers")
    x1, y1, x2, y2 = (int(round(v)) for v in region)
    x1, y1 = max(0, x1), max(0, y1)
    x2, y2 = min(width, x2), min(height, y2)
    if x2 - x1 < MIN_REGION or y2 - y1 < MIN_REGION:
        raise ValueError(f"Search region must be at least {MIN_REGION}x{MIN_REGION} pixels inside the image")
    return x1, y1, x2, y2


def _closed_contours(raw, kernel, retrieval, roi, offset):
    x1, y1, x2, y2 = roi
    mask = raw[y1:y2, x1:x2]
    if kernel != 1:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _kernel(kernel))
    return cv2.findContours(mask, retrieval, cv2.CHAIN_APPROX_SIMPLE,
                            offset=(x1 + offset[0], y1 + offset[1]))


def _crop_box(x, y, w, h, width, height):
    pad = int(max(w, h) * 0.12)  # Same crop padding both crop models were trained on.
    return [max(0, x - pad), max(0, y - pad), min(width, x + w + pad), min(height, y + h + pad)]


def _canonical(box, scale):
    return [float(v) / scale for v in box]


def goal_candidates_scaled(rgb, scale=1.0, colors=GOAL_COLORS, region=None, masks=None,
                           frame_area=None):
    """goal_square.goal_candidates with 320x240 thresholds scaled to this image.

    `region` (x1, y1, x2, y2) searches only that window of `rgb` (a foveated band, a
    sparse tile or a local ROI); boxes stay in full `rgb` pixels. `masks` may supply
    precomputed per-colour masks for the region (e.g. a YUV chroma gate). The 75%
    frame-area guard uses `frame_area` (default: the whole image, not the region).
    """
    unknown = set(colors) - set(GOAL_COLORS)
    if unknown or not colors:
        raise ValueError(f"Goal colors must be drawn from {GOAL_COLORS}")
    params = ScaleParams.for_scale(scale)
    height, width = rgb.shape[:2]
    x0, y0, x1, y1 = _region(rgb, region)
    patch = rgb if region is None else rgb[y0:y1, x0:x1]
    area_limit = 0.75 * (width * height if frame_area is None else frame_area)
    if masks is None:
        masks = goal_color_masks(patch, colors)
    else:
        _validate_masks(masks, len(GOAL_COLORS), patch.shape[:2])
    found = []
    for color, raw in zip(GOAL_COLORS, masks):
        if raw is None or color not in colors:
            continue
        roi = mask_roi(raw, params.goal_close)
        if roi is None:
            continue
        contours, hierarchy = _closed_contours(raw, params.goal_close, cv2.RETR_CCOMP, roi, (x0, y0))
        if hierarchy is None:
            continue
        hierarchy = hierarchy[0]
        for i in np.flatnonzero(hierarchy[:, 3] == -1).tolist():
            contour = contours[i]
            x, y, w, h = cv2.boundingRect(contour)
            if min(w, h) < params.goal_min_side:
                continue
            if w * h > area_limit:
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
            shapes = (("circle", "square") if max(w, h) < params.goal_small_side and shape != "triangle"
                      else (shape,))
            cw, ch = (w, h) if params.scale == 1.0 else (w / params.scale, h / params.scale)
            box = [x, y, x + w, y + h]
            found.append(dict(
                box=box, crop_box=_crop_box(x, y, w, h, width, height),
                color=color, shape=shape, shapes=shapes,
                range_proxy=min(NOMINAL_SIZES[shape][0] / cw, NOMINAL_SIZES[shape][1] / ch),
                corners=corners.astype(float).tolist(), hollow=hole / hull_area,
                area=float(hull_area), canonical_box=_canonical(box, params.scale),
                scale=params.scale,
            ))
    found.sort(key=lambda c: (c["hollow"] < HOLLOW, c["range_proxy"]))
    queues = [[c for c in found if c["color"] == color] for color in GOAL_COLORS]
    ordered = []
    while any(queues):
        for queue in queues:
            if queue:
                ordered.append(queue.pop(0))
    return ordered


def _predict(predictor, crops):
    if not crops:
        return []
    return (predictor.predict_many(crops) if hasattr(predictor, "predict_many")
            else [predictor.predict(crop) for crop in crops])


def classify_goal_candidates(rgb, predictor, candidates, colors=GOAL_COLORS,
                             threshold=DEFAULT_THRESHOLD, color_threshold=DEFAULT_COLOR_THRESHOLD,
                             solid_triangle_max_side=None, provisional_threshold=None):
    """The find_goals confirmation step for given candidates (boxes in `rgb` pixels).

    Returns (detections, provisional). With `provisional_threshold` set (0.5 < p <
    threshold), candidates whose shape and colour evidence both reach p but not the
    strict thresholds come back separately, flagged `provisional=True`; they are never
    mixed into `detections`. `solid_triangle_max_side` is in `rgb` pixels.
    """
    validate_goal_model(predictor.metadata)
    if provisional_threshold is not None and not 0.5 < provisional_threshold < threshold:
        raise ValueError("provisional_threshold must lie between 0.5 and the shape threshold")
    _positive_size(solid_triangle_max_side, "solid_triangle_max_side")
    _validate_crop_boxes(candidates, rgb.shape)
    classes = predictor.metadata["classes"]
    # A candidate may carry a known orientation (`point_down`, e.g. from its track).
    orientations = [c["point_down"] if "point_down" in c else
                    _triangle_point_down(c, solid_triangle_max_side) for c in candidates]
    crops = []
    for candidate, point_down in zip(candidates, orientations):
        x1, y1, x2, y2 = candidate["crop_box"]
        crop = rgb[y1:y2, x1:x2]
        crops.append(cv2.flip(crop, 0) if point_down is False else crop)
    results = _predict(predictor, crops)
    height, width = rgb.shape[:2]
    detections, provisional = [], []
    for candidate, result, point_down in zip(candidates, results, orientations):
        cached = result.get("goal_evidence")
        evidence = (cached if cached is not None and cached.get("threshold") == threshold
                    else goal_evidence(result["scores"], classes, threshold))
        strict = _goal_detection(candidate, evidence, colors, color_threshold, width, height, point_down)
        if strict is not None:
            detections.append(strict)
        elif provisional_threshold is not None:
            weak = _goal_detection(candidate, goal_evidence(result["scores"], classes, provisional_threshold),
                                   colors, provisional_threshold, width, height, point_down)
            if weak is not None:
                weak["provisional"] = True
                provisional.append(weak)
    return detections, provisional


def _goal_detection(candidate, evidence, colors, color_threshold, width, height, point_down):
    shape, shape_score = evidence["shape"], evidence["shape_score"]
    scores = evidence["color_scores_given_shape"]
    color = max(scores, key=scores.get)
    color_score = scores[color]
    if (shape not in candidate["shapes"] or color_score < color_threshold
            or color not in colors or color != candidate["color"]):
        return None
    x1, y1, x2, y2 = candidate["box"]
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    detection = dict(candidate, label=f"{color}_{shape}", color=color, score=float(shape_score),
                     color_score=float(color_score),
                     center_normalized=[float(2 * cx / width - 1), float(2 * cy / height - 1)],
                     size_px=float(max(x2 - x1, y2 - y1)))
    if point_down is not None:
        detection["triangle_point_down"] = point_down
    return detection


def balloon_proposals_scaled(rgb, scale=1.0, limit=4, region=None, masks=None, frame_area=None):
    """vision.proposals(..., profile=GREEN_PURPLE_PROFILE) with thresholds scaled to this image.

    Same region/mask/frame-area semantics as goal_candidates_scaled. A balloon cut by
    the region edge counts as clipped (its aspect is not tested), as at a frame edge.
    """
    if not isinstance(limit, int) or isinstance(limit, bool) or not 1 <= limit <= 64:
        raise ValueError("Proposal limit must be between 1 and 64")
    params = ScaleParams.for_scale(scale)
    height, width = rgb.shape[:2]
    x0, y0, x1, y1 = _region(rgb, region)
    patch = rgb if region is None else rgb[y0:y1, x0:x1]
    ph, pw = patch.shape[:2]
    area_limit = 0.75 * (width * height if frame_area is None else frame_area)
    if masks is None:
        hsv = cv2.cvtColor(patch, cv2.COLOR_RGB2HSV)
        masks = [cv2.inRange(hsv, lo, hi) for lo, hi in GREEN_PURPLE_HSV]
    else:
        _validate_masks(masks, len(GREEN_PURPLE_HSV), patch.shape[:2])
    kernels = (1, params.balloon_close)
    candidates = []
    for color, raw in enumerate(masks):
        roi = None if raw is None else mask_roi(raw, max(kernels))
        if roi is None:
            continue
        for kernel in kernels:
            contours, hierarchy = _closed_contours(raw, kernel, cv2.RETR_CCOMP, roi, (0, 0))
            order = (np.flatnonzero(hierarchy[0, :, 3] == -1).tolist()
                     if hierarchy is not None else range(len(contours)))
            for index in order:
                contour = contours[index]
                if len(contour) < 3:
                    continue
                area = cv2.contourArea(contour)
                if area < params.balloon_min_area:
                    continue
                x, y, w, h = cv2.boundingRect(contour)
                if min(w, h) < params.balloon_min_dim or max(w / h, h / w) > 5:
                    continue
                if w * h > area_limit:
                    continue
                clipped = x <= 0 or y <= 0 or x + w >= pw or y + h >= ph
                if min(w, h) < params.balloon_min_side or (
                        not clipped and max(w / h, h / w) > BALLOON_MAX_ASPECT):
                    continue
                perimeter = cv2.arcLength(contour, True)
                compactness = 4 * np.pi * area / (perimeter * perimeter)
                if compactness < BALLOON_MIN_COMPACTNESS:
                    continue
                signal = cv2.bitwise_and(box_chroma(patch, x, y, w, h), raw[y:y + h, x:x + w])
                score = compactness * cv2.sumElems(signal)[0] / (w * h * 255)
                gx, gy = x + x0, y + y0
                box = [gx, gy, gx + w, gy + h]
                candidates.append(dict(
                    box=box, crop_box=_crop_box(gx, gy, w, h, width, height), area=float(area),
                    color_group=color, proposal_score=float(score),
                    canonical_box=_canonical(box, params.scale), scale=params.scale))
    ranked = [sorted((c for c in candidates if c["color_group"] == color),
                     key=lambda c: -c["proposal_score"]) for color in (0, 1)]
    for queue in ranked:
        if len(queue) > 2:
            largest = max(range(1, len(queue)), key=lambda i: queue[i]["area"])
            if queue[largest]["area"] > queue[0]["area"]:
                queue.insert(1, queue.pop(largest))
    queues = [iter(queue) for queue in ranked]
    selected = []
    while len(selected) < limit:
        added = False
        for queue in queues:
            for candidate in queue:
                if any(iou(candidate["box"], previous["box"]) > 0.65 for previous in selected):
                    continue
                selected.append(candidate)
                added = True
                break
            if len(selected) == limit:
                break
        if not added:
            break
    return selected


def classify_balloon_candidates(rgb, predictor, candidates, provisional_threshold=None):
    """observe()'s classify + nested duplicate suppression for given candidates.

    Returns (detections, provisional): accepted, unsuppressed balloons, and (when
    `provisional_threshold` is set) non-background crops scoring in [p, threshold),
    flagged `provisional=True` and kept out of any accepted balloon's box. Candidates
    come from green/purple masks, so the predictor must be the green/purple model:
    red/blue weights are refused exactly as observe(profile=GREEN_PURPLE_PROFILE) does.
    """
    from .vision import suppress_duplicates, validate_model_profile

    validate_model_profile(predictor.metadata, GREEN_PURPLE_PROFILE)
    _validate_crop_boxes(candidates, rgb.shape)
    threshold = predictor.metadata.get("threshold", 0.8)
    if provisional_threshold is not None and not 0.5 < provisional_threshold < threshold:
        raise ValueError("provisional_threshold must lie between 0.5 and the model threshold")
    crops = [rgb[c["crop_box"][1]:c["crop_box"][3], c["crop_box"][0]:c["crop_box"][2]]
             for c in candidates]
    results = _predict(predictor, crops)
    height, width = rgb.shape[:2]
    found = []
    for candidate, result in zip(candidates, results):
        x1, y1, x2, y2 = candidate["box"]
        found.append(dict(candidate, **result,
                          center_normalized=[(x1 + x2) / width - 1, (y1 + y2) / height - 1]))
    rows = suppress_duplicates(found, "nested")
    detections = [r for r in rows if r["accepted"] and not r["suppressed"]]
    provisional = []
    if provisional_threshold is not None:
        for row in sorted((r for r in rows if not r["raw_accepted"] and r["label"] != "background"
                           and provisional_threshold <= r["score"]), key=lambda r: -r["score"]):
            if any(iou(row["box"], other["box"]) > 0.5 for other in detections + provisional):
                continue
            provisional.append(dict(row, provisional=True))
    return detections, provisional


def slim_detection(detection, scale=None):
    """The compact detection the tracker consumes, in canonical pixels when `scale` is set."""
    box = (detection["canonical_box"] if scale is None and "canonical_box" in detection
           else _canonical(detection["box"], scale or 1.0))
    out = dict(label=detection["label"], box=[float(v) for v in box], score=float(detection["score"]))
    if "triangle_point_down" in detection:
        out["triangle_point_down"] = detection["triangle_point_down"]
    if detection.get("provisional"):
        out["provisional"] = True
    for key in ("source",):
        if key in detection:
            out[key] = detection[key]
    return out


def search_scaled(rgb, task, predictor, scale=1.0, region=None, *, limit=4, colors=GOAL_COLORS,
                  max_crops=None, solid_triangle_max_side=None, provisional_threshold=None,
                  frame_area=None):
    """Scale-adapted proposal + crop-classify search over `rgb` (or one region of it).

    Returns dict(detections, provisional, candidates, neural_calls, search_ms,
    inference_ms, pixels) with boxes in `rgb` pixels plus canonical_box. For goals
    `max_crops` defaults to goal_square.DEFAULT_MAX_CROPS; `solid_triangle_max_side` is
    given in canonical (320x240) pixels and scaled here.
    """
    validate_rgb(rgb)
    _positive_size(solid_triangle_max_side, "solid_triangle_max_side")
    if max_crops is not None:
        _nonnegative_int(max_crops, "max_crops")
    start = time.perf_counter()
    x0, y0, x1, y1 = _region(rgb, region)
    if task == "goal":
        from .goal_square import DEFAULT_MAX_CROPS
        candidates = goal_candidates_scaled(rgb, scale, colors, region=region, frame_area=frame_area)
        candidates = candidates[:DEFAULT_MAX_CROPS if max_crops is None else max_crops]
        searched = time.perf_counter()
        solid = None if solid_triangle_max_side is None else solid_triangle_max_side * scale
        detections, provisional = classify_goal_candidates(
            rgb, predictor, candidates, colors, solid_triangle_max_side=solid,
            provisional_threshold=provisional_threshold)
    elif task == "balloon":
        candidates = balloon_proposals_scaled(rgb, scale, limit, region=region, frame_area=frame_area)
        searched = time.perf_counter()
        detections, provisional = classify_balloon_candidates(rgb, predictor, candidates,
                                                              provisional_threshold)
    else:
        raise ValueError("Task must be balloon or goal")
    done = time.perf_counter()
    return dict(detections=detections, provisional=provisional, candidates=candidates,
                neural_calls=len(candidates), search_ms=(searched - start) * 1000,
                inference_ms=(done - searched) * 1000, pixels=(x1 - x0) * (y1 - y0))


def merge_detections(groups, iou_threshold=0.5):
    """Union of per-tile/per-tick detection lists; same-label IoU suppression by score.

    Works on `canonical_box` when present (tiles share one canonical frame).
    """
    def key_box(d):
        return d.get("canonical_box", d["box"])

    merged = []
    for detection in sorted((d for group in groups for d in group), key=lambda d: -d["score"]):
        if any(d["label"] == detection["label"] and iou(key_box(d), key_box(detection)) > iou_threshold
               for d in merged):
            continue
        merged.append(detection)
    return merged


def horizon_band(shape, band=(0.2, 0.8)):
    """(x1, y1, x2, y2) of a full-width vertical band, as fractions of the image height."""
    height, width = shape[:2]
    top, bottom = band
    if not 0 <= top < bottom <= 1:
        raise ValueError("band must satisfy 0 <= top < bottom <= 1")
    y1, y2 = int(round(top * height)), int(round(bottom * height))
    if y2 - y1 < MIN_REGION:
        raise ValueError(f"band must cover at least {MIN_REGION} rows")
    return 0, y1, width, y2


class SparseTileScheduler:
    """Rotate overlapping tiles of a detail frame, one tile per sparse search tick.

    `grid=(columns, rows)`; tiles overlap by `overlap` source pixels so a target cut by
    one seam is whole in a neighbour. A 2x2 grid on 640x480 keeps each tick near the
    320x240 pixel budget while covering the full detail frame every 4 ticks.
    """

    def __init__(self, frame_size=(640, 480), grid=(2, 2), overlap=32, band=None):
        width, height = (int(v) for v in frame_size)
        columns, rows = (int(v) for v in grid)
        if columns < 1 or rows < 1 or width < 8 or height < 8 or not 0 <= overlap <= min(width, height):
            raise ValueError("Invalid tile grid")
        top, bottom = (0, height) if band is None else horizon_band((height, width), band)[1::2]
        self.frame_size, self.grid, self.overlap = (width, height), (columns, rows), int(overlap)
        self.tiles = []
        span_h = bottom - top
        for row in range(rows):
            for column in range(columns):
                x1 = column * width // columns
                x2 = (column + 1) * width // columns
                y1 = top + row * span_h // rows
                y2 = top + (row + 1) * span_h // rows
                self.tiles.append((max(0, x1 - overlap // 2), max(top, y1 - overlap // 2),
                                   min(width, x2 + overlap // 2), min(bottom, y2 + overlap // 2)))
        # Each tile must be searchable: search_scaled refuses regions under MIN_REGION.
        if any(x2 - x1 < MIN_REGION or y2 - y1 < MIN_REGION for x1, y1, x2, y2 in self.tiles):
            raise ValueError(f"Every tile must be at least {MIN_REGION}x{MIN_REGION} pixels")
        self.index = -1

    def __len__(self):
        return len(self.tiles)

    def next(self):
        """(tile index, region) for the next tick."""
        self.index = (self.index + 1) % len(self.tiles)
        return self.index, self.tiles[self.index]

    def reset(self):
        self.index = -1

    @property
    def max_tile_pixels(self):
        return max((x2 - x1) * (y2 - y1) for x1, y1, x2, y2 in self.tiles)


def coarse_to_fine(scan_rgb, detail_rgb, task, predictor, *, limit=4, colors=GOAL_COLORS,
                   max_crops=None, solid_triangle_max_side=None, small_side=20,
                   borderline=0.55, roi_pad=1.0, min_roi=24, seed_limit=0, seed_min_side=3):
    """Search the scan frame, then re-verify small or borderline candidates in detail.

    1. Normal scale-1 search on `scan_rgb` (the production candidates and crops).
    2. Every candidate smaller than `small_side` canonical px, or rejected with
       evidence of at least `borderline` (None disables), gets a padded ROI cut from the
       synchronized `detail_rgb`; a scale-adapted local search there proposes a crisp
       crop. An accepted detail crop replaces (refines) or rescues the coarse result; a
       coarse acceptance the detail search cannot reproduce is kept unchanged.
    3. Optional `seed_limit` small colour blobs (>= `seed_min_side` px) that produced no
       coarse candidate are also verified in detail; zero by default. Rescue envelope:
       a seed helps where scan downsampling blurs a thin rim past the coarse contour
       and shape gates (e.g. a slightly blurred ~16 px hoop rim at 640x480). A compact
       blob under the scan's minimum side is not rescued, because the detail search's
       thresholds scale with the image and reject it too.

    Every returned row uses canonical (scan) pixels: `box` equals `canonical_box`, and
    `crop_box`, `area` and goal `corners`/`size_px` are canonical too. A detail-verified
    row also keeps its detail-frame boxes as `detail_box` and `detail_crop_box`. Cannot
    recover a target that leaves no colour evidence at the scan resolution.
    """
    validate_rgb(scan_rgb)
    validate_rgb(detail_rgb)
    _nonnegative_int(seed_limit, "seed_limit")
    sh, sw = scan_rgb.shape[:2]
    dh, dw = detail_rgb.shape[:2]
    scale = dw / sw
    if abs(scale - dh / sh) > 1e-6 or not 1 <= scale <= MAX_SCALE:
        raise ValueError("Detail frame must be a same-aspect upscale of the scan frame")
    start = time.perf_counter()
    coarse = search_scaled(scan_rgb, task, predictor, 1.0, limit=limit, colors=colors,
                           max_crops=max_crops, solid_triangle_max_side=solid_triangle_max_side,
                           provisional_threshold=borderline)
    hits = {id(d["box"]): d for d in coarse["detections"]}
    weak = {id(d["box"]) for d in coarse["provisional"]}
    results, jobs = [], []
    for candidate in coarse["candidates"]:
        hit = hits.get(id(candidate["box"]))
        x1, y1, x2, y2 = candidate["box"]
        if max(x2 - x1, y2 - y1) < small_side or (hit is None and id(candidate["box"]) in weak):
            jobs.append((candidate, hit))
        elif hit is not None:
            results.append(hit)
    if seed_limit:
        covered = [c["box"] for c in coarse["candidates"]]
        seeds = 0
        for seed in _colour_seeds(scan_rgb, task, colors, seed_min_side):
            if seeds >= seed_limit:
                break
            if any(iou(seed["box"], box) > 0.1 for box in covered):
                continue
            covered.append(seed["box"])
            jobs.append((seed, None))
            seeds += 1
    extra_calls = refined = rescued = 0
    for candidate, hit in jobs:
        detail = _detail_verify(detail_rgb, scale, candidate, task, predictor, colors,
                                solid_triangle_max_side, roi_pad, min_roi)
        extra_calls += detail["neural_calls"]
        if detail["detection"] is not None:
            refined += hit is not None
            rescued += hit is None
            results.append(detail["detection"])
        elif hit is not None:
            results.append(hit)
    return dict(detections=merge_detections([results]), coarse_neural_calls=coarse["neural_calls"],
                detail_neural_calls=extra_calls, refined=refined, rescued=rescued,
                detail_jobs=len(jobs), processing_ms=(time.perf_counter() - start) * 1000)


def _colour_seeds(rgb, task, colors, min_side):
    """Small compact colour blobs below the production minimum side (canonical px)."""
    if task == "goal":
        masks = [m for m in goal_color_masks(rgb, colors) if m is not None]
        groups = [GOAL_COLORS.index(c) for c in GOAL_COLORS if c in colors]
        upper = MIN_SIDE
    else:
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        masks = [cv2.inRange(hsv, lo, hi) for lo, hi in GREEN_PURPLE_HSV]
        groups = [0, 1]
        upper = BALLOON_MIN_SIDE
    seeds = []
    for group, mask in zip(groups, masks):
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _kernel(3))
        count, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for index in range(1, count):
            x, y, w, h, area = (int(v) for v in stats[index])
            if not min_side <= max(w, h) <= 2 * upper or min(w, h) < min_side - 1:
                continue
            if max(w / h, h / w) > 2.0 or area < 0.3 * w * h:
                continue
            seeds.append(dict(box=[x, y, x + w, y + h], area=float(area), seed=True,
                              color=GOAL_COLORS[group] if task == "goal" else None,
                              color_group=group))
    seeds.sort(key=lambda s: -s["area"])
    return seeds


def _detail_verify(detail_rgb, scale, candidate, task, predictor, colors, solid_side, roi_pad, min_roi):
    x1, y1, x2, y2 = candidate["box"]
    side = max(x2 - x1, y2 - y1)
    half = max(min_roi / 2, side * (0.5 + roi_pad))
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    region = [(cx - half) * scale, (cy - half) * scale, (cx + half) * scale, (cy + half) * scale]
    dh, dw = detail_rgb.shape[:2]
    local_colors = (candidate["color"],) if task == "goal" and candidate.get("color") else colors
    try:
        local = search_scaled(detail_rgb, task, predictor, scale, region=region, limit=2,
                              colors=local_colors, max_crops=2,
                              solid_triangle_max_side=solid_side,
                              frame_area=dw * dh)
    except ValueError:
        return dict(detection=None, neural_calls=0)
    best = None
    for detection in local["detections"]:
        overlap = iou(detection["canonical_box"], candidate["box"])
        dx = (detection["canonical_box"][0] + detection["canonical_box"][2]) / 2 - cx
        dy = (detection["canonical_box"][1] + detection["canonical_box"][3]) / 2 - cy
        if overlap < 0.1 and np.hypot(dx, dy) > max(side, 4):
            continue
        if best is None or (overlap, detection["score"]) > best[0]:
            best = ((overlap, detection["score"]), detection)
    if best is None:
        return dict(detection=None, neural_calls=local["neural_calls"])
    detection = dict(_canonical_row(best[1], scale), source="detail_verify")
    return dict(detection=detection, neural_calls=local["neural_calls"])


def _canonical_row(detection, scale):
    """A detail-frame detection in canonical (scan) pixels; detail boxes kept by name."""
    row = dict(detection, box=[float(v) for v in detection["canonical_box"]],
               detail_box=list(detection["box"]), crop_box=_canonical(detection["crop_box"], scale),
               detail_crop_box=list(detection["crop_box"]))
    if "area" in row:
        row["area"] = float(row["area"]) / (scale * scale)
    if "size_px" in row:
        row["size_px"] = float(row["size_px"]) / scale
    if row.get("corners"):
        row["corners"] = [[float(x) / scale, float(y) / scale] for x, y in row["corners"]]
    return row


# ------------------------------------------------------------------ dual-stream frames


# Picamera2 byte orders (its manual, "Image formats"): "RGB888" arrays are [B, G, R] per
# pixel and "BGR888" arrays are [R, G, B]. DualStreamFrame always holds RGB.
_MAIN_CHANNEL_ORDER = {"RGB888": "BGR", "BGR888": "RGB"}
# The lores YUV decode (OpenCV I420) and hsv_yuv_lut are limited-range BT.601, i.e.
# libcamera ColorSpace.Smpte170m(). Picamera2's video default with an RGB main stream
# is full-range sYCC, which would shift every chroma gate, so it is refused here.
LORES_COLOUR_SPACE = "Smpte170m"


@dataclass(frozen=True)
class DualStreamConfig:
    """Picamera2 main (detail RGB) + lores (search) stream pair over one field of view.

    On the Pi's VC4 ISP the lores stream must be YUV420 and no larger than main; both
    streams are scaled from the same sensor crop, so their pixels map by `scale`.
    `main_format` "RGB888" (Picamera2's usual choice) delivers BGR bytes and is
    converted to RGB on capture; "BGR888" already delivers RGB. `colour_space` must be
    "Smpte170m" (limited-range BT.601), the encoding the I420 decode and the YUV LUT
    assume; pass `libcamera.ColorSpace.Smpte170m()` as the configuration's
    `colour_space` (see picamera2_configuration()).
    """

    main_size: tuple = (640, 480)
    lores_size: tuple = CANONICAL_SIZE
    main_format: str = "RGB888"
    lores_format: str = "YUV420"
    colour_space: str = LORES_COLOUR_SPACE

    def __post_init__(self):
        (mw, mh), (lw, lh) = self.main_size, self.lores_size
        if lw > mw or lh > mh or lw < 8 or lh < 8:
            raise ValueError("lores must be no larger than main")
        if abs(mw / lw - mh / lh) > 1e-6:
            raise ValueError("main and lores must share an aspect ratio")
        if mw / lw > MAX_SCALE:
            raise ValueError(f"main may be at most {MAX_SCALE}x lores")
        if lw % 2 or lh % 2:
            raise ValueError("YUV420 needs even lores dimensions")
        if self.main_format not in _MAIN_CHANNEL_ORDER:
            raise ValueError(f"main_format must be one of {sorted(_MAIN_CHANNEL_ORDER)}")
        if self.lores_format != "YUV420":
            raise ValueError("The VC4 ISP's lores stream must be YUV420")
        if self.colour_space != LORES_COLOUR_SPACE:
            raise ValueError(f"colour_space must be {LORES_COLOUR_SPACE} (limited-range BT.601)")

    @property
    def scale(self):
        return self.main_size[0] / self.lores_size[0]

    @property
    def main_channel_order(self):
        """Byte order of Picamera2's main array: "BGR" for RGB888, "RGB" for BGR888."""
        return _MAIN_CHANNEL_ORDER[self.main_format]

    def picamera2_streams(self):
        """`main` and `lores` keyword arguments for Picamera2.create_video_configuration."""
        return dict(main=dict(size=tuple(self.main_size), format=self.main_format),
                    lores=dict(size=tuple(self.lores_size), format=self.lores_format))

    def picamera2_configuration(self, picam2, **kwargs):
        """picam2.create_video_configuration(...) with both streams and the colour space."""
        from libcamera import ColorSpace  # Pi only.

        return picam2.create_video_configuration(
            **self.picamera2_streams(), colour_space=getattr(ColorSpace, self.colour_space)(), **kwargs)

    def to_rgb(self, main):
        """Picamera2's main array as an RGB copy (or the array itself when already RGB)."""
        main = np.asarray(main)
        if main.ndim == 3 and main.shape[2] == 4:
            main = main[:, :, :3]  # XRGB/XBGR variants carry a padding byte.
        if self.main_channel_order == "BGR":
            return cv2.cvtColor(np.ascontiguousarray(main), cv2.COLOR_BGR2RGB)
        return main


def i420_planes(yuv, size, stride=None):
    """(Y, U, V) views of an I420 buffer for a `size` = (width, height) frame.

    The buffer is Picamera2's YUV420 array: shape (1.5 * height, stride) with
    `stride >= width` bytes per luma row (padded rows) and `stride / 2` bytes per chroma
    row, planes stored back to back. `stride` defaults to the buffer's width; a packed
    buffer has stride == width. Views never include row padding.
    """
    width, height = (int(v) for v in size)
    yuv = np.asarray(yuv)
    if width < 2 or height < 2 or width % 2 or height % 2:
        raise ValueError("I420 needs even frame dimensions")
    if yuv.dtype != np.uint8 or yuv.ndim != 2 or yuv.shape[0] != height * 3 // 2:
        raise ValueError("Expected an I420 uint8 buffer of shape (1.5*height, stride)")
    stride = yuv.shape[1] if stride is None else int(stride)
    if stride != yuv.shape[1] or stride < width or stride % 2:
        raise ValueError("I420 stride must be even, at least the width and equal to the buffer width")
    flat = np.ascontiguousarray(yuv).reshape(-1)
    y_size, c_stride = stride * height, stride // 2
    c_size = c_stride * (height // 2)
    y = flat[:y_size].reshape(height, stride)[:, :width]
    u = flat[y_size:y_size + c_size].reshape(height // 2, c_stride)[:, :width // 2]
    v = flat[y_size + c_size:y_size + 2 * c_size].reshape(height // 2, c_stride)[:, :width // 2]
    return y, u, v


def pack_i420(y, u, v):
    """A packed (stride == width) I420 buffer from planes, as cv2.COLOR_YUV2RGB_I420 needs."""
    height, width = y.shape
    if u.shape != (height // 2, width // 2) or v.shape != u.shape:
        raise ValueError("U and V must be half the Y resolution")
    return np.concatenate([y.reshape(-1), u.reshape(-1), v.reshape(-1)]).reshape(height * 3 // 2, width)


@dataclass
class DualStreamFrame:
    """One capture: detail `main` RGB plus a lores search frame (RGB or I420).

    `main` is always RGB here: use from_picamera2()/from_request() for camera arrays so
    the RGB888 byte order is normalised. `lores_yuv` may carry row padding; its stride
    is the buffer width.
    """

    main: np.ndarray
    frame_time: float = 0.0
    lores_rgb: np.ndarray | None = None
    lores_yuv: np.ndarray | None = None
    config: DualStreamConfig = DualStreamConfig()

    def __post_init__(self):
        validate_rgb(self.main)
        if self.main.shape[1::-1] != tuple(self.config.main_size):
            raise ValueError("main does not match the configured main size")
        if self.lores_yuv is not None:
            i420_planes(self.lores_yuv, self.config.lores_size)  # Shape and stride check.
        if self.lores_rgb is not None:
            validate_rgb(self.lores_rgb)
            if self.lores_rgb.shape[1::-1] != tuple(self.config.lores_size):
                raise ValueError("lores_rgb does not match the configured lores size")

    @classmethod
    def from_picamera2(cls, main, lores, config, frame_time=0.0):
        """Arrays from ONE request's make_array("main") and make_array("lores")."""
        return cls(config.to_rgb(main), frame_time, lores_yuv=np.asarray(lores), config=config)

    @classmethod
    def from_request(cls, request, config, frame_time=0.0):
        """Both streams from the same Picamera2 CompletedRequest (caller releases it)."""
        return cls.from_picamera2(request.make_array("main"), request.make_array("lores"),
                                  config, frame_time)

    @classmethod
    def simulate(cls, main, frame_time=0.0, config=None, yuv=True):
        """Derive the lores stream from main as the ISP would (area downscale)."""
        config = config or DualStreamConfig(main_size=main.shape[1::-1])
        lores = cv2.resize(main, tuple(config.lores_size), interpolation=cv2.INTER_AREA)
        if yuv:
            return cls(main, frame_time, lores_yuv=cv2.cvtColor(lores, cv2.COLOR_RGB2YUV_I420),
                       config=config)
        return cls(main, frame_time, lores_rgb=lores, config=config)

    @property
    def scale(self):
        return self.config.scale

    def scan_rgb(self):
        """The lores frame as RGB (an I420 -> RGB conversion when only YUV is held)."""
        if self.lores_rgb is not None:
            return self.lores_rgb
        if self.lores_yuv is not None:
            width = self.config.lores_size[0]
            packed = (self.lores_yuv if self.lores_yuv.shape[1] == width
                      else pack_i420(*self.planes()))
            return cv2.cvtColor(packed, cv2.COLOR_YUV2RGB_I420)
        return cv2.resize(self.main, tuple(self.config.lores_size), interpolation=cv2.INTER_AREA)

    def planes(self):
        if self.lores_yuv is None:
            raise ValueError("No YUV420 lores buffer in this frame")
        return i420_planes(self.lores_yuv, self.config.lores_size)

    def to_detail(self, box):
        return [float(v) * self.scale for v in box]

    def to_canonical(self, box):
        return [float(v) / self.scale for v in box]


LUT_MAX_SAMPLES = 1 << 16  # RGB samples per chunk: a few MiB of temporaries at most.


def hsv_yuv_lut(bands, step=4, y_bins=32):
    """Analytic (Y bin, U/4, V/4) -> mask LUT that reproduces HSV `bands` on I420 colours.

    Built from the HSV band definitions alone (no image data): an RGB grid is
    converted to both HSV and I420 (2x2 blocks, so chroma is exact) and each YUV cell
    takes the majority vote of the RGB colours landing in it. Cells no RGB colour
    reaches stay 0. `bands` is a sequence of (lo, hi) HSV triples, OR-ed together.
    Votes accumulate over chunks of at most LUT_MAX_SAMPLES colours, so even `step=1`
    (16.7 M colours) stays within a few MiB; the result does not depend on chunking.
    """
    if not isinstance(step, int) or isinstance(step, bool) or not 1 <= step <= 64:
        raise ValueError("step must be an integer from 1 to 64")
    if not isinstance(y_bins, int) or isinstance(y_bins, bool) or not 1 <= y_bins <= 256:
        raise ValueError("y_bins must be an integer from 1 to 256")
    bands = [(np.array(lo, np.uint8), np.array(hi, np.uint8)) for lo, hi in bands]
    levels = np.arange(0, 256, step, dtype=np.uint8)
    cells = y_bins * 64 * 64
    votes, totals = np.zeros(cells, np.int64), np.zeros(cells, np.int64)
    plane = len(levels) ** 2
    reds_per_chunk = max(1, LUT_MAX_SAMPLES // plane)
    columns = 256
    for start in range(0, len(levels), reds_per_chunk):
        r, g, b = np.meshgrid(levels[start:start + reds_per_chunk], levels, levels, indexing="ij")
        rgb = np.stack([r.ravel(), g.ravel(), b.ravel()], axis=1)
        n = len(rgb)
        rows = -(-n // columns)
        grid = np.concatenate([rgb, np.zeros((rows * columns - n, 3), np.uint8)]).reshape(rows, columns, 3)
        hsv = cv2.cvtColor(grid, cv2.COLOR_RGB2HSV)
        inside = np.zeros(grid.shape[:2], bool)
        for lo, hi in bands:
            inside |= cv2.inRange(hsv, lo, hi) > 0
        blocks = np.repeat(np.repeat(grid, 2, axis=0), 2, axis=1)
        y, u, v = i420_planes(cv2.cvtColor(blocks, cv2.COLOR_RGB2YUV_I420), (columns * 2, rows * 2))
        y = y[::2, ::2]
        index = ((y.astype(np.int32) * y_bins // 256) * 64 + (u.astype(np.int32) >> 2)) * 64 + (v.astype(np.int32) >> 2)
        index, inside = index.ravel()[:n], inside.ravel()[:n]
        votes += np.bincount(index[inside], minlength=cells)
        totals += np.bincount(index, minlength=cells)
    lut = np.where(totals > 0, votes * 2 > totals, False)
    return lut.reshape(y_bins, 64, 64).astype(np.uint8) * 255


def yuv_mask(y, u, v, lut):
    """Apply an hsv_yuv_lut at chroma resolution; Y is 2x2-averaged to match U/V."""
    for plane in (y, u, v):
        if not isinstance(plane, np.ndarray) or plane.dtype != np.uint8 or plane.ndim != 2:
            raise ValueError("Y, U and V must be 2-D uint8 planes")
    if u.shape != v.shape:
        raise ValueError("U and V must have the same shape")
    if y.shape[0] != 2 * u.shape[0] or y.shape[1] != 2 * u.shape[1]:
        raise ValueError("Y must be twice the U/V resolution")
    if (not isinstance(lut, np.ndarray) or lut.ndim != 3 or lut.shape[1:] != (64, 64)
            or not 1 <= lut.shape[0] <= 256):
        raise ValueError("lut must have shape (y_bins, 64, 64) with 1 <= y_bins <= 256")
    y_small = cv2.resize(y, (u.shape[1], u.shape[0]), interpolation=cv2.INTER_AREA)
    y_bins = lut.shape[0]
    return lut[(y_small.astype(np.int32) * y_bins) >> 8, u >> 2, v >> 2]
