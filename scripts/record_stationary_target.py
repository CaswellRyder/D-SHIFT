"""Record stationary target observations through the existing paired capture tunnel."""

import argparse
import base64
from collections import Counter
from datetime import datetime, timezone
import http.client
import json
import math
import os
from pathlib import Path
import signal
import time

HOST, PORT, TELEMETRY_PATH = "127.0.0.1", 8771, "/api/telemetry"
REQUEST_TIMEOUT_S = 0.75
MAX_SLOT_DELAY_S = 0.5
MAX_BODY_BYTES = 256 * 1024
# Match the camera observation freshness limit used by lab_session and pibridge.
FRAME_AGE_LIMIT_MS = 2000
ACQUISITION_AGE_LIMIT_MS = 2000
# Match the target_stale rule in src/dtr/flight_telemetry.py.
TARGET_AGE_LIMIT_MS, TARGET_SEEN_LIMIT_MS = 800, 100
GOAL_COLORS = ("orange", "yellow")
LABELS = {
    "balloon": ("green_balloon", "purple_balloon"),
    "goal": tuple(f"{color}_{shape}" for color in GOAL_COLORS
                  for shape in ("circle", "square", "triangle")),
}
COUNTERS = ("search_count", "worker_errors", "worker_restarts")
OUTCOMES = (
    "correct", "missed", "wrong", "accepted_target_in_negative_scene",
    "unexpected_avoidance", "unavailable",
)
UNEXPECTED_OUTCOMES = ("wrong", "accepted_target_in_negative_scene", "unexpected_avoidance")
MISSING = object()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", required=True, choices=LABELS)
    parser.add_argument("--expect", required=True, help="Exact selected class or none")
    parser.add_argument("--goal-color", choices=GOAL_COLORS, help="Required for goal phase")
    parser.add_argument("--allow-avoid-color", choices=GOAL_COLORS,
                        help="Expected distractor color in a negative goal scene")
    parser.add_argument("--scene", required=True, help="Describe the physical target or distractor")
    parser.add_argument("--seconds", type=int, default=60, help="Observation duration (default 60)")
    args = parser.parse_args(argv)
    args.scene = args.scene.strip()
    if not args.scene:
        parser.error("--scene must identify the physical scene")
    if args.seconds < 2:
        parser.error("--seconds must be at least 2")
    if args.phase == "goal" and args.goal_color is None:
        parser.error("--goal-color is required for goal phase")
    if args.allow_avoid_color is not None and (args.phase != "goal" or args.expect != "none"
                                             or args.allow_avoid_color == args.goal_color):
        parser.error("--allow-avoid-color requires a negative goal scene and the opposite color")
    labels = LABELS[args.phase]
    if args.phase == "goal":
        labels = tuple(label for label in labels if label.startswith(args.goal_color + "_"))
    if args.expect not in ("none", *labels):
        parser.error(f"--expect must be one of {', '.join((*labels, 'none'))}")
    return args


def request_timeout(_signum, _frame):
    raise TimeoutError("telemetry request exceeded 750 ms")


def read_telemetry():
    # The paired tunnel is already running. A direct connection follows no redirects.
    connection = http.client.HTTPConnection(HOST, PORT, timeout=REQUEST_TIMEOUT_S)
    previous_handler = signal.signal(signal.SIGALRM, request_timeout)
    try:
        signal.setitimer(signal.ITIMER_REAL, REQUEST_TIMEOUT_S)
        connection.request("GET", TELEMETRY_PATH)
        response = connection.getresponse()
        if response.status != 200:
            raise ValueError(f"HTTP {response.status}")
        body = response.read(MAX_BODY_BYTES + 1)
        if len(body) > MAX_BODY_BYTES:
            raise ValueError("telemetry response exceeds 256 KiB")
        return body
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous_handler)
        connection.close()


def decode_object(data):
    def finite_float(value):
        result = float(value)
        if not math.isfinite(result):
            raise ValueError("nonfinite JSON number")
        return result

    def unique_members(pairs):
        result = dict(pairs)
        if len(result) != len(pairs):
            raise ValueError("duplicate JSON member")
        return result

    result = json.loads(data, parse_float=finite_float, parse_constant=finite_float,
                        object_pairs_hook=unique_members)
    if not isinstance(result, dict):
        raise ValueError("expected a JSON object")
    return result


def obj(value):
    return value if isinstance(value, dict) else {}


def age_valid(value, limit):
    return type(value) in (int, float) and 0 <= value <= limit


def counter_valid(value):
    return type(value) is int and value >= 0


def target_evidence(coords, packet, message, phase):
    """Return the accepted label, avoided label, and any reason evidence is unavailable."""
    status, intent = coords.get("status"), packet.get("intent")
    target, avoid, selected = (coords.get(key, MISSING) for key in ("target", "avoid", "selected"))
    wire = message.get("target", MISSING)
    if not coords:
        return None, None, "coordinates_missing"
    if packet.get("target", MISSING) != target or packet.get("avoid", MISSING) != avoid:
        return None, None, "draft_and_coordinates_disagree"
    if status == "no_target" and intent == "SEARCH":
        if target is avoid is selected is wire is None:
            return None, None, None
        return None, None, "inconsistent_empty_target"
    if intent == "LOST":
        lost_ms = message.get("lost_ms")
        frozen = obj(wire)
        if (not counter_valid(lost_ms) or frozen.get("follow") is not False
                or frozen.get("label") not in LABELS[phase]
                or any(not counter_valid(frozen.get(key)) or frozen[key] < lost_ms
                       for key in ("age_ms", "seen_ms"))):
            return None, None, "invalid_frozen_sighting"
        # The geometry fallback can resolve the frozen point. LOST still has no current target.
        if status == "no_target" and target is avoid is selected is None:
            return None, None, None
        if (status == "estimated" and avoid is None and target == selected
                and obj(target).get("label") == frozen["label"]):
            return None, None, None
        return None, None, "inconsistent_lost_coordinates"
    if intent == "ENTER" and message.get("lost_ms") is not None:
        return None, None, "frozen_enter_target"
    if status != "estimated":
        return None, None, "coordinates_unavailable"

    if intent == "AVOID":
        if phase != "goal" or target is not None or avoid != selected:
            return None, None, "inconsistent_avoid_target"
    else:
        allowed = {"goal": ("TRACK", "ENTER"), "capture": ("TRACK", "FAN_ON"),
                   "balloon": ("TRACK",)}[message["phase"]]
        if intent not in allowed or avoid is not None or target != selected:
            return None, None, "inconsistent_selected_target"
    label = obj(selected).get("label")
    if label not in LABELS[phase] or obj(wire).get("label") != label:
        return None, None, "missing_or_inconsistent_label"
    if (not age_valid(selected.get("age_ms"), TARGET_AGE_LIMIT_MS)
            or not age_valid(selected.get("seen_ms"), TARGET_SEEN_LIMIT_MS)):
        return None, None, "target_stale_or_invalid_age"
    if selected.get("clipped") is not False:
        return None, None, "target_clipped_or_unknown"
    return (None, label, None) if intent == "AVOID" else (label, None, None)


def camera_errors(sample):
    frame_age = sample.get("frame_age_ms")
    errors = []
    if sample.get("source") != "camera" or sample.get("ready") is not True:
        errors.append("camera_source_or_readiness")
    if sample.get("error", MISSING) is not None:
        errors.append("camera_error_missing_or_reported")
    if not age_valid(frame_age, FRAME_AGE_LIMIT_MS):
        errors.append("frame_stale_or_invalid_age")
    if not age_valid(sample.get("acquisition_age_ms"), ACQUISITION_AGE_LIMIT_MS):
        errors.append("acquisition_stale_or_invalid_age")
    return errors


class Assessment:
    def __init__(self, condition):
        self.condition = condition
        self.goal_color = condition["goal_color"]
        self.previous_frame = None
        self.baseline_frame_time = None
        self.unexpected_lost_reports = Counter()
        self.last_counters = {}
        self.counter_changes = {key: Counter() for key in COUNTERS}
        self.results = Counter()
        self.accepted_labels = Counter()
        self.avoided_labels = Counter()
        self.raw_selected_labels = Counter()
        self.raw_avoided_labels = Counter()
        self.raw_frozen_labels = Counter()
        self.raw_results = Counter()
        self.baseline_outcome = None
        self.baseline_raw_selection_outcome = None
        self.failures = Counter()
        self.responses = 0
        self.rows = 0

    def check_frame(self, sample, packet, message):
        phase = self.condition["phase"]
        color, draft_color = sample.get("goal_color"), packet.get("target_goal_color")
        seq, frame_time = packet.get("seq"), packet.get("frame_time_s")
        errors = camera_errors(sample)
        # The API coalesces the mission's capture phase into balloon.
        mission_phases = ("balloon", "capture") if phase == "balloon" else ("goal",)
        if sample.get("phase") != phase or message.get("phase") not in mission_phases:
            errors.append("phase_mismatch")
        if (color not in GOAL_COLORS or draft_color != color or message.get("goal_color") != color
                or self.goal_color not in (None, color)):
            errors.append("goal_color_mismatch")
        if (packet.get("schema") != "pi-esp32-guidance-draft-v1"
                or packet.get("transport") != "dry_run" or packet.get("transmitted") is not False):
            errors.append("draft_identity_mismatch")
        if (not counter_valid(seq) or seq == 0 or type(message.get("seq")) is not int
                or message["seq"] != seq or type(message.get("v")) is not int or message["v"] != 1
                or type(frame_time) not in (int, float) or frame_time <= 0
                or not isinstance(packet.get("intent"), str)
                or message.get("cmd") != packet["intent"]):
            errors.append("invalid_or_inconsistent_draft_frame")
        return errors

    def check_progress(self, sample, packet, row):
        errors = []
        frame = packet["seq"], packet["frame_time_s"]
        if self.previous_frame is None:
            row["frame_progress"] = "baseline"
        else:
            old_seq, old_time = self.previous_frame
            if frame[0] > old_seq and frame[1] > old_time:
                row["frame_progress"] = "advanced"
            else:
                row["frame_progress"] = "nonadvancing"
                errors.append("frame_repeated_or_regressed")
        if row["frame_progress"] != "nonadvancing":
            self.previous_frame = frame

        metrics = obj(sample.get("metrics"))
        for key in COUNTERS:
            value = metrics.get(key)
            if not counter_valid(value):
                errors.append(key + "_missing_or_invalid")
                continue
            previous = self.last_counters.get(key)
            self.last_counters[key] = value
            changes = self.counter_changes[key]
            if previous is None:
                changes["initial"] = value
                if row["frame_progress"] == "advanced":
                    errors.append(key + "_baseline_missing")
                continue
            changes["comparisons"] += 1
            delta = value - previous
            if delta < 0:
                changes["resets"] += 1
                errors.append(key + "_reset")
            elif delta:
                changes["increase"] += delta
                if key != "search_count":
                    errors.append(key + "_increased")
            elif key == "search_count":
                errors.append("search_count_stalled")
        return errors

    def outcome_for(self, accepted, avoided):
        expected = self.condition["expect"]
        if avoided is not None:
            if (avoided not in LABELS["goal"]
                    or avoided.split("_", 1)[0] != self.condition["allow_avoid_color"]):
                return "unexpected_avoidance"
        if expected == "none":
            return "correct" if accepted is None else "accepted_target_in_negative_scene"
        if accepted is None:
            return "missed"
        return "correct" if accepted == expected else "wrong"

    def observe_raw_selection(self, row, message):
        label = obj(message.get("target")).get("label")
        if not isinstance(label, str) or not label.strip():
            return
        intent = message["cmd"]
        if intent == "LOST" or (intent == "ENTER" and message.get("lost_ms") is not None):
            row["raw_frozen_label"] = label
            self.raw_frozen_labels[label] += 1
        if intent == "LOST":
            return
        if intent == "AVOID":
            row["raw_avoided_label"] = label
            self.raw_avoided_labels[label] += 1
            outcome = self.outcome_for(None, label)
        elif intent in ("TRACK", "FAN_ON", "ENTER"):
            row["raw_selected_label"] = label
            self.raw_selected_labels[label] += 1
            outcome = self.outcome_for(label, None)
        else:
            return
        row["raw_selection_outcome"] = outcome
        self.raw_results[outcome] += 1

    def classify(self, row):
        if "read_error" in row:
            return ["telemetry_read_failed"]
        if "slot_error" in row:
            return [row["slot_error"]]
        sample = row["telemetry"]
        flight = obj(sample.get("flight_telemetry"))
        coords, outgoing = obj(flight.get("coordinates")), obj(flight.get("outgoing"))
        packet = obj(outgoing.get("draft_packet"))
        # The actual mission phase is serialized in legacy_jsonl, not draft_packet.
        try:
            message = decode_object(outgoing.get("legacy_jsonl"))
        except (TypeError, ValueError, RecursionError):
            return camera_errors(sample) + ["invalid_legacy_frame"]

        row.update(actual_phase=sample.get("phase"), mission_phase=message.get("phase"),
                   actual_goal_color=sample.get("goal_color"), intent=packet.get("intent"),
                   coordinates_status=coords.get("status"))
        errors = self.check_frame(sample, packet, message)
        if errors:
            return errors
        self.goal_color = sample["goal_color"]
        errors = self.check_progress(sample, packet, row)
        if row["frame_progress"] != "nonadvancing":
            self.observe_raw_selection(row, message)
        accepted, avoided, target_error = target_evidence(
            coords, packet, message, self.condition["phase"],
        )
        row.update(accepted_label=accepted, avoided_label=avoided)
        if target_error:
            errors.append(target_error)
        if errors:
            return errors
        if row["frame_progress"] == "baseline":
            if row["slot"] != 0:
                return ["timed_frame_has_no_baseline"]
            self.baseline_frame_time = packet["frame_time_s"]
            row["outcome"] = "baseline"
            return []
        if message["cmd"] == "LOST" and self.baseline_frame_time is not None:
            label = message["target"]["label"]
            if self.outcome_for(label, None) in UNEXPECTED_OUTCOMES:
                # Mission truncates elapsed milliseconds. Bound the prior acceptance
                # on the Pi clock without treating the frozen sighting as a live hit.
                elapsed_ms = (packet["frame_time_s"] - self.baseline_frame_time) * 1000
                if elapsed_ms >= message["lost_ms"] + 1:
                    row["unexpected_prior_selection"] = label
                    self.unexpected_lost_reports[label] += 1
                elif elapsed_ms >= message["lost_ms"]:
                    return ["lost_sighting_overlaps_trial_start"]
        if accepted is not None:
            self.accepted_labels[accepted] += 1
        if avoided is not None:
            self.avoided_labels[avoided] += 1
        row["outcome"] = self.outcome_for(accepted, avoided)
        return []

    def observe(self, row):
        row.setdefault("slot", self.rows)
        self.rows += 1
        if "telemetry" in row and "slot_error" not in row:
            self.responses += 1
        row.update(outcome="unavailable", frame_progress="unavailable")
        row["evidence_errors"] = self.classify(row)
        self.failures.update(row["evidence_errors"])
        if row["slot"] == 0:
            self.baseline_outcome = row["outcome"]
            self.baseline_raw_selection_outcome = row.get("raw_selection_outcome")
        else:
            self.results[row["outcome"]] += 1

    def selection_result(self, measured_samples):
        if self.unexpected_lost_reports or any(
            self.raw_results[key] or self.results[key] for key in UNEXPECTED_OUTCOMES
        ):
            return "unexpected_selection"
        if not measured_samples:
            return "no_measurements"
        if self.condition["expect"] == "none":
            return "no_unexpected_selection_observed"
        if self.results["correct"]:
            return "intended_target_observed"
        return "no_intended_target_observed"

    def summary(self, elapsed, interrupted):
        seconds = self.condition["seconds"]
        duration_complete = elapsed >= seconds and not interrupted
        coverage_complete = self.responses == self.rows == seconds + 1
        evidence_complete = duration_complete and coverage_complete and not self.failures
        measured_samples = sum(self.results[key] for key in OUTCOMES if key != "unavailable")
        counters = {}
        for key, changes in self.counter_changes.items():
            counters[key] = {
                "initial": changes.get("initial"),
                "last": self.last_counters.get(key),
                "comparisons": changes["comparisons"],
                "increase": changes["increase"] if changes["comparisons"] else None,
                "resets": changes["resets"],
            }
        return {
            "condition": self.condition,
            "observed_goal_color": self.goal_color if self.previous_frame else None,
            "elapsed_s": elapsed,
            "interrupted": interrupted,
            "duration_complete": duration_complete,
            "coverage_complete": coverage_complete,
            "evidence_complete": evidence_complete,
            "scheduled_samples": seconds + 1,
            "recorded_samples": self.rows,
            "on_time_responses": self.responses,
            "baseline_samples": int(self.baseline_outcome == "baseline"),
            "baseline_outcome": self.baseline_outcome,
            "baseline_raw_selection_outcome": self.baseline_raw_selection_outcome,
            "scheduled_timed_samples": seconds,
            "recorded_timed_samples": max(0, self.rows - 1),
            "measured_samples": measured_samples,
            "selection_result": self.selection_result(measured_samples),
            "outcomes": {key: self.results[key] for key in OUTCOMES},
            "accepted_labels": dict(self.accepted_labels),
            "avoided_labels": dict(self.avoided_labels),
            "raw_selected_labels": dict(self.raw_selected_labels),
            "raw_avoided_labels": dict(self.raw_avoided_labels),
            "raw_frozen_labels": dict(self.raw_frozen_labels),
            "in_window_unexpected_lost_reports": dict(self.unexpected_lost_reports),
            "raw_selection_outcomes": dict(self.raw_results),
            "evidence_errors": dict(self.failures),
            "worker_counters": counters,
            "flight_qualification": "not_assessed",
        }


def utc_now():
    return datetime.now(timezone.utc)


def poll_slot(started, slot):
    elapsed = time.monotonic() - started
    row = {"slot": slot, "elapsed_s": elapsed, "utc": utc_now().isoformat()}
    if elapsed - slot > MAX_SLOT_DELAY_S:
        row["slot_error"] = "missed_sample_slot"
        return row

    body = None
    try:
        body = read_telemetry()
        row["telemetry"] = decode_object(body)
    except (OSError, ValueError, http.client.HTTPException, RecursionError) as exc:
        row["read_error"] = f"{type(exc).__name__}: {exc}"
        if body is not None:
            row["malformed_body_base64"] = base64.b64encode(body).decode("ascii")
    row["completed_s"] = time.monotonic() - started
    if row["completed_s"] >= slot + 1:
        row["slot_error"] = "late_sample_response"
    return row


def write_json(path, data):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write("\n")


def capture(root, condition):
    folder = root / utc_now().strftime("stationary-%Y%m%dT%H%M%S.%fZ")
    folder.mkdir(mode=0o700, parents=True, exist_ok=False)
    write_json(folder / "condition.json", condition)
    print(f"Recording stationary telemetry to {folder}", flush=True)
    assessment = Assessment(condition)
    interrupted = False

    def request_stop(_signum, _frame):
        nonlocal interrupted
        interrupted = True

    previous_handler = signal.signal(signal.SIGINT, request_stop)
    try:
        with (folder / "targets.jsonl").open("x", encoding="utf-8", buffering=1) as stream:
            started = time.monotonic()
            for slot in range(condition["seconds"] + 1):
                if interrupted:
                    break
                time.sleep(max(0, started + slot - time.monotonic()))
                if interrupted:
                    break
                row = poll_slot(started, slot)
                assessment.observe(row)
                stream.write(json.dumps(row, allow_nan=False) + "\n")
            elapsed = time.monotonic() - started
        report = assessment.summary(elapsed, interrupted)
        report["capture_directory"] = str(folder)
        write_json(folder / "summary.json", report)
        return report
    finally:
        signal.signal(signal.SIGINT, previous_handler)


def main(argv=None):
    args = parse_args(argv)
    os.umask(0o077)
    condition = vars(args) | {
        "endpoint": f"http://{HOST}:{PORT}{TELEMETRY_PATH}",
        "started_utc": utc_now().isoformat(),
        "sample_interval_s": 1,
        "frame_age_limit_ms": FRAME_AGE_LIMIT_MS,
        "acquisition_age_limit_ms": ACQUISITION_AGE_LIMIT_MS,
        "target_age_limit_ms": TARGET_AGE_LIMIT_MS,
        "target_seen_limit_ms": TARGET_SEEN_LIMIT_MS,
    }
    report = capture(Path.home() / "Documents" / "DTR field checks", condition)
    print(json.dumps(report, allow_nan=False))
    if report["interrupted"]:
        return 130
    expected_results = ("intended_target_observed", "no_unexpected_selection_observed")
    return int(not report["evidence_complete"] or report["selection_result"] not in expected_results)


if __name__ == "__main__":
    raise SystemExit(main())
