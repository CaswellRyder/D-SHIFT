"""Offline regression tests for the stationary camera telemetry recorder."""

from copy import deepcopy
from datetime import datetime, timezone
import json
from pathlib import Path
import signal
import tempfile
import unittest
from unittest.mock import Mock, patch

from scripts import record_stationary_target as recorder


def condition(phase="balloon", expect="green_balloon", goal_color=None, allow_avoid_color=None):
    return dict(phase=phase, expect=expect, goal_color=goal_color, scene="Stationary lab scene",
                allow_avoid_color=allow_avoid_color, seconds=2)


def telemetry(index, *, phase="balloon", mission_phase=None, color="orange", intent="SEARCH",
              label=None, status=None, age=14, seen=0, lost_ms=None):
    selected = None if label is None else dict(label=label, age_ms=age, seen_ms=seen, clipped=False)
    wire_target = (None if selected is None else
                   dict(label=label, age_ms=age, seen_ms=seen, follow=False))
    if lost_ms is not None:
        selected = None
    target, avoid = (None, selected) if intent == "AVOID" else (selected, None)
    packet = dict(seq=100 + index, frame_time_s=240.5 + index, intent=intent,
                  target_goal_color=color, schema="pi-esp32-guidance-draft-v1",
                  transport="dry_run", transmitted=False,
                  target=deepcopy(target), avoid=deepcopy(avoid))
    wire = dict(v=1, seq=packet["seq"], phase=mission_phase or phase, goal_color=color, cmd=intent,
                target=wire_target, lost_ms=lost_ms)
    return dict(
        source="camera", ready=True, error=None, phase=phase, goal_color=color, frame_age_ms=22,
        acquisition_age_ms=36,
        metrics=dict(search_count=50 + index, worker_errors=3, worker_restarts=1),
        flight_telemetry=dict(
            coordinates=dict(status=status or ("estimated" if selected is not None else "no_target"),
                             target=deepcopy(target), avoid=deepcopy(avoid), selected=selected),
            outgoing=dict(draft_packet=packet, legacy_jsonl=json.dumps(wire) + "\n"),
        ),
    )


def sample(data):
    return {"telemetry": data}


def assess(config, *rows):
    assessment = recorder.Assessment(config)
    for row in rows:
        assessment.observe(row)
    return assessment.summary(config["seconds"], interrupted=False)


class AssessmentTests(unittest.TestCase):
    def test_capture_phase_fan_and_track_are_balloon_observations(self):
        rows = (
            sample(telemetry(0, mission_phase="capture")),
            sample(telemetry(1, mission_phase="capture", intent="FAN_ON", label="green_balloon",
                             age=800, seen=100)),
            sample(telemetry(2, mission_phase="capture", intent="TRACK", label="green_balloon")),
        )
        report = assess(condition(), *rows)
        self.assertEqual([row["outcome"] for row in rows], ["baseline", "correct", "correct"])
        self.assertEqual(rows[1]["mission_phase"], "capture")
        self.assertEqual(report["accepted_labels"], {"green_balloon": 2})
        self.assertEqual(report["selection_result"], "intended_target_observed")
        self.assertTrue(report["evidence_complete"])
        self.assertEqual(report["flight_qualification"], "not_assessed")

    def test_positive_clean_miss_is_measured_even_with_historic_lost_time(self):
        first, second, last = (sample(telemetry(index)) for index in range(3))
        outgoing = second["telemetry"]["flight_telemetry"]["outgoing"]
        wire = json.loads(outgoing["legacy_jsonl"])
        outgoing["legacy_jsonl"] = json.dumps(dict(wire, lost_ms=10000, search_dir=1))
        report = assess(condition(), first, second, last)
        self.assertTrue(report["evidence_complete"])
        self.assertEqual(report["outcomes"]["missed"], 2)
        self.assertEqual(report["selection_result"], "no_intended_target_observed")

        intended = sample(telemetry(2, intent="TRACK", label="green_balloon"))
        report = assess(condition(), sample(telemetry(0)), sample(telemetry(1)), intended)
        self.assertEqual(report["outcomes"]["missed"], 1)
        self.assertEqual(report["selection_result"], "intended_target_observed")

    def test_wrong_class_and_false_acceptance_have_distinct_counts(self):
        for expectation, outcome in (("green_balloon", "wrong"),
                                     ("none", "accepted_target_in_negative_scene")):
            with self.subTest(expectation=expectation):
                rows = (
                    sample(telemetry(0)),
                    sample(telemetry(1, intent="TRACK", label="purple_balloon")),
                    sample(telemetry(2)),
                )
                report = assess(condition(expect=expectation), *rows)
                self.assertTrue(report["evidence_complete"])
                self.assertEqual(rows[1]["outcome"], outcome)
                self.assertEqual(report["accepted_labels"], {"purple_balloon": 1})
                self.assertEqual(report["selection_result"], "unexpected_selection")

    def test_baseline_raw_violation_fails_selection_without_changing_timed_denominator(self):
        for expectation, outcome in (("green_balloon", "wrong"),
                                     ("none", "accepted_target_in_negative_scene")):
            with self.subTest(expectation=expectation):
                first = sample(telemetry(0, intent="TRACK", label="purple_balloon"))
                report = assess(condition(expect=expectation), first, sample(telemetry(1)),
                                sample(telemetry(2)))
                self.assertTrue(report["evidence_complete"])
                self.assertEqual(first["outcome"], "baseline")
                self.assertEqual(first["raw_selection_outcome"], outcome)
                self.assertEqual(report["baseline_raw_selection_outcome"], outcome)
                self.assertEqual(report["raw_selection_outcomes"], {outcome: 1})
                self.assertEqual(report["raw_selected_labels"], {"purple_balloon": 1})
                self.assertEqual(report["accepted_labels"], {})
                self.assertEqual(report["selection_result"], "unexpected_selection")
                self.assertEqual(report["measured_samples"], 2)
                self.assertEqual(sum(report["outcomes"].values()), report["scheduled_timed_samples"])

    def test_raw_stale_clipped_and_unlocatable_labels_remain_visible(self):
        stale = telemetry(0, intent="TRACK", label="purple_balloon", age=901)
        clipped = telemetry(1, intent="TRACK", label="purple_balloon")
        flight = clipped["flight_telemetry"]
        for value in (flight["coordinates"]["target"], flight["coordinates"]["selected"],
                      flight["outgoing"]["draft_packet"]["target"]):
            value["clipped"] = True
        unlocatable = telemetry(2, intent="TRACK", label="purple_balloon")
        del unlocatable["flight_telemetry"]["coordinates"]
        rows = [sample(data) for data in (stale, clipped, unlocatable)]
        report = assess(condition(), *rows)
        self.assertEqual(report["raw_selected_labels"], {"purple_balloon": 3})
        self.assertEqual(report["raw_selection_outcomes"], {"wrong": 3})
        self.assertEqual(report["selection_result"], "unexpected_selection")
        self.assertEqual(report["accepted_labels"], {})
        self.assertEqual(report["outcomes"]["unavailable"], 2)
        self.assertEqual([row["evidence_errors"] for row in rows], [
            ["target_stale_or_invalid_age"], ["target_clipped_or_unknown"], ["coordinates_missing"],
        ])

    def test_stale_avoidance_is_raw_observed_but_unavailable_for_measurement(self):
        config = condition("goal", "none", "yellow")
        row = sample(telemetry(1, phase="goal", color="yellow", intent="AVOID",
                               label="orange_square", seen=101))
        report = assess(config, sample(telemetry(0, phase="goal", color="yellow")), row,
                        sample(telemetry(2, phase="goal", color="yellow")))
        self.assertEqual(row["outcome"], "unavailable")
        self.assertEqual(report["raw_avoided_labels"], {"orange_square": 1})
        self.assertEqual(report["avoided_labels"], {})
        self.assertEqual(report["raw_selection_outcomes"], {"unexpected_avoidance": 1})
        self.assertEqual(report["selection_result"], "unexpected_selection")

    def test_lost_frozen_sighting_is_a_measured_empty_selection(self):
        for expectation, outcome in (("green_balloon", "missed"), ("none", "correct")):
            with self.subTest(expectation=expectation):
                row = sample(telemetry(1, intent="LOST", label="purple_balloon",
                                       lost_ms=900, age=920, seen=900))
                report = assess(condition(expect=expectation), sample(telemetry(0)), row,
                                sample(telemetry(2)))
                self.assertTrue(report["evidence_complete"])
                self.assertEqual(row["outcome"], outcome)
                self.assertIsNone(row["accepted_label"])
                self.assertEqual(report["raw_selected_labels"], {})
                self.assertEqual(report["raw_frozen_labels"], {"purple_balloon": 1})
                self.assertEqual(report["raw_selection_outcomes"], {})
                self.assertEqual(report["selection_result"], "unexpected_selection")
                self.assertEqual(report["in_window_unexpected_lost_reports"], {"purple_balloon": 1})

    def test_transient_selection_between_polls(self):
        for phase, color, label, expected in (
            ("balloon", "orange", "purple_balloon", "green_balloon"),
            ("goal", "yellow", "yellow_triangle", "none"),
        ):
            config = condition(phase, expected, color, "orange" if phase == "goal" else None)
            params = dict(phase=phase, color=color)
            last = {} if expected == "none" else dict(intent="TRACK", label=expected)
            rep = assess(config, sample(telemetry(0, **params)),
                         sample(telemetry(1, intent="LOST", label=label, lost_ms=600,
                                          age=620, seen=600, **params)),
                         sample(telemetry(2, **last, **params)))
            self.assertTrue(rep["evidence_complete"])
            self.assertEqual(rep["selection_result"], "unexpected_selection")

    def test_lost_sighting_near_start_boundary(self):
        for lost_ms, complete in ((1001, True), (1000, False)):
            rep = assess(condition(expect="none"), sample(telemetry(0)),
                         sample(telemetry(1, intent="LOST", label="green_balloon",
                                          lost_ms=lost_ms, age=1100, seen=1100)),
                         sample(telemetry(2)))
            self.assertEqual(rep["evidence_complete"], complete)
            self.assertEqual(rep["in_window_unexpected_lost_reports"], {})
            if not complete:
                self.assertIn("lost_sighting_overlaps_trial_start", rep["evidence_errors"])

    def test_expected_frozen_report_is_a_miss(self):
        rep = assess(condition(), sample(telemetry(0)),
                     sample(telemetry(1, intent="LOST", label="green_balloon",
                                      lost_ms=500, age=520, seen=500)),
                     sample(telemetry(2, intent="TRACK", label="green_balloon")))
        self.assertEqual(rep["outcomes"]["missed"], 1)
        self.assertEqual(rep["selection_result"], "intended_target_observed")

    def test_frozen_enter_is_visible_without_a_current_goal(self):
        config = condition("goal", "none", "yellow")
        row = sample(telemetry(1, phase="goal", color="yellow", intent="ENTER",
                               label="yellow_circle", lost_ms=200, age=240, seen=200))
        report = assess(config, sample(telemetry(0, phase="goal", color="yellow")), row,
                        sample(telemetry(2, phase="goal", color="yellow")))
        self.assertEqual(report["raw_frozen_labels"], {"yellow_circle": 1})
        self.assertEqual(report["raw_selected_labels"], {"yellow_circle": 1})
        self.assertEqual(report["selection_result"], "unexpected_selection")
        self.assertEqual(row["outcome"], "unavailable")
        self.assertEqual(row["evidence_errors"], ["frozen_enter_target"])

    def test_acquisition_age_is_required_independently_of_publication_age(self):
        for value in (None, True, "30", -1, float("nan"), float("inf"), 2000.01):
            with self.subTest(value=value):
                data = telemetry(1)
                if value is None:
                    del data["acquisition_age_ms"]
                else:
                    data["acquisition_age_ms"] = value
                row = sample(data)
                report = assess(condition(expect="none"), sample(telemetry(0)), row,
                                sample(telemetry(2)))
                self.assertEqual(row["evidence_errors"], ["acquisition_stale_or_invalid_age"])
                self.assertFalse(report["evidence_complete"])
                self.assertEqual(report["outcomes"]["unavailable"], 1)
        data = dict(telemetry(1), acquisition_age_ms=2000)
        report = assess(condition(expect="none"), sample(telemetry(0)), sample(data),
                        sample(telemetry(2)))
        self.assertTrue(report["evidence_complete"])

    def test_missing_first_frame_does_not_consume_timed_denominator(self):
        second = sample(telemetry(1))
        report = assess(condition(expect="none"), {"read_error": "timeout"}, second,
                        sample(telemetry(2)))
        self.assertEqual(second["evidence_errors"], ["timed_frame_has_no_baseline"])
        self.assertEqual(report["baseline_outcome"], "unavailable")
        self.assertEqual(report["outcomes"]["unavailable"], 1)
        self.assertEqual(report["outcomes"]["correct"], 1)
        self.assertEqual(sum(report["outcomes"].values()), report["scheduled_timed_samples"])

    def test_negative_goal_requires_explicit_distractor_for_avoidance(self):
        cases = (
            (None, "orange_square", "unexpected_avoidance"),
            ("orange", "orange_triangle", "correct"),
            ("orange", "yellow_circle", "unexpected_avoidance"),
        )
        for allowed, label, outcome in cases:
            with self.subTest(allowed=allowed, label=label):
                cfg = condition("goal", "none", "yellow", allowed)
                rows = (
                    sample(telemetry(0, phase="goal", color="yellow")),
                    sample(telemetry(1, phase="goal", color="yellow", intent="AVOID", label=label)),
                    sample(telemetry(2, phase="goal", color="yellow")),
                )
                report = assess(cfg, *rows)
                self.assertEqual(rows[1]["outcome"], outcome)
                self.assertIsNone(rows[1]["accepted_label"])
                self.assertEqual(report["avoided_labels"], {label: 1})
                self.assertEqual(report["accepted_labels"], {})
                self.assertEqual(report["outcomes"]["accepted_target_in_negative_scene"], 0)
                expected = ("no_unexpected_selection_observed" if outcome == "correct"
                            else "unexpected_selection")
                self.assertEqual(report["selection_result"], expected)

    def test_goal_shape_must_match_and_avoidance_does_not_count_as_a_miss(self):
        config = condition("goal", "yellow_triangle", "yellow")
        rows = [
            sample(telemetry(0, phase="goal", color="yellow")),
            sample(telemetry(1, phase="goal", color="yellow", intent="ENTER",
                             label="yellow_triangle")),
            sample(telemetry(2, phase="goal", color="yellow", intent="TRACK", label="yellow_square")),
            sample(telemetry(3, phase="goal", color="yellow", intent="AVOID", label="orange_circle")),
        ]
        config["seconds"] = 3
        report = assess(config, *rows)
        self.assertTrue(report["evidence_complete"])
        self.assertEqual([row["outcome"] for row in rows],
                         ["baseline", "correct", "wrong", "unexpected_avoidance"])
        self.assertEqual(report["selection_result"], "unexpected_selection")
        self.assertEqual(report["outcomes"]["missed"], 0)

    def test_lost_stale_geometry_failure_and_malformed_empty_are_unavailable(self):
        lost = telemetry(1, intent="LOST")
        stale = telemetry(1, intent="TRACK", label="green_balloon", age=800.01)
        unseen = telemetry(1, intent="TRACK", label="green_balloon", seen=100.01)
        frame = dict(telemetry(1), frame_age_ms=2000.01)
        geometry = telemetry(1, intent="TRACK", status="geometry_unavailable: lens region")
        missing = telemetry(1)
        del missing["flight_telemetry"]["coordinates"]["selected"]
        clipped = telemetry(1, intent="TRACK", label="green_balloon")
        flight = clipped["flight_telemetry"]
        for value in (flight["coordinates"]["target"], flight["coordinates"]["selected"],
                      flight["outgoing"]["draft_packet"]["target"]):
            value["clipped"] = True
        for data in (lost, stale, unseen, frame, geometry, missing, clipped):
            with self.subTest(data=data):
                for expected, valid_key in (("none", "correct"), ("green_balloon", "missed")):
                    report = assess(condition(expect=expected), sample(telemetry(0)), sample(data),
                                    sample(telemetry(2)))
                    self.assertTrue(report["coverage_complete"])
                    self.assertFalse(report["evidence_complete"])
                    self.assertEqual(report["outcomes"]["unavailable"], 1)
                    self.assertEqual(report["outcomes"][valid_key], 1)

    def test_actor_configuration_must_match_both_sources(self):
        goal = condition("goal", "yellow_square", "yellow")
        for data, error in (
            (dict(telemetry(1, phase="goal", color="yellow"), source="replay"),
             "camera_source_or_readiness"),
            (dict(telemetry(1, phase="goal", color="yellow"), ready=1),
             "camera_source_or_readiness"),
            (dict(telemetry(1, phase="goal", color="yellow"), error="fault"),
             "camera_error_missing_or_reported"),
            (telemetry(1, phase="goal", color="orange"), "goal_color_mismatch"),
            (telemetry(1, phase="goal", color="yellow", mission_phase="capture"),
             "phase_mismatch"),
        ):
            with self.subTest(error=error):
                report = assess(goal, sample(data))
                self.assertEqual(report["evidence_errors"], {error: 1})
        data = telemetry(1, phase="goal", color="yellow")
        data["flight_telemetry"]["outgoing"]["draft_packet"]["target_goal_color"] = "orange"
        self.assertEqual(assess(goal, sample(data))["evidence_errors"], {"goal_color_mismatch": 1})
        self.assertEqual(assess(condition(), sample(telemetry(0)),
                                sample(telemetry(1, color="yellow")))["observed_goal_color"],
                         "orange")

    def test_regression_and_read_gap_cannot_recount_previous_frame(self):
        recovery = sample(telemetry(3))
        rows = (sample(telemetry(2)), {"read_error": "timeout"}, sample(telemetry(1)),
                sample(telemetry(2)), recovery)
        report = assess(condition(), *rows)
        self.assertEqual([row["outcome"] for row in rows],
                         ["baseline", "unavailable", "unavailable", "unavailable", "missed"])
        self.assertEqual(report["evidence_errors"]["frame_repeated_or_regressed"], 2)
        self.assertEqual(report["worker_counters"]["search_count"]["resets"], 1)
        self.assertFalse(report["coverage_complete"])

    def test_stalled_search_and_worker_failures_are_unavailable(self):
        stalled = telemetry(1)
        stalled["metrics"]["search_count"] = 50
        fault = telemetry(2)
        fault["metrics"].update(worker_errors=4, worker_restarts=0)
        report = assess(condition(), sample(telemetry(0)), sample(stalled), sample(fault))
        self.assertEqual(report["outcomes"]["unavailable"], 2)
        self.assertEqual(report["selection_result"], "no_measurements")
        self.assertEqual(report["worker_counters"]["worker_errors"]["increase"], 1)
        self.assertEqual(report["worker_counters"]["worker_restarts"]["resets"], 1)

        missing = telemetry(1)
        missing["metrics"]["worker_errors"] = True
        report = assess(condition(), sample(telemetry(0)), sample(missing), sample(telemetry(2)))
        self.assertEqual(report["evidence_errors"], {"worker_errors_missing_or_invalid": 1})


class CaptureTests(unittest.TestCase):
    def test_get_is_fixed_and_redirect_is_rejected(self):
        connection = Mock()
        connection.getresponse.return_value.status = 302
        with patch.object(recorder.http.client, "HTTPConnection", return_value=connection) as http:
            with self.assertRaisesRegex(ValueError, "HTTP 302"):
                recorder.read_telemetry()
        http.assert_called_once_with("127.0.0.1", 8771, timeout=0.75)
        connection.request.assert_called_once_with("GET", "/api/telemetry")
        connection.getresponse.return_value.read.assert_not_called()
        connection.close.assert_called_once_with()

    def test_fixed_duration_covers_both_ends_and_writes_exclusively(self):
        clock = [100.0]

        def sleep(seconds):
            clock[0] += seconds

        raw = [telemetry(i, intent="TRACK", label="green_balloon") for i in range(3)]
        config = condition()
        with (tempfile.TemporaryDirectory() as temp,
              patch.object(recorder, "utc_now", return_value=datetime(2026, 12, 6, tzinfo=timezone.utc)),
              patch.object(recorder.time, "monotonic", side_effect=lambda: clock[0]),
              patch.object(recorder.time, "sleep", side_effect=sleep),
              patch.object(recorder, "read_telemetry",
                           side_effect=[json.dumps(data).encode() for data in raw])):
            root = Path(temp)
            report = recorder.capture(root, config)
            folder = Path(report["capture_directory"])
            rows = [json.loads(line) for line in (folder / "targets.jsonl").read_text().splitlines()]
            self.assertEqual([row["elapsed_s"] for row in rows], [0, 1, 2])
            self.assertEqual([row["telemetry"] for row in rows], raw)
            self.assertEqual(json.loads((folder / "condition.json").read_text()), config)
            self.assertTrue(report["duration_complete"])
            self.assertTrue(report["coverage_complete"])
            self.assertTrue(report["evidence_complete"])
            with self.assertRaises(FileExistsError):
                recorder.capture(root, config)
            self.assertEqual(json.loads((folder / "summary.json").read_text()), report)

    def test_sigint_finishes_the_current_row_and_keeps_summary_in_sync(self):
        observe = recorder.Assessment.observe
        previous_handler = signal.getsignal(signal.SIGINT)

        def observe_then_interrupt(assessment, row):
            observe(assessment, row)
            signal.raise_signal(signal.SIGINT)

        with (tempfile.TemporaryDirectory() as temp,
              patch.object(recorder, "read_telemetry",
                           return_value=json.dumps(telemetry(0)).encode()) as read,
              patch.object(recorder.Assessment, "observe", observe_then_interrupt)):
            report = recorder.capture(Path(temp), condition())
            folder = Path(report["capture_directory"])
            rows = (folder / "targets.jsonl").read_text().splitlines()
        read.assert_called_once_with()
        self.assertEqual(signal.getsignal(signal.SIGINT), previous_handler)
        self.assertTrue(report["interrupted"])
        self.assertFalse(report["duration_complete"])
        self.assertFalse(report["coverage_complete"])
        self.assertEqual(report["recorded_samples"], len(rows))
        self.assertEqual(report["recorded_timed_samples"], 0)
        self.assertEqual(json.loads(rows[0])["outcome"], "baseline")

    def test_late_or_malformed_polls_are_incomplete(self):
        data = json.dumps(telemetry(1)).encode()
        with (patch.object(recorder.time, "monotonic", side_effect=[1.4, 2.1, 2.6, 3, 3.1]),
              patch.object(recorder, "read_telemetry", side_effect=[data, b'{"broken":NaN}']) as read):
            late, missed, malformed = (recorder.poll_slot(0, index) for index in (1, 2, 3))
        self.assertEqual(read.call_count, 2)
        self.assertEqual(late["slot_error"], "late_sample_response")
        self.assertEqual(missed["slot_error"], "missed_sample_slot")
        self.assertIn("nonfinite JSON number", malformed["read_error"])
        self.assertIn("malformed_body_base64", malformed)

    def test_exit_requires_coverage_and_selection_result(self):
        for complete, selection, status in (
            (True, "intended_target_observed", 0),
            (True, "no_unexpected_selection_observed", 0),
            (False, "intended_target_observed", 1),
            (True, "unexpected_selection", 1),
            (True, "no_intended_target_observed", 1),
        ):
            report = dict(evidence_complete=complete, selection_result=selection, interrupted=False)
            with (patch.object(recorder, "capture", return_value=report),
                  patch.object(recorder.os, "umask"),
                  patch("builtins.print")):
                self.assertEqual(recorder.main([
                    "--phase", "balloon", "--expect", "green_balloon", "--scene", "green balloon",
                ]), status)

    def test_cli_requires_specific_scene_class_and_goal_color(self):
        args = ["--phase", "goal", "--goal-color", "yellow", "--scene", "orange goal distractor"]
        parsed = recorder.parse_args(args + ["--expect", "none", "--allow-avoid-color", "orange"])
        self.assertEqual(parsed.allow_avoid_color, "orange")
        invalid = (
            ["--phase", "balloon", "--expect", "green_balloon", "--scene", " "],
            ["--phase", "balloon", "--expect", "yellow_square", "--scene", "yellow hoop"],
            ["--phase", "goal", "--expect", "none", "--scene", "empty wall"],
            args + ["--expect", "yellow_goal"],
            args + ["--expect", "orange_square"],
            args + ["--expect", "yellow_square", "--allow-avoid-color", "orange"],
            args + ["--expect", "none", "--allow-avoid-color", "yellow"],
        )
        with patch("sys.stderr"):
            for arguments in invalid:
                with self.subTest(arguments=arguments), self.assertRaises(SystemExit) as exit_code:
                    recorder.parse_args(arguments)
                self.assertEqual(exit_code.exception.code, 2)


if __name__ == "__main__":
    unittest.main()
