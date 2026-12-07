"""Focused regression tests for the paused bench recorder."""

import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from scripts import record_paused_bench as bench


def ready_state(index=0):
    seq = (65535 + index) % 65536
    return {
        "connected": True, "esp_connected": True, "age_ms": 120,
        "pause_requested": True, "pause_status": "confirmed", "input_inhibited": True,
        "estop_requested": False, "estop_status": "clear", "controller_actual": "pause",
        "local_journal_ok": True, "input_generation": "12345",
        "telemetry": {
            "esp_connected": True, "bench_paused": True, "bench_estop": False,
            "manual": {"hold": False}, "control_epoch": 3,
            "auto_active": False, "journal_ok": True, "cpu_temp_c": 45,
            "vision": {"ready": True, "source": "camera", "age_ms": 200, "fps": 20,
                       "frame": 100 + index},
        },
        "esp_status": {
            "connected": True, "age_ms": 130, "e1_age_ms": 4, "mode": "pause", "owner": "none",
            "armed": False, "fan_active": False, "failsafe": False, "estop_latched": False,
            "manual_fresh": False, "needs_switch_cycle": False, "physical_enable": False,
            "ack_magic": "E1", "ack_result": "APPLIED", "reject_reason": "NONE",
            "ack_seq": seq, "last_e1_seq": seq, "last_e2_seq": 0, "bus_errors": 0, "last_error": "",
        },
    }


def sample(index, state=None):
    return dict(bench.station_sample(ready_state(index) if state is None else state),
                elapsed=index, request_ms=3)


class AssessmentTest(unittest.TestCase):
    def test_fresh_pause_and_unsigned_wrap(self):
        assessment = bench.Assessment(2)
        for index in range(3):
            self.assertEqual(assessment.observe(sample(index)), [])
        report = assessment.summary()
        self.assertTrue(report["passed"])
        self.assertEqual(report["observed_e1_wraps"], 1)
        self.assertEqual(report["observed_bus_error_increase"], 0)

    def test_paused_restart_interlock_is_reported_without_requiring_a_cycle(self):
        assessment = bench.Assessment(2)
        for index in range(3):
            state = ready_state(index)
            state["age_ms"] = 749
            state["esp_status"].update(needs_switch_cycle=True, e1_age_ms=250, age_ms=749)
            state["telemetry"]["vision"]["age_ms"] = 2000
            self.assertEqual(assessment.observe(sample(index, state)), [])
        report = assessment.summary()
        self.assertTrue(report["passed"])
        self.assertEqual(report["switch_cycle_required_samples"], 3)

    def test_intervening_commands_or_session_replacement_fail(self):
        for field in ("generation_tag", "control_epoch", "last_e2_seq"):
            with self.subTest(field=field):
                a = bench.Assessment(2)
                a.observe(sample(0))
                row = sample(1)
                if field == "last_e2_seq":
                    row["status"][field] = 12
                else:
                    row[field] = "changed" if field == "generation_tag" else 4
                self.assertIn("control_changed_during_pause", a.observe(row))

    def test_pi_unpaused_and_invalid_metrics_fail(self):
        row = sample(0)
        row.update(pi_paused=False, manual_hold=True, request_ms=751)
        row["camera"]["fps"] = 0
        self.assertEqual(set(bench.Assessment(2).observe(row)),
                         {"pause_requested", "manual_hold_clear", "read_duration", "fps_present"})

    def test_missing_fields_stale_source_and_enable_hazards_fail(self):
        state = ready_state()
        state.pop("esp_connected")
        state["age_ms"] = 750
        state["esp_status"].pop("last_error")
        state["esp_status"].update(bus_errors=True, ack_seq=None, age_ms=750, e1_age_ms=251,
                                   physical_enable=True, needs_switch_cycle=None)
        state["telemetry"]["vision"].update(error=None, age_ms=2000.1, frame=None)
        failed = bench.Assessment(2).observe(sample(0, state))
        self.assertEqual(set(failed), {
            "esp_connected", "station_age", "controller_error_status_present",
            "bus_errors_missing_or_invalid",
            "controller_age", "e1_age", "physical_enable_open", "switch_cycle_status_present",
            "camera_age", "camera_error_clear", "frame_missing_or_invalid", "e1_ack",
            "ack_seq_missing_or_invalid",
        })

    def test_historical_bus_error_is_visible_and_new_fault_fails(self):
        assessment = bench.Assessment(2)
        changing = bench.Assessment(2)
        for index in range(3):
            state = ready_state(index)
            state["esp_status"].update(bus_errors=2, last_error="E1 write")
            self.assertEqual(assessment.observe(sample(index, state)), [])
            if index < 2:
                changing.observe(sample(index, state))
        report = assessment.summary()
        self.assertTrue(report["passed"])
        self.assertEqual(report["first_observed_counters"]["bus_errors"], 2)
        self.assertEqual(report["first_reported_controller_error"], "E1 write")
        self.assertEqual(report["last_reported_controller_error"], "E1 write")
        self.assertEqual(report["observed_bus_error_increase"], 0)

        state = ready_state(2)
        state["esp_status"].update(bus_errors=3, last_error="E3 read after E1")
        self.assertEqual(changing.observe(sample(2, state)),
                         ["controller_error_changed", "new_bus_errors"])
        report = changing.summary()
        self.assertTrue(report["coverage_complete"])
        self.assertFalse(report["passed"])
        self.assertEqual(report["observed_bus_error_increase"], 1)
        self.assertEqual(report["last_reported_controller_error"], "E3 read after E1")

    def test_repeated_counters_across_timeout_and_bus_reset_remain_failures(self):
        assessment = bench.Assessment(4)
        assessment.observe(sample(0))
        assessment.observe({"elapsed": 1, "read_error": "timed out"})
        fault = ready_state()
        fault["esp_status"]["bus_errors"] = 3
        self.assertEqual(set(assessment.observe(sample(2, fault))),
                         {"ack_seq_repeated", "frame_repeated", "new_bus_errors"})
        self.assertIn("bus_error_counter_decreased", assessment.observe(sample(3)))
        assessment.observe({"elapsed": 4.8, "missed_slot": True})
        report = assessment.summary()
        self.assertFalse(report["passed"])
        self.assertFalse(report["coverage_complete"])
        self.assertEqual(report["responses"], 3)
        self.assertEqual(report["observed_bus_error_increase"], 3)
        self.assertEqual(report["observed_bus_error_resets"], 1)
        self.assertIn("slot_outside_window", report["failed_checks"])

    def test_legacy_snapshot_cannot_pass_and_partial_tail_fails_coverage(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "samples.jsonl"
            rows = [dict(sample(index), failed_checks=[]) for index in range(3)]
            original = "".join(json.dumps(row) + "\n" for row in rows)
            path.write_text(original)
            report = bench.analyze_legacy(path, 2)
            self.assertEqual(report["result"], "legacy_unverified")
            self.assertTrue(report["coverage_complete"])
            self.assertFalse(report["passed"])
            self.assertEqual(path.read_text(), original)
            path.write_text(original + '{"elapsed":')
            report = bench.analyze_legacy(path, 2)
            self.assertEqual(report["result"], "failed")
            self.assertFalse(report["coverage_complete"])

    def test_stop_keeps_partial_capture_without_another_request(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            with patch.object(bench, "read_state", return_value=ready_state()) as read:
                report = bench.capture(root, 2, lambda: read.call_count > 0)
            read.assert_called_once_with()
            path = Path(report["capture_directory"])
            self.assertTrue(report["interrupted"])
            self.assertFalse(report["passed"])
            self.assertEqual(report["rows"], 1)
            self.assertEqual(len((path / "samples.jsonl").read_text().splitlines()), 1)
            self.assertEqual(json.loads((path / "summary.json").read_text()), report)


class ReadStateTest(unittest.TestCase):
    def test_only_fixed_loopback_get_and_no_redirect(self):
        connection = Mock()
        connection.getresponse.return_value.status = 302
        with patch.object(bench.http.client, "HTTPConnection", return_value=connection) as http:
            with self.assertRaisesRegex(ValueError, "HTTP 302"):
                bench.read_state()
        http.assert_called_once_with("127.0.0.1", 8782, timeout=0.75)
        connection.request.assert_called_once_with("GET", "/api/state")
        connection.getresponse.return_value.read.assert_not_called()
        connection.close.assert_called_once_with()


if __name__ == "__main__":
    unittest.main()
