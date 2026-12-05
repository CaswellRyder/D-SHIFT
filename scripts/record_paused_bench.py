"""Record PAUSE telemetry once per second using the MacBook station's read-only API."""

import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import http.client
import json
import math
import os
from pathlib import Path
import signal
import statistics
import time

HOST = "127.0.0.1"
PORT = 8782
PATH = "/api/state"
MAX_BODY = 64 * 1024
REQUEST_TIMEOUT = 0.75
MAX_SLOT_DELAY = 0.5
# Laptop State/currentESP, vision source freshness, and firmware E1 watchdog.
LINK_AGE_LIMIT_MS = 750
CAMERA_AGE_LIMIT_MS = 2000
E1_AGE_LIMIT_MS = 250


def decode(payload):
    def number(value):
        result = float(value)
        if not math.isfinite(result):
            raise ValueError("nonfinite JSON number")
        return result

    row = json.loads(payload, parse_float=number, parse_constant=number)
    if not isinstance(row, dict):
        raise ValueError("expected a JSON object")
    return row


def request_timeout(_signum, _frame):
    raise TimeoutError("station poll exceeded 750 ms")


def read_state():
    # A direct loopback connection ignores proxy environment variables and redirects.
    conn = http.client.HTTPConnection(HOST, PORT, timeout=REQUEST_TIMEOUT)
    previous_handler = signal.signal(signal.SIGALRM, request_timeout)
    signal.setitimer(signal.ITIMER_REAL, REQUEST_TIMEOUT)
    try:
        conn.request("GET", PATH)
        response = conn.getresponse()
        if response.status != 200:
            raise ValueError(f"HTTP {response.status}")
        data = response.read(MAX_BODY + 1)
        if len(data) > MAX_BODY:
            raise ValueError("station response exceeds 64 KiB")
        return decode(data)
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous_handler)
        conn.close()


def obj(value):
    return value if isinstance(value, dict) else {}


def numeric(value):
    return type(value) in (int, float) and abs(value) <= 2 ** 64


def uint(value, bits):
    return type(value) is int and 0 <= value < 2 ** bits


def age(value, limit, *, inclusive=False):
    return numeric(value) and 0 <= value <= limit and (inclusive or value < limit)


def station_sample(state):
    telemetry = obj(state.get("telemetry"))
    generation = state.get("input_generation")
    generation_tag = None
    if isinstance(generation, str) and generation.isascii() and generation.isdecimal():
        generation_tag = hashlib.sha256(generation.encode("ascii")).hexdigest()
    return {
        "generation_tag": generation_tag,
        "control_epoch": telemetry.get("control_epoch"),
        "manual_hold": obj(telemetry.get("manual")).get("hold"),
        "station_connected": state.get("connected"),
        "station_age_ms": state.get("age_ms"),
        "esp_connected": state.get("esp_connected"),
        "telemetry_esp_connected": telemetry.get("esp_connected"),
        "pause_requested": state.get("pause_requested"),
        "pause_status": state.get("pause_status"),
        "input_inhibited": state.get("input_inhibited"),
        "estop_requested": state.get("estop_requested"),
        "estop_status": state.get("estop_status"),
        "pi_paused": telemetry.get("bench_paused"),
        "pi_estop": telemetry.get("bench_estop"),
        "auto_active": telemetry.get("auto_active"),
        "local_journal_ok": state.get("local_journal_ok"),
        "pi_journal_ok": telemetry.get("journal_ok"),
        "controller_mode": state.get("controller_actual"),
        "status": state.get("esp_status"),
        "camera": telemetry.get("vision"),
        "cpu_temp_c": telemetry.get("cpu_temp_c"),
    }


def sample_checks(row, legacy):
    status, camera = obj(row.get("status")), obj(row.get("camera"))
    checks = {
        "station_connected": row.get("station_connected") is True,
        "controller_connected": status.get("connected") is True,
        "pause_confirmed": (
            row.get("pause_status") == "confirmed" and row.get("input_inhibited") is True
            and row.get("controller_mode") == status.get("mode") == "pause"
        ),
        "disarmed": status.get("armed") is False and status.get("fan_active") is False,
        "physical_enable_open": status.get("physical_enable") is False,
        "switch_cycle_status_present": type(status.get("needs_switch_cycle")) is bool,
        "estop_clear": status.get("estop_latched") is False,
        "manual_input_clear": status.get("manual_fresh") is False,
        "failsafe_clear": status.get("failsafe") is False,
        "controller_owner": status.get("owner") == "none",
        "controller_age": age(status.get("age_ms"), LINK_AGE_LIMIT_MS),
        "e1_age": age(status.get("e1_age_ms"), E1_AGE_LIMIT_MS, inclusive=True),
        "e1_ack": (
            status.get("ack_magic") == "E1" and status.get("ack_result") == "APPLIED"
            and status.get("reject_reason") == "NONE" and uint(status.get("last_e1_seq"), 16)
            and status.get("ack_seq") == status.get("last_e1_seq")
        ),
        "controller_error_status_present": isinstance(status.get("last_error"), str),
        "journal_ok": row.get("local_journal_ok") is True and row.get("pi_journal_ok") is True,
        "camera_ready": camera.get("ready") is True and camera.get("source") == "camera",
        "camera_age": age(camera.get("age_ms"), CAMERA_AGE_LIMIT_MS, inclusive=True),
        # Vision.Error is omitted by the Go JSON contract when it is empty.
        "camera_error_clear": camera.get("error", "") == "",
        "fps_present": numeric(camera.get("fps")) and camera["fps"] > 0,
        "cpu_temp_present": numeric(row.get("cpu_temp_c")),
    }
    if not legacy:
        checks.update(
            station_age=age(row.get("station_age_ms"), LINK_AGE_LIMIT_MS),
            esp_connected=row.get("esp_connected") is True and row.get("telemetry_esp_connected") is True,
            pause_requested=row.get("pause_requested") is True and row.get("pi_paused") is True,
            station_estop_clear=(
                row.get("estop_requested") is False and row.get("estop_status") == "clear"
                and row.get("pi_estop") is False
            ),
            auto_inactive=row.get("auto_active") is False,
            manual_hold_clear=row.get("manual_hold") is False,
            control_epoch_present=uint(row.get("control_epoch"), 64),
            generation_present=row.get("generation_tag") is not None,
            e2_sequence_present=uint(status.get("last_e2_seq"), 16),
        )
    return checks


class Assessment:
    def __init__(self, seconds, *, legacy=False):
        self.expected = seconds + 1
        self.legacy = legacy
        self.faults = Counter()
        self.metrics = {name: [] for name in ("station_age_ms", "controller_age_ms",
                                              "e1_age_ms", "camera_age_ms", "fps", "cpu_temp_c")}
        self.rows = self.responses = self.timed_slots = 0
        self.first_elapsed = self.last_elapsed = self.max_gap = None
        self.control_watermarks = None
        self.first_counter = {}
        self.last_counter = {}
        self.e1_wraps = self.new_bus_errors = self.bus_error_resets = 0
        self.switch_cycle_required_samples = 0
        self.first_controller_error = self.last_controller_error = None

    def observe(self, row):
        index = self.rows
        self.rows += 1
        failed = set()
        elapsed = row.get("elapsed")
        if numeric(elapsed) and elapsed >= 0:
            if self.first_elapsed is None:
                self.first_elapsed = elapsed
            if self.last_elapsed is not None:
                gap = elapsed - self.last_elapsed
                if gap <= 0:
                    failed.add("timestamps_not_increasing")
                else:
                    self.max_gap = max(self.max_gap or 0, gap)
            self.last_elapsed = elapsed
            if abs(elapsed - index) <= MAX_SLOT_DELAY:
                self.timed_slots += 1
            else:
                failed.add("slot_outside_window")
        else:
            failed.add("timestamp_missing")

        if row.get("read_error") is not None or row.get("missed_slot") is True:
            failed.add("missed_slot" if row.get("missed_slot") is True else "read_error")
        else:
            self.responses += 1
            failed.update(name for name, ok in sample_checks(row, self.legacy).items() if not ok)
            if obj(row.get("status")).get("needs_switch_cycle") is True:
                self.switch_cycle_required_samples += 1
            inherited = row.get("failed_checks")
            if self.legacy and inherited != []:
                failed.add("legacy_recorder_reported_failure")
            self.observe_counters(row, failed)
            self.observe_metrics(row)
            if not self.legacy:
                watermarks = (row.get("generation_tag"), row.get("control_epoch"),
                              obj(row.get("status")).get("last_e2_seq"))
                if self.control_watermarks is not None and self.control_watermarks != watermarks:
                    failed.add("control_changed_during_pause")
                self.control_watermarks = watermarks
                request_ms = row.get("request_ms")
                if not age(request_ms, REQUEST_TIMEOUT * 1000, inclusive=True):
                    failed.add("read_duration")
        self.faults.update(failed)
        return sorted(failed)

    def observe_counters(self, row, failed):
        status, camera = obj(row.get("status")), obj(row.get("camera"))
        error = status.get("last_error")
        if isinstance(error, str):
            if self.first_controller_error is None:
                self.first_controller_error = error
            elif error != self.last_controller_error:
                failed.add("controller_error_changed")
            self.last_controller_error = error
        counters = {"ack_seq": (status.get("ack_seq"), 16),
                    "frame": (camera.get("frame"), 64),
                    "bus_errors": (status.get("bus_errors"), 64)}
        for name, (value, bits) in counters.items():
            if not uint(value, bits):
                failed.add(name + "_missing_or_invalid")
                continue
            previous = self.last_counter.get(name)
            self.first_counter.setdefault(name, value)
            self.last_counter[name] = value
            if previous is None:
                continue
            if name == "ack_seq":
                step = (value - previous) % 65536
                if not 0 < step < 32768:
                    failed.add("ack_seq_repeated" if not step else "ack_seq_reversed_or_ambiguous")
                elif value < previous:
                    self.e1_wraps += 1
            elif name == "frame" and value <= previous:
                failed.add("frame_repeated" if value == previous else "frame_reversed_or_reset")
            elif name == "bus_errors":
                if value < previous:
                    self.bus_error_resets += 1
                    failed.add("bus_error_counter_decreased")
                elif value > previous:
                    self.new_bus_errors += value - previous
                    failed.add("new_bus_errors")

    def observe_metrics(self, row):
        status, camera = obj(row.get("status")), obj(row.get("camera"))
        values = (row.get("station_age_ms"), status.get("age_ms"), status.get("e1_age_ms"),
                  camera.get("age_ms"), camera.get("fps"), row.get("cpu_temp_c"))
        for series, value in zip(self.metrics.values(), values):
            if numeric(value):
                series.append(value)

    def summary(self, *, interrupted=False):
        covered = self.expected == self.rows == self.responses == self.timed_slots
        healthy = covered and not self.faults and not interrupted
        return {
            "result": ("legacy_unverified" if self.legacy else "passed") if healthy else "failed",
            "passed": healthy and not self.legacy,
            "interrupted": interrupted,
            "coverage_complete": covered,
            "expected_slots": self.expected,
            "rows": self.rows,
            "responses": self.responses,
            "timed_slots": self.timed_slots,
            "first_elapsed_s": self.first_elapsed,
            "last_elapsed_s": self.last_elapsed,
            "max_sample_gap_s": self.max_gap,
            "failed_checks": dict(self.faults),
            "first_observed_counters": self.first_counter,
            "last_observed_counters": self.last_counter,
            "first_reported_controller_error": self.first_controller_error,
            "last_reported_controller_error": self.last_controller_error,
            "observed_e1_wraps": self.e1_wraps,
            "observed_bus_error_increase": self.new_bus_errors,
            "observed_bus_error_resets": self.bus_error_resets,
            "switch_cycle_required_samples": self.switch_cycle_required_samples,
            "metrics": {
                name: {"count": len(series), "min": min(series), "median": statistics.median(series),
                       "max": max(series)}
                for name, series in self.metrics.items() if series
            },
            "scope": "Sampled PAUSE telemetry from the laptop station",
        }


def utc_now():
    return datetime.now(timezone.utc)


def capture(root, seconds, should_stop):
    folder = root / utc_now().strftime("paused-%Y%m%dT%H%M%S.%fZ")
    folder.mkdir(mode=0o700, parents=True, exist_ok=False)
    print(f"Recording PAUSE telemetry to {folder}", flush=True)
    assessment = Assessment(seconds)
    started = time.monotonic()
    with (folder / "samples.jsonl").open("x", encoding="utf-8") as out:
        for index in range(seconds + 1):
            if should_stop():
                break
            time.sleep(max(0, started + index - time.monotonic()))
            if should_stop():
                break
            tick = time.monotonic()
            row = {"elapsed": tick - started, "utc": utc_now().isoformat(), "slot": index}
            if row["elapsed"] - index > MAX_SLOT_DELAY:
                row["missed_slot"] = True
            else:
                try:
                    row.update(station_sample(read_state()))
                except (OSError, ValueError, http.client.HTTPException) as exc:
                    row["read_error"] = str(exc)
                row["request_ms"] = 1000 * (time.monotonic() - tick)
            row["failed_checks"] = assessment.observe(row)
            out.write(json.dumps(row, allow_nan=False) + "\n")
            out.flush()
    report = assessment.summary(interrupted=should_stop())
    report["endpoint"] = f"http://{HOST}:{PORT}{PATH}"
    report["capture_directory"] = str(folder)
    (folder / "summary.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def analyze_legacy(path, seconds):
    assessment = Assessment(seconds, legacy=True)
    with path.open("rb") as stream:
        # Freeze the observed prefix even when the original recorder is still appending.
        snapshot = stream.read(os.fstat(stream.fileno()).st_size)
    for line in snapshot.splitlines(keepends=True):
        try:
            if not line.endswith(b"\n"):
                raise ValueError("partial JSONL row")
            row = decode(line)
        except ValueError:
            row = {"read_error": "invalid JSONL row"}
        assessment.observe(row)
    report = assessment.summary()
    report["snapshot_sha256"] = hashlib.sha256(snapshot).hexdigest()
    report["unrecorded_legacy_checks"] = [
        "station_age", "esp_connected", "pause_requested", "station_estop_clear",
        "auto_inactive", "manual_hold_clear", "control_watermarks", "read_duration",
    ]
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=300, help="capture duration (default 300)")
    parser.add_argument("--output-root", type=Path, default=Path.home() / "DTR Bench Captures",
                        help="parent of the new dated evidence folder")
    parser.add_argument("--analyze-legacy", type=Path, metavar="SAMPLES_JSONL",
                        help="check a quick-recorder log offline")
    args = parser.parse_args()
    if not 2 <= args.seconds <= 3600:
        parser.error("--seconds must be between 2 and 3600")
    try:
        if args.analyze_legacy is not None:
            report = analyze_legacy(args.analyze_legacy, args.seconds)
        else:
            stopped = False

            def stop(_signum, _frame):
                nonlocal stopped
                stopped = True

            signal.signal(signal.SIGINT, stop)
            signal.signal(signal.SIGTERM, stop)
            report = capture(args.output_root, args.seconds, lambda: stopped)
    except OSError as exc:
        parser.exit(1, f"{exc}\n")
    print(json.dumps(report, indent=2))
    if report["interrupted"]:
        return 130
    if report["result"] == "legacy_unverified":
        return 2
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
