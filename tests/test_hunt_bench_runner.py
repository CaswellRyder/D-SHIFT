import io
import json
import socket
import stat

import pytest

from scripts import run_balloon_hunt_bench as runner


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, duration):
        self.now += duration


class Client:
    def __init__(self, clock, outcomes=None, delay=0):
        self.clock = clock
        self.calls = []
        self.outcomes = iter(outcomes or [])
        self.delay = delay
        self.connections = 0

    def connect(self):
        self.connections += 1
        return runner.BENCH

    def mission(self, op, packet, timeout):
        self.calls.append((self.clock(), op, packet, timeout))
        self.clock.now += self.delay
        outcome = next(self.outcomes, "QUEUED_BENCH")
        if isinstance(outcome, Exception):
            raise outcome
        return dict(status=outcome, **runner.BENCH)


def test_offline_all_packets_without_socket(monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail("offline opened a socket")
    monkeypatch.setattr(socket, "socket", forbidden)
    result = runner.run()
    assert result["status"] == "complete"
    assert result["validated"] == result["scheduled"] == 400
    assert result["sent"] == result["accepted"] == 0
    assert result["fixture_sha256"] == runner.run()["fixture_sha256"]


def test_persistent_complete_run_and_real_e2_payloads(monkeypatch):
    monkeypatch.setattr(runner.secrets, "randbelow", lambda maximum: 42)
    clock = Clock()
    client = Client(clock)
    result = runner.run(client, op=255, clock=clock, sleep=clock.sleep)
    assert result["status"] == "complete"
    assert result["accepted"] == result["sent"] == 400
    assert client.connections == 1
    decoded = [runner.decode_sim(call[2]) for call in client.calls]
    assert [sample["seq"] for sample in decoded] == list(range(400))
    assert decoded[0]["session"] == 43
    assert all(b[0] - a[0] >= 0.05 - 1e-10 for a, b in zip(client.calls, client.calls[1:]))


@pytest.mark.parametrize("outcome,counter", [(TimeoutError("secret"), "unknown"),
                                            (OSError("secret"), "unknown"),
                                            ("BUSY", "rejected")])
def test_failed_acceptance_stops_without_reconnect_or_replay(outcome, counter):
    clock = Clock()
    client = Client(clock, [outcome])
    log = io.StringIO()
    result = runner.run(client, op=255, clock=clock, sleep=clock.sleep, log=log)
    assert result["status"] == "incomplete" and result[counter] == 1
    assert result["accepted"] == 0 and len(client.calls) == client.connections == 1
    assert "secret" not in log.getvalue()
    assert all(json.loads(line)["applied"] is False for line in log.getvalue().splitlines())


def test_delayed_responses_skip_stale_slots_without_burst():
    clock = Clock()
    client = Client(clock, delay=0.18)
    result = runner.run(client, op=255, clock=clock, sleep=clock.sleep)
    assert result["status"] == "incomplete" and result["skipped"] > 0
    assert result["accepted"] + result["skipped"] == 400
    assert all(b[0] - a[0] >= 0.18 - 1e-10 for a, b in zip(client.calls, client.calls[1:]))


def test_cancel_during_wait():
    clock = Clock()
    client = Client(clock)
    result = runner.run(client, op=255, clock=clock, sleep=clock.sleep,
                        cancelled=lambda: clock.now >= 0.02)
    assert result["status"] == "cancelled" and len(client.calls) == 1


def test_slow_bench_replay_preserves_source_samples_and_reports_actual_schedule():
    clock = Clock()
    client = Client(clock, delay=0.07)
    result = runner.run(client, op=255, clock=clock, sleep=clock.sleep,
                        interval_ms=100, ack_timeout_ms=150)
    assert result["status"] == "complete" and result["accepted"] == 400
    assert result["source_scenario_duration_ms"] == 20000
    assert result["requested_replay_duration_ms"] == 40000
    assert result["elapsed_seconds"] >= 39.9
    assert [runner.decode_sim(call[2])["seq"] for call in client.calls] == list(range(400))
    assert all(call[3] == 0.15 for call in client.calls)


def test_paced_recording_stretches_time_without_discarding_or_bursting_samples():
    clock = Clock()
    client = Client(clock, delay=0.18)
    result = runner.run(client, op=255, clock=clock, sleep=clock.sleep,
                        interval_ms=100, ack_timeout_ms=200, paced=True)
    assert result["status"] == "complete" and result["accepted"] == 400
    assert result["skipped"] == 0 and result["timing_mode"] == "paced_recording"
    assert result["elapsed_seconds"] >= 72
    assert all(b[0] - a[0] >= 0.18 - 1e-10 for a, b in zip(client.calls, client.calls[1:]))


def test_log_failure_after_acceptance_preserves_known_outcome_and_stops():
    class FailedLog(io.StringIO):
        def write(self, text):
            if '"event": "start"' not in text:
                raise OSError("private disk failure")
            return super().write(text)
    clock = Clock()
    client = Client(clock)
    result = runner.run(client, op=255, clock=clock, sleep=clock.sleep, log=FailedLog())
    assert result["status"] == "incomplete" and result["log_failed"]
    assert result["sent"] == result["accepted"] == 1 and result["unknown"] == 0
    assert len(client.calls) == 1 and "private disk failure" not in json.dumps(result)


def test_clock_crosses_wait_boundary_without_negative_sleep():
    class AdvancingClock(Clock):
        def __call__(self):
            self.now += 0.0002
            return self.now
        def sleep(self, duration):
            assert duration > 0
            super().sleep(duration)
    clock = AdvancingClock()
    client = Client(clock)
    result = runner.run(client, op=255, clock=clock, sleep=clock.sleep, paced=True)
    assert result["status"] == "complete" and result["accepted"] == 400


@pytest.mark.parametrize("options", [{"interval_ms": 0}, {"interval_ms": 300},
                                     {"ack_timeout_ms": 300}, {"interval_ms": True}])
def test_invalid_timing_rejected_before_session(options):
    clock = Clock()
    client = Client(clock)
    with pytest.raises(ValueError):
        runner.run(client, op=255, clock=clock, sleep=clock.sleep, **options)
    assert client.connections == 0


def test_private_log_exclusive_and_explicit_network_gate(tmp_path):
    path = tmp_path / "bench.jsonl"
    assert runner.main(["--log", str(path)]) == 0
    assert stat.S_IMODE(path.stat().st_mode) == 0o600
    original = path.read_bytes()
    assert runner.main(["--log", str(path)]) == 1
    assert path.read_bytes() == original
    for args in (["--host", "127.0.0.1"], ["--transmit-bench"],
                 ["--transmit-bench", "--host", "::1", "--key-file", "missing"]):
        with pytest.raises(SystemExit):
            runner.main(args)
