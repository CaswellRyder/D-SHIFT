"""Laptop client tests use a loopback fixture, never a camera, Pi or controller."""

from contextlib import contextmanager
from copy import deepcopy
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading

import pytest

from scripts import lab_session as cli


class Fixture:
    def __init__(self):
        self.identities = dict(bundle="/pi/lab", source="camera",
                               hashes={"models/goal.tflite": "a" * 64,
                                       "models/balloon.tflite": "b" * 64})
        self.state = dict(bundle="/pi/lab", source="camera", identities=self.identities,
                          capabilities=dict(rehearsal=True, capture_series=True, data_purpose=True),
                          rehearsal=dict(server_session="server-a", operator_vacuum=dict(mode="off")),
                          ready=True, error=None, phase="balloon", goal_color="yellow",
                          capture=dict(state="idle", id=None))
        self.posts, self.gets, self.summaries = [], [], {}
        self.archive = b"fixture ZIP bytes; downloads never extract"
        self.mode = None
        self.state_count = 0


@contextmanager
def server(fixture=None):
    fixture = fixture or Fixture()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def reply(self, status, data, length=None, **headers):
            if isinstance(data, dict):
                data = json.dumps(data).encode()
            self.send_response(status)
            self.send_header("Content-Length", str(len(data) if length is None else length))
            for key, value in headers.items():
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(data)
            self.close_connection = True

        def do_GET(self):
            fixture.gets.append(self.path)
            if self.path == "/api/state":
                fixture.state_count += 1
                if fixture.mode == "restart" and fixture.state_count == 4:
                    fixture.state["rehearsal"]["server_session"] = "server-b"
                if fixture.mode == "wrong_capture" and fixture.summaries:
                    fixture.state["capture"]["id"] = "20261109T120000-deadbeef"
                return self.reply(200, fixture.state)
            ident = self.path.split("/")[2]
            if self.path.endswith("summary.json"):
                return self.reply(200, fixture.summaries[ident])
            if self.path.endswith("download.zip"):
                if fixture.mode == "redirect":
                    return self.reply(302, b"", Location="http://example.invalid/stolen.zip")
                extra = 10 if fixture.mode == "truncated" else 0
                return self.reply(200, fixture.archive, length=len(fixture.archive) + extra)
            self.reply(404, {})

        def do_POST(self):
            assert self.headers.get("X-Lab-Request") == "1"
            payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            fixture.posts.append((self.path, payload))
            if self.path == "/api/config":
                fixture.state.update(payload)
                return self.reply(200, dict(ok=True))
            if self.path == "/api/rehearsal":
                if fixture.mode == "event_disconnect":
                    self.close_connection = True
                    return
                return self.reply(202, dict(status="received", event_id=1, transmitted=False,
                                            applied=False, action=payload["action"]))
            if self.path == "/api/capture":
                if fixture.mode == "start_disconnect":
                    self.close_connection = True
                    return
                number = len(fixture.summaries) + 1
                ident = f"20261109T1200{number:02d}-{number:08x}"
                if fixture.mode == "invalid_id":
                    return self.reply(202, dict(id="../../outside", state="capturing"))
                summary = dict(payload, id=ident, complete=fixture.mode != "incomplete",
                               export_complete=fixture.mode != "export_failed", frames=100,
                               training_use=payload["data_purpose"] == "training",
                               identities=deepcopy(fixture.identities))
                fixture.summaries[ident] = summary
                fixture.state["capture"] = dict(id=ident, state="complete", result=summary)
                return self.reply(202, dict(id=ident, state="capturing"))
            self.reply(404, {})

    httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()
    try:
        yield fixture, cli.LabClient(f"http://127.0.0.1:{httpd.server_port}")
    finally:
        httpd.shutdown()
        httpd.server_close()
        thread.join(2)


def settings(purpose="development"):
    return cli.capture_settings("balloon", "yellow", "green_balloon", 3,
                                scene="green-near", purpose=purpose, session_group="lab-today-a")


def manifest(output):
    return json.loads((output / "manifest.json").read_text())


def test_complete_series_pins_sources_downloads_each_take_and_hashes_bytes(tmp_path):
    with server() as (fixture, client):
        output = tmp_path / "series"
        result = cli.capture_series(client, output, settings(), takes=2)
        assert result["status"] == "complete" and result["complete"] is True
        assert result["remote_identity"]["identities"] == fixture.identities
        assert result["remote_identity"]["server_session"] == "server-a"
        assert result["training_use"] is False
        assert len(fixture.posts) == 3  # one config, exactly two capture starts
        for take in result["takes"]:
            assert take["remote_capture_complete"] and take["local_download_complete"]
            assert (output / take["download"]["path"]).read_bytes() == fixture.archive
            assert take["download"]["sha256"] == hashlib.sha256(fixture.archive).hexdigest()
        assert not list(output.glob("*.partial"))
        assert manifest(output) == result


def test_training_collection_has_separate_manifest_and_requested_group(tmp_path):
    with server() as (fixture, client):
        result = cli.capture_series(client, tmp_path / "training", settings("training"), takes=1)
        capture = next(payload for path, payload in fixture.posts if path == "/api/capture")
        assert capture["data_purpose"] == "training"
        assert capture["session_group"] == "lab-today-a"
        assert result["training_use"] is True
        assert result["takes"][0]["summary"]["training_use"] is True


@pytest.mark.parametrize("mode", ["truncated", "redirect"])
def test_download_failures_stop_series_and_do_not_publish_completed_zip(tmp_path, mode):
    with server() as (fixture, client):
        fixture.mode = mode
        output = tmp_path / mode
        with pytest.raises((cli.LabError, OSError)):
            cli.capture_series(client, output, settings(), takes=2)
        record = manifest(output)
        assert record["status"] == "failed" and not record["complete"]
        assert record["takes"][0]["remote_capture_complete"] is True
        assert record["takes"][0]["local_download_complete"] is False
        assert not list(output.glob("*.zip"))
        assert sum(path == "/api/capture" for path, _ in fixture.posts) == 1
        assert all("example.invalid" not in path for path in fixture.gets)
        if mode == "truncated":
            assert list(output.glob("*.partial"))


@pytest.mark.parametrize("mode", ["invalid_id", "wrong_capture", "restart", "incomplete", "export_failed"])
def test_identity_or_recording_failure_prevents_download_and_next_take(tmp_path, mode):
    with server() as (fixture, client):
        fixture.mode = mode
        output = tmp_path / mode
        with pytest.raises(cli.LabError):
            cli.capture_series(client, output, settings(), takes=2)
        assert manifest(output)["status"] == "failed"
        assert sum(path == "/api/capture" for path, _ in fixture.posts) == 1
        assert not any(path.endswith("download.zip") for path in fixture.gets)


def test_unknown_capture_start_is_not_retried(tmp_path):
    with server() as (fixture, client):
        fixture.mode = "start_disconnect"
        output = tmp_path / "unknown"
        with pytest.raises(cli.HTTPException):
            cli.capture_series(client, output, settings(), takes=3)
        assert sum(path == "/api/capture" for path, _ in fixture.posts) == 1
        record = manifest(output)
        assert record["status"] == "failed"
        assert record["takes"][0]["status"] == "start_outcome_unknown"


def test_old_backend_or_unexpected_bundle_refuses_all_mutations(tmp_path):
    with server() as (fixture, client):
        fixture.state["capabilities"] = {}
        with pytest.raises(cli.LabError, match="update the lab kit"):
            cli.capture_series(client, tmp_path / "old", settings(), takes=1)
        assert fixture.posts == []
        client.expected_bundle = "/pi/different"
        with pytest.raises(cli.LabError, match="Unexpected installed"):
            client.state()


def test_interruption_retains_remote_completion_and_partial_download(tmp_path, monkeypatch):
    with server() as (_, client):
        output = tmp_path / "interrupted"

        def interrupted(ident, directory):
            (directory / (ident + ".zip.partial")).write_bytes(b"partial")
            raise KeyboardInterrupt

        monkeypatch.setattr(client, "download", interrupted)
        with pytest.raises(KeyboardInterrupt):
            cli.capture_series(client, output, settings(), takes=2)
        record = manifest(output)
        assert record["status"] == "interrupted" and not record["complete"]
        assert record["takes"][0]["remote_capture_complete"]
        assert record["takes"][0]["local_download_complete"] is False
        assert list(output.glob("*.partial"))


def test_event_cli_sends_request_once_and_reports_receipt_not_motor_application(capsys):
    with server() as (fixture, client):
        code = cli.main(["--url", client.url, "event", "vacuum_reverse", "--duration-s", "1"])
        assert code == 0
        result = json.loads(capsys.readouterr().out)
        assert result["receipt"]["status"] == "received"
        assert result["receipt"]["applied"] is False
        assert result["actuator_application"] == "unavailable"
        assert fixture.posts == [("/api/rehearsal", dict(action="vacuum_reverse", note="", duration_s=1.0))]
        fixture.mode = "event_disconnect"
        code = cli.main(["--url", client.url, "event", "vacuum_off"])
        assert code == 1 and "outcome unknown" in capsys.readouterr().out
        assert len(fixture.posts) == 2


@pytest.mark.parametrize("url", ["https://127.0.0.1:8770", "http://example.com:8770",
                                "http://user:password@127.0.0.1:8770", "http://127.0.0.1:8770/a",
                                "http://127.0.0.1:8770?x=1", "http://127.0.0.1:8770#x",
                                "http://127.0.0.1:0", "http://127.0.0.1:99999", "file:///tmp/a",
                                "http://127.0.0.1\\@example.com", "http://127.0.0.1\n"])
def test_only_clean_loopback_http_urls_are_accepted(url):
    with pytest.raises(cli.LabError):
        cli.LabClient(url)


@pytest.mark.parametrize("action,duration", [("unknown", None), ("vacuum_intake", float("nan")),
                                           ("vacuum_reverse", 6), ("vacuum_off", 1)])
def test_invalid_rehearsal_intent_fails_locally(action, duration):
    with pytest.raises(cli.LabError):
        cli.event_payload(action, duration)


def test_cannot_overwrite_series_or_escape_download_output(tmp_path):
    client = cli.LabClient()
    with pytest.raises(FileExistsError):
        cli.capture_series(client, tmp_path, settings(), takes=1)
    with pytest.raises(cli.LabError, match="identifier"):
        client.download("../../escape", tmp_path)


def test_no_nonfinite_json_is_accepted_or_recorded():
    with pytest.raises(ValueError):
        cli.strict_json('{"ready": NaN}')
    with pytest.raises(ValueError):
        cli.strict_json('{"age": 1e999}')
    with pytest.raises(cli.LabError):
        cli.capture_settings("balloon", "yellow", "green_balloon", float("inf"))


@pytest.mark.parametrize('stale', [False, True])
def test_monitor_does_not_invent_controller_application_or_refresh_stale_navigation(capsys, stale):
    class Clock:
        now = 0

        def __call__(self):
            return self.now

        def sleep(self, seconds):
            self.now += seconds

    clock = Clock()
    with server() as (fixture, client):
        fixture.state["frame"] = dict(message=dict(cmd="TRACK", target=dict(label="green_balloon")))
        fixture.state['frame_age_ms'] = 9000 if stale else 10
        fixture.state['flight_telemetry'] = None
        fixture.state['frame']['flight_telemetry'] = dict(outgoing=dict(draft_packet={'old': True}))
        fixture.state['rehearsal']['model_request'] = (None if stale else
            dict(command='TRACK', target=dict(label='green_balloon')))
        cli.monitor(client, seconds=1, poll_s=.5, clock=clock, sleep=clock.sleep)
        lines = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
        assert len(lines) == 2
        assert all(line["applied"] is False and line["transmitted"] is False for line in lines)
        if stale:
            assert lines[0]['model_message'] is None
            assert lines[0]['navigation_request'] is None
            assert lines[0]['observation_status'] == 'stale_or_unavailable'
        else:
            assert lines[0]["model_message"]["target"]["label"] == "green_balloon"
        assert lines[0]['frame_age_ms'] == fixture.state['frame_age_ms']
