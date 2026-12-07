"""Generated in-memory protocol tests: no sockets, hardware, or external services."""

import importlib.util
import json
import os
from pathlib import Path
import stat
import sys
from types import SimpleNamespace

import pytest

# Load the isolated module without importing any optional inference dependencies.
SPEC = importlib.util.spec_from_file_location(
    "ground_link_under_test", Path(__file__).parents[1] / "src/dtr/ground_link.py")
gl = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = gl
SPEC.loader.exec_module(gl)

KEY = b"k" * 32
SOURCE = ("127.0.0.1", 12345)
OTHER = ("127.0.0.1", 12346)
MISSION = {"op": 7, "args": "aabb"}
MANUAL = dict(forward=0.4, right=-0.1, up=0, yaw=0.2, hold=True)


class Clock:
    def __init__(self):
        self.ms = 10000

    def __call__(self):
        return self.ms / 1000

    def advance(self, ms):
        self.ms += ms


@pytest.fixture
def rig():
    clock = Clock()
    receiver = gl.Receiver(KEY, clock=clock)
    client = gl.ClientProtocol(KEY, clock=clock)
    client.welcome(receiver.handle(client.hello(), SOURCE))
    seq, wire = client.command("ping", {})
    client.response(receiver.handle(wire, SOURCE), "ping", seq, {})
    return clock, receiver, client


def request(rig, kind, payload, *, source=SOURCE, seq=None):
    _, receiver, client = rig
    number, wire = client.command(kind, payload, seq=seq)
    response = receiver.handle(wire, source)
    return (client.response(response, kind, number, payload) if response else None), wire


def refresh(rig):
    return request(rig, "ping", {})


def test_mission_duplicate_exactly_one_event_conflict_and_order(rig):
    _, receiver, client = rig
    result, wire = request(rig, "mission", MISSION)
    assert result == {"status": "QUEUED_BENCH", "digest": gl.payload_digest(MISSION), **gl.BENCH}
    assert gl.decode(KEY, receiver.handle(wire, SOURCE))["payload"] == result
    changed = gl.encode(KEY, "mission", client.session, 1, client.tick, {"op": 8, "args": ""})
    assert receiver.handle(changed, SOURCE) is None
    skipped = gl.encode(KEY, "mission", client.session, 3, client.tick, MISSION)
    assert receiver.handle(skipped, SOURCE) is None
    assert request(rig, "mission", MISSION)[0]["status"] == "QUEUED_BENCH"
    assert receiver.handle(wire, SOURCE) is None  # Older than last accepted mission.
    assert [e["seq"] for e in receiver.drain_events()] == [1, 2]


def test_queue_busy_consumes_identity_and_caches_rejection_without_refreshing_lease(rig):
    clock, receiver, client = rig
    for _ in range(gl.MISSION_CAPACITY):
        request(rig, "mission", MISSION)
    last_seen = receiver.active.last_seen
    clock.advance(100)
    result, wire = request(rig, "mission", MISSION)
    assert result["status"] == "BUSY"
    assert receiver.active.sequences["mission"] == 17
    assert receiver.active.last_seen == last_seen
    assert len(receiver.drain_events()) == 16
    result = gl.decode(KEY, receiver.handle(wire, SOURCE))
    assert result["payload"]["status"] == "BUSY"
    assert receiver.drain_events() == []
    assert client.sequences["mission"] == 17
    assert request(rig, "mission", MISSION)[0]["status"] == "QUEUED_BENCH"
    assert receiver.drain_events()[0]["seq"] == 18


@pytest.mark.parametrize("kind,payload", [("mission", MISSION), ("manual", MANUAL), ("ping", {})])
def test_stale_and_future_ticks_never_accept_new_commands(rig, kind, payload):
    clock, receiver, client = rig
    for tick in (clock.ms - 301, clock.ms + 1):
        wire = gl.encode(KEY, kind, client.session, 2, tick, payload)
        assert receiver.handle(wire, SOURCE) is None
    assert receiver.active.last_seen == clock.ms
    assert receiver.drain_events() == []


def test_manual_latest_slot_heartbeat_does_not_hold_and_release_neutralizes(rig):
    clock, receiver, _ = rig
    request(rig, "manual", MANUAL)
    clock.advance(50)
    refresh(rig)
    request(rig, "manual", dict(MANUAL, forward=0.9))
    events = receiver.drain_events()
    assert len(events) == 1 and events[0]["payload"]["forward"] == 0.9
    clock.advance(200)
    refresh(rig)
    clock.advance(100)
    refresh(rig)
    events = receiver.drain_events()
    assert len(events) == 1 and events[0]["reason"] == "link_lost"
    assert not events[0]["payload"]["hold"]
    assert all(events[0]["payload"][k] == 0 for k in ("forward", "right", "up", "yaw"))
    receiver.poll()
    assert receiver.drain_events() == []
    request(rig, "manual", MANUAL)
    request(rig, "manual", dict(MANUAL, hold=False))
    assert receiver.drain_events()[0]["reason"] == "released"
    clock.advance(300)
    receiver.poll()
    assert receiver.drain_events() == []


def test_wrong_source_session_boot_and_replay_do_not_renew(rig):
    clock, receiver, client = rig
    _, wire = request(rig, "manual", MANUAL)
    seen = receiver.active.last_seen
    clock.advance(200)
    assert receiver.handle(wire, SOURCE) is None
    assert receiver.handle(wire, OTHER) is None
    assert receiver.handle(gl.encode(KEY, "ping", "f" * 32, 2, clock.ms, {}), SOURCE) is None
    assert receiver.active.last_seen == seen
    new_boot = gl.Receiver(KEY, clock=clock)
    assert new_boot.handle(wire, SOURCE) is None
    clock.advance(1800)
    receiver.poll()
    assert receiver.active is None
    assert receiver.drain_events()[0]["reason"] == "session_expired"
    assert receiver.handle(wire, SOURCE) is None


def test_hello_replay_and_second_controller_do_not_replace_active(rig):
    clock, receiver, client = rig
    token = client.session
    welcome = receiver.handle(client.hello(), SOURCE)
    second = gl.ClientProtocol(KEY, clock=clock)
    second.welcome(receiver.handle(second.hello(), OTHER))
    seq, wire = second.command("manual", MANUAL)
    assert receiver.handle(wire, OTHER) is None
    assert receiver.active.token == token
    assert gl.decode(KEY, welcome)["session"] != token
    clock.advance(2000)
    receiver.poll()
    assert not receiver.pending
    second.welcome(receiver.handle(second.hello(), OTHER))
    seq, wire = second.command("ping", {})
    second.response(receiver.handle(wire, OTHER), "ping", seq, {})
    assert receiver.active.token == second.session
    assert not receiver.active.held


def test_pending_and_hello_rate_are_bounded_and_expire():
    clock = Clock()
    receiver = gl.Receiver(KEY, clock=clock)
    for index in range(20):
        client = gl.ClientProtocol(KEY, clock=clock)
        receiver.handle(client.hello(), ("127.0.0.1", 10000 + index))
    assert len(receiver.pending) == 4
    assert len(receiver.hellos) == 5
    clock.advance(1000)
    receiver.poll()
    assert not receiver.pending and not receiver.hellos


@pytest.mark.parametrize("wire", [b"", b"a" * 1025, b"{}", b"\xff", b"{", b"[]",
                                  b'{"v":1,"v":1}', b'{"x":NaN}'])
def test_bad_datagrams_are_silent_and_do_not_change_state(rig, wire):
    clock, receiver, _ = rig
    seen = receiver.active.last_seen
    clock.advance(100)
    assert receiver.handle(wire, SOURCE) is None
    assert receiver.active.last_seen == seen


@pytest.mark.parametrize("field,value", [("v", True), ("v", 2), ("type", "unknown"),
                                        ("seq", True), ("seq", -1), ("seq", 2**63),
                                        ("echo_tick", True), ("session", "oldboot")])
def test_bad_signed_envelope_schema(rig, field, value):
    _, receiver, client = rig
    packet = json.loads(gl.encode(KEY, "ping", client.session, 2, client.tick, {}))
    packet[field] = value
    assert receiver.handle(gl.canonical(packet), SOURCE) is None


@pytest.mark.parametrize("kind,payload", [("manual", dict(MANUAL, up=True)),
    ("manual", dict(MANUAL, hold=1)), ("manual", dict(MANUAL, forward=2)),
    ("manual", dict(MANUAL, up=10**200)), ("manual", dict(MANUAL, up=10**600)),
    ("mission", {"op": True, "args": ""}),
    ("mission", {"op": 256, "args": ""}), ("mission", {"op": 1, "args": "a"}),
    ("mission", {"op": 1, "args": "AA"}), ("mission", {"op": 1, "args": "aa" * 49}),
    ("ping", {"extra": 1})])
def test_bad_signed_payload_schema(rig, kind, payload):
    _, receiver, client = rig
    assert receiver.handle(gl.encode(KEY, kind, client.session, 2, client.tick, payload), SOURCE) is None


def test_authentication_tamper_noncanonical_and_nonfinite(rig):
    _, receiver, client = rig
    _, wire = client.command("manual", MANUAL)
    assert receiver.handle(wire.replace(b"0.4", b"0.5"), SOURCE) is None
    assert receiver.handle(gl.encode(b"x" * 32, "ping", client.session, 2, client.tick, {}), SOURCE) is None
    assert receiver.handle(b" " + wire, SOURCE) is None
    assert receiver.handle(wire.replace(b"0.4", b"NaN"), SOURCE) is None


def test_client_rejects_forged_wrong_session_nonce_and_stale_responses(rig):
    clock, receiver, client = rig
    seq, wire = client.command("mission", MISSION)
    reply = receiver.handle(wire, SOURCE)
    for bad in (reply.replace(b"QUEUED", b"QUEUEx"),
                gl.encode(KEY, "ack", "f" * 32, seq, client.tick,
                          {"status": "QUEUED_BENCH", "digest": gl.payload_digest(MISSION), **gl.BENCH}),
                gl.encode(KEY, "ack", client.session, seq + 1, client.tick,
                          {"status": "QUEUED_BENCH", "digest": gl.payload_digest(MISSION), **gl.BENCH}),
                gl.encode(KEY, "ack", client.session, seq, client.tick,
                          {"status": [], "digest": gl.payload_digest(MISSION), **gl.BENCH})):
        with pytest.raises(gl.ProtocolError):
            client.response(bad, "mission", seq, MISSION)
    other = gl.ClientProtocol(KEY, clock=clock)
    with pytest.raises(gl.ProtocolError):
        other.welcome(receiver.handle(client.hello(), SOURCE))
    clock.advance(100)
    refresh(rig)
    with pytest.raises(gl.ProtocolError):
        client.response(reply, "mission", seq, MISSION)
    clock.advance(301)
    with pytest.raises(gl.ProtocolError):
        client.command("manual", MANUAL)


def test_client_rejects_expired_response_without_newer_tick(rig):
    clock, receiver, client = rig
    seq, wire = client.command("manual", MANUAL)
    reply = receiver.handle(wire, SOURCE)
    clock.advance(301)
    with pytest.raises(gl.ProtocolError):
        client.response(reply, "manual", seq, MANUAL)


def test_private_key_validation_and_exclusive_generation(tmp_path, capsys):
    path = tmp_path / "key"
    assert gl.main(["keygen", "--key-file", str(path)]) == 0
    first = path.read_bytes()
    assert len(first) == 32 and stat.S_IMODE(path.stat().st_mode) == 0o600
    assert gl.load_key(path) == first
    assert gl.main(["keygen", "--key-file", str(path)]) == 1
    assert path.read_bytes() == first
    assert first.hex() not in capsys.readouterr().out
    path.chmod(0o640)
    with pytest.raises(ValueError):
        gl.load_key(path)
    path.chmod(0o600)
    link = tmp_path / "link"
    link.symlink_to(path)
    with pytest.raises(OSError):
        gl.load_key(link)
    path.write_bytes(b"short")
    with pytest.raises(ValueError):
        gl.load_key(path)
    with pytest.raises(ValueError):
        gl.load_key(tmp_path)
    fifo = tmp_path / "fifo"
    os.mkfifo(fifo, 0o600)
    with pytest.raises(ValueError):
        gl.load_key(fifo)


def test_cli_rejects_unsafe_or_invalid_options_without_network(tmp_path, monkeypatch):
    key = tmp_path / "key"
    gl.generate_key(key)
    log = tmp_path / "events"
    log.write_text("preserve")
    common = ["--key-file", str(key)]
    assert gl.main(["receive", *common, "--bind", "0.0.0.0", "--log", str(log)]) == 1
    assert gl.main(["receive", *common, "--bind", "127.0.0.1", "--log", str(log)]) == 1
    assert log.read_text() == "preserve"
    assert gl.main(["manual-demo", *common, "--host", "127.0.0.1",
                    "--vector", "0,0,0,0", "--seconds", "11"]) == 1
    assert gl.main(["mission", *common, "--host", "127.0.0.1", "--op", "256"]) == 1
    assert "cv2" not in gl.__dict__ and "dtr.flight" not in gl.__dict__


def test_receiver_close_neutralizes_held_manual(rig):
    _, receiver, _ = rig
    request(rig, "manual", MANUAL)
    receiver.close()
    assert receiver.active is None and not receiver.pending
    assert receiver.drain_events()[0]["reason"] == "receiver_stopped"


def fake_socket_client(rig, monkeypatch, *, drop_first_ack=False, drop_all=False):
    clock, receiver, protocol = rig

    class Socket:
        def __init__(self):
            self.responses = []
            self.sent = []
            self.timeout = 0
            self.dropped = False

        def send(self, wire):
            packet = gl.decode(KEY, wire)
            self.sent.append(packet)
            response = receiver.handle(wire, SOURCE)
            if response is None or drop_all:
                return
            if drop_first_ack and packet["type"] == "mission" and not self.dropped:
                self.dropped = True
                return
            self.responses.append(response)

        def settimeout(self, seconds):
            self.timeout = seconds

        def recv(self, maximum):
            if self.responses:
                return self.responses.pop(0)
            clock.advance(max(1, round(self.timeout * 1000)))
            raise TimeoutError

    monkeypatch.setattr(gl, "time", SimpleNamespace(
        monotonic=clock, sleep=lambda seconds: clock.advance(round(seconds * 1000))))
    client = gl.BenchClient.__new__(gl.BenchClient)
    client.protocol, client.socket, client._mission_unknown = protocol, Socket(), False
    return client


def test_client_retry_reuses_mission_identity_after_lost_ack(rig, monkeypatch):
    client = fake_socket_client(rig, monkeypatch, drop_first_ack=True)
    assert client.mission(7, bytes.fromhex("aabb"))["status"] == "QUEUED_BENCH"
    missions = [p for p in client.socket.sent if p["type"] == "mission"]
    assert len(missions) == 2
    assert [p["seq"] for p in missions] == [1, 1]
    assert missions[0]["payload"] == missions[1]["payload"]
    assert len(rig[1].drain_events()) == 1


def test_client_never_retries_at_elapsed_deadline(rig, monkeypatch):
    client = fake_socket_client(rig, monkeypatch, drop_all=True)
    with pytest.raises(TimeoutError):
        client.mission(7, timeout=0.2)
    missions = [p for p in client.socket.sent if p["type"] == "mission"]
    assert len(missions) == 1
    assert client._mission_unknown


def test_client_busy_consumes_sequence_for_next_attempt(rig, monkeypatch):
    for _ in range(gl.MISSION_CAPACITY):
        request(rig, "mission", MISSION)
    client = fake_socket_client(rig, monkeypatch)
    assert client.mission(8)["status"] == "BUSY"
    assert client.protocol.sequences["mission"] == 17
    rig[1].drain_events()
    assert client.mission(8)["status"] == "QUEUED_BENCH"
    assert rig[1].drain_events()[0]["seq"] == 18


def test_delayed_pongs_cannot_accumulate_clock_anchor_error():
    server_clock, client_clock = Clock(), Clock()
    client_clock.ms = 1_000_000  # Independent monotonic epochs.
    receiver = gl.Receiver(KEY, clock=server_clock)
    client = gl.ClientProtocol(KEY, clock=client_clock)
    client.welcome(receiver.handle(client.hello(), SOURCE))
    seq, wire = client.command("manual", MANUAL)
    client.response(receiver.handle(wire, SOURCE), "manual", seq, MANUAL)
    seq, wire = client.command("ping", {})
    first = receiver.handle(wire, SOURCE)
    server_clock.advance(250)
    client_clock.advance(250)
    client.response(first, "ping", seq, {})
    seq, wire = client.command("ping", {})
    second = receiver.handle(wire, SOURCE)
    assert gl.decode(KEY, second)["payload"]["state"]["manual_held"] is True
    server_clock.advance(550)
    client_clock.advance(550)
    receiver.poll()
    assert receiver.active.held is False
    with pytest.raises(gl.ProtocolError):
        client.response(second, "ping", seq, {})


def test_mission_retry_does_not_restart_reply_freshness_budget(rig):
    clock, receiver, client = rig
    seq, wire = client.command("mission", MISSION)
    receiver.handle(wire, SOURCE)  # Original ACK lost.
    clock.advance(250)
    refresh(rig)
    _, retry = client.command("mission", MISSION, seq=seq)
    reply = receiver.handle(retry, SOURCE)
    clock.advance(100)
    with pytest.raises(gl.ProtocolError):
        client.response(reply, "mission", seq, MISSION)


def test_unknown_mission_timeout_is_bounded_and_blocks_next_mission(rig, monkeypatch):
    client = fake_socket_client(rig, monkeypatch, drop_all=True)
    with pytest.raises(TimeoutError):
        client.mission(7)
    assert rig[0].ms <= 11001
    assert len(rig[1].drain_events()) == 1
    count = len(client.socket.sent)
    with pytest.raises(gl.ProtocolError, match="unknown"):
        client.mission(8)
    assert len(client.socket.sent) == count


@pytest.mark.parametrize("host", ["localhost", "pi.local", "::", "0.0.0.0", "ff02::1%1",
                                  "fe80::1", "fe80::1%", "fe80::1%0", "::1%1%2",
                                  "127.0.0.1%1", "255.255.255.255"])
def test_literal_endpoints_reject_dns_and_unsafe_addresses(host):
    with pytest.raises((ValueError, OSError)):
        gl.literal_endpoint(host, gl.PORT)


def test_literal_endpoint_families_scopes_and_canonicalization(monkeypatch):
    import socket

    monkeypatch.setattr(socket, "if_nametoindex", lambda zone: {"usb0": 7}[zone])
    assert gl.literal_endpoint("127.0.0.1", 47100) == (socket.AF_INET, ("127.0.0.1", 47100))
    expected = (socket.AF_INET6, ("fe80::1", 47100, 0, 7))
    assert gl.literal_endpoint("fe80:0:0:0:0:0:0:1%usb0", 47100) == expected
    assert gl.literal_endpoint("fe80::1%7", 47100) == expected
    assert gl.source_endpoint(("fe80:0:0::1", 12345, 0, 7)) == ("fe80::1", 12345, 0, 7)
    with pytest.raises(ValueError):
        gl.source_endpoint(("fe80::1%7", 12345, 0, 8))


def test_ipv6_session_identity_includes_port_scope_and_canonical_address():
    clock = Clock()
    receiver = gl.Receiver(KEY, clock=clock)
    client = gl.ClientProtocol(KEY, clock=clock)
    source = ("fe80:0:0::1", 12345, 0, 7)
    client.welcome(receiver.handle(client.hello(), source))
    seq, wire = client.command("mission", MISSION)
    for other in [("fe80::1", 12346, 0, 7), ("fe80::1", 12345, 0, 8),
                  ("fe80::2", 12345, 0, 7), ("fe80::1", 12345, 1, 7)]:
        assert receiver.handle(wire, other) is None
    reply = receiver.handle(wire, ("fe80::1", 12345, 0, 7))
    assert client.response(reply, "mission", seq, MISSION)["applied"] is False
    assert len(receiver.drain_events()) == 1


@pytest.mark.parametrize("host", ["127.0.0.1", "::1"])
def test_real_udp_loopback_preserves_recording_only_protocol(host):
    import socket
    import threading

    family, endpoint = gl.literal_endpoint(host, gl.PORT)
    try:
        server = socket.socket(family, socket.SOCK_DGRAM)
        server.bind((host, 0))
    except OSError:
        if host == "::1":
            pytest.skip("IPv6 loopback unavailable")
        raise
    receiver = gl.Receiver(KEY)
    done = threading.Event()
    errors = []

    def serve():
        server.settimeout(0.05)
        try:
            while not done.is_set():
                try:
                    wire, source = server.recvfrom(gl.MAX_DATAGRAM + 1)
                except socket.timeout:
                    continue
                reply = receiver.handle(wire, source)
                if reply:
                    server.sendto(reply, source)
        except Exception as exc:
            errors.append(exc)

    thread = threading.Thread(target=serve)
    thread.start()
    try:
        with gl.BenchClient(KEY, host, server.getsockname()[1]) as client:
            assert client.socket.family == family
            assert client.connect()["applied"] is False
            assert client.mission(7)["status"] == "QUEUED_BENCH"
            assert client.manual((0, 0, 0, 0))["applied"] is False
        assert all(e["applied"] is False for e in receiver.drain_events())
    finally:
        done.set()
        thread.join(timeout=1)
        server.close()
    assert not thread.is_alive() and not errors
