import ast
from collections import Counter
import csv
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys

import pytest

from scripts import generate_balloon_hunt_demo as demo


ROOT = Path(__file__).resolve().parents[1]
FIRST_PACKET = "e201682457130000530000ff400000800080ffffffffff15"
LAST_TRACK_PACKET = "e20168245713b30053010000070070fe0000c8009600ff90"
SHADOW_PACKET = "e1016824571300000101001e000000000000000000000071"


@pytest.fixture(scope="module")
def records():
    return demo.generate_records()


def test_golden_packets_and_crc(records):
    # Literal independent expectations pin endian, offsets, sentinels and CRC.
    assert demo.crc8(b"123456789") == 0xF4
    assert records[0]["packet_hex"] == FIRST_PACKET
    assert records[179]["packet_hex"] == LAST_TRACK_PACKET
    assert demo.encode_operator(op="MODE_SHADOW").hex() == SHADOW_PACKET
    assert struct.calcsize(demo.SIM_FORMAT) == struct.calcsize(demo.OPERATOR_FORMAT) == 23


def test_exact_timeline_and_safety_defaults(records):
    assert len(records) == 400
    assert [r["t_ms"] for r in records] == list(range(0, 20000, 50))
    assert [r["seq"] for r in records] == list(range(400))
    assert Counter(r["cmd"] for r in records) == dict(SEARCH=120, TRACK=180, LOST=40, FAN_ON=60)
    assert Counter(r["step"] for r in records) == {
        "SEARCH_RIGHT": 60, "ACQUIRE": 20, "TURN_TO_TARGET": 40, "ALIGN_APPROACH": 60,
        "LOST": 40, "SEARCH_LEFT": 20, "REACQUIRE": 20, "APPROACH": 40,
        "FAN_REQUEST": 60, "END": 40,
    }
    for record in records:
        assert record["source"] == "SIM" and record["simulated"] is True
        assert record["actuator_authorized"] is False and record["follow_fresh"] is False
        assert record["session"] == 0x13572468
        assert record["cmd"] not in ("ENTER", "AVOID")
        if record["cmd"] in ("TRACK", "FAN_ON"):
            assert record["age_ms"] == (record["seq"] % 8) * 50
            assert record["label"] == "green_balloon" and record["lost_ms"] is None
    assert all(r["search_dir"] == 1 for r in records[:60])
    assert all(r["search_dir"] == -1 for r in records[220:240])
    assert all(r["fan_requested"] and r["phase"] == "capture" for r in records[300:360])
    assert not any(r["fan_requested"] for r in records[:300] + records[360:])


def test_interpolation_endpoints_and_signs(records):
    for index, expected in {
        60: (25, 0.5, 6), 79: (25, 0.5, 6), 80: (25, 0.5, 6),
        119: (5, 0.2, 4.5), 120: (5, 0.2, 4.5), 179: (-4, 0, 2),
        240: (-10, 0, 2.2), 259: (-10, 0, 2.2), 260: (-10, 0, 2.2),
        299: (0, 0, 1), 300: (0, 0, 1), 359: (0, 0, 0.8),
    }.items():
        assert tuple(records[index][key] for key in demo.GEOMETRY) == pytest.approx(expected)
    assert all(a["yaw_deg"] >= b["yaw_deg"] for a, b in zip(records[80:179], records[81:180]))
    assert all(a["travel_m"] >= b["travel_m"] for a, b in zip(records[260:359], records[261:360]))


def test_lost_geometry_frozen_and_age_continues(records):
    last_track = records[179]
    assert last_track["t_ms"] == 8950
    for index in range(180, 220):
        record = records[index]
        assert tuple(record[key] for key in demo.GEOMETRY) == tuple(
            last_track[key] for key in demo.GEOMETRY)
        assert record["age_ms"] == records[index - 1]["age_ms"] + 50
        assert record["lost_ms"] == record["t_ms"] - 8950
        assert record["fan_requested"] is False and record["follow_fresh"] is False
    assert records[180]["lost_ms"] == 50
    assert records[219]["lost_ms"] == 2000


def test_end_and_search_are_missing_not_zero(records):
    for record in [r for r in records if r["cmd"] == "SEARCH"]:
        assert record["label"] is None and record["age_ms"] is None
        assert all(record[key] is None for key in demo.GEOMETRY)
        decoded = demo.decode_sim(bytes.fromhex(record["packet_hex"]))
        assert all(decoded[key] is None for key in demo.GEOMETRY)
        assert decoded["fan_requested"] is False
    for record in records[360:]:
        assert record["step"] == "END" and record["end_of_script"] is True
        assert record["search_dir"] == 0 and record["fan_requested"] is False
        assert bytes.fromhex(record["packet_hex"])[12] == 0x20
    zero = demo.decode_sim(bytes.fromhex(records[300]["packet_hex"]))
    assert zero["yaw_deg"] == zero["elev_m"] == 0.0
    assert zero["flags"] & 3 == 3


def test_all_samples_roundtrip_and_session_override(records):
    for record in records:
        packet = bytes.fromhex(record["packet_hex"])
        decoded = demo.decode_sim(packet)
        assert demo.encode_sim(decoded) == packet
        for key in demo.GEOMETRY:
            if record[key] is None:
                assert decoded[key] is None
            else:
                assert abs(decoded[key] - record[key]) <= 0.00500000001
        assert decoded["lost_ms"] == (None if record["lost_ms"] is None else
                                       record["lost_ms"] // 100 * 100)
    custom = demo.generate_records(0xFEDCBA98)
    assert bytes.fromhex(custom[0]["packet_hex"])[2:6] == b"\x98\xba\xdc\xfe"
    assert demo.decode_sim(bytes.fromhex(custom[-1]["packet_hex"]))["session"] == 0xFEDCBA98


@pytest.mark.parametrize("changes", [
    {"session": 0}, {"session": 2**32}, {"session": True}, {"session": 1.5},
    {"seq": -1}, {"seq": 65536}, {"seq": False}, {"seq": "1"},
    {"source": "LIVE"}, {"source": 0x53}, {"simulated": 1}, {"actuator_authorized": True},
    {"cmd": "UNKNOWN"}, {"phase": "unknown"}, {"label": "red_balloon"},
    {"yaw_deg": float("nan")}, {"yaw_deg": float("inf")}, {"yaw_deg": True},
    {"yaw_deg": -327.68}, {"yaw_deg": 327.68}, {"yaw_deg": 10**999},
    {"elev_m": float("-inf")}, {"elev_m": "0"}, {"travel_m": -0.01},
    {"travel_m": 655.35}, {"travel_m": False}, {"age_ms": -1}, {"age_ms": 0.5},
    {"age_ms": True}, {"lost_ms": 10}, {"fan_requested": 1}, {"fan_requested": True},
    {"follow_fresh": "false"}, {"end_of_script": 1}, {"search_dir": 2},
    {"search_dir": True}, {"search_dir": -1}, {"end_of_script": True},
    {"flags": 0xFF}, {"flags": True},
])
def test_encode_rejects_invalid_semantics(records, changes):
    with pytest.raises(ValueError):
        demo.encode_sim(dict(records[60], **changes))


def test_time_saturation_and_geometry_extremes(records):
    record = dict(records[180], yaw_deg=-327.67, elev_m=327.67, travel_m=655.34,
                  age_ms=10**99, lost_ms=10**99)
    decoded = demo.decode_sim(demo.encode_sim(record))
    assert (decoded["yaw_deg"], decoded["elev_m"], decoded["travel_m"]) == (-327.67, 327.67, 655.34)
    assert decoded["age_ms"] == 65534 and decoded["lost_ms"] == 25400
    record.update(cmd="TRACK", lost_ms=None, age_ms=None)
    assert demo.decode_sim(demo.encode_sim(record))["age_ms"] is None
    for invalid in (-1, True, 1.5, float("nan")):
        with pytest.raises(ValueError):
            demo.encode_sim(dict(records[180], lost_ms=invalid))
    with pytest.raises(ValueError):
        demo.encode_sim(dict(records[180], follow_fresh=True))


def _mutated(packet, offset, value):
    packet = bytearray(packet)
    packet[offset] = value
    packet[-1] = demo.crc8(packet[:-1])
    return packet


@pytest.mark.parametrize("offset,value", [
    (0, 0xD7), (1, 2), (8, 0), (9, 6), (10, 3), (11, 8), (12, 0xC7),
    (12, 0), (12, 0x47), (12, 0x27), (13, 1), (22, 0),
])
def test_decode_rejects_invalid_header_enums_flags_and_reserved(records, offset, value):
    with pytest.raises(ValueError):
        demo.decode_sim(_mutated(bytes.fromhex(records[60]["packet_hex"]), offset, value))


def test_decode_rejects_length_crc_session_and_validity_mismatch(records):
    packet = bytes.fromhex(records[60]["packet_hex"])
    for invalid in (packet[:-1], packet + b"\0", list(packet), None, packet[:-1] + b"\0"):
        with pytest.raises(ValueError):
            demo.decode_sim(invalid)
    zero_session = bytearray(packet)
    zero_session[2:6] = bytes(4)
    zero_session[-1] = demo.crc8(zero_session[:-1])
    with pytest.raises(ValueError):
        demo.decode_sim(zero_session)
    for flag, offset, sentinel in ((1, 14, b"\x00\x80"), (2, 16, b"\x00\x80"),
                                   (4, 18, b"\xff\xff")):
        for valid_flag in (False, True):
            damaged = bytearray(packet)
            if valid_flag:
                damaged[offset:offset + 2] = sentinel
            else:
                damaged[12] &= ~flag
            damaged[-1] = demo.crc8(damaged[:-1])
            with pytest.raises(ValueError):
                demo.decode_sim(damaged)


@pytest.mark.parametrize("options", [
    {"session": 0}, {"session": True}, {"seq": 65536}, {"seq": False},
    {"op": "MANUAL"}, {"requested_sim_mode": "UNKNOWN"}, {"deadman": 1},
    {"manual_axes_valid": "false"}, {"ttl_10ms": 0}, {"ttl_10ms": 31}, {"ttl_10ms": 256},
    {"ttl_10ms": True}, {"forward": True}, {"right": float("nan")},
    {"up": float("inf")}, {"yaw": -1.001}, {"forward": 10**999},
    {"forward": 0.001}, {"arg": 1}, {"op": "SIM_START"},
    {"op": "SIM_START", "arg": 2},
    {"op": "MODE_SHADOW", "requested_sim_mode": "SCRIPT"},
    {"op": "MODE_SCRIPT", "requested_sim_mode": "SHADOW"},
    {"op": "MODE_OFF", "requested_sim_mode": "SHADOW"},
])
def test_operator_rejects_invalid_units_flags_and_ops(options):
    with pytest.raises(ValueError):
        demo.encode_operator(**options)


def test_operator_examples_remain_inert_and_manual_axes_are_normalized():
    examples = demo.operator_examples(demo.DEFAULT_SESSION)
    assert [x["name"] for x in examples] == [
        "MODE_SHADOW", "SIM_START", "SIM_CANCEL", "MANUAL_ZERO_INVALID"]
    for example in examples:
        packet = bytes.fromhex(example["packet_hex"])
        assert len(packet) == 24 and packet[-1] == demo.crc8(packet[:-1])
        assert packet[9:12] == b"\x01\x00\x1e"  # SHADOW, invalid axes, no deadman, 300 ms
        assert packet[12:20] == bytes(8)
        assert packet[21:23] == bytes(2)
        assert example["expected_owner"] == "PILOT"
        assert example["actuator_authorized"] is False
    assert bytes.fromhex(examples[1]["packet_hex"])[20] == 1
    assert bytes.fromhex(examples[-1]["packet_hex"])[8] == 0  # manual via HEARTBEAT
    packet = demo.encode_operator(manual_axes_valid=True, forward=1, right=-1, up=0.125, yaw=-0.5)
    assert struct.unpack_from("<hhhh", packet, 12) == (1000, -1000, 125, -500)
    assert packet[10] == 2  # axes validity is independent from deadman authorization
    assert demo.encode_operator(op="MODE_SCRIPT", requested_sim_mode="SCRIPT")[8:10] == b"\x02\x02"
    assert demo.encode_operator(op="MODE_OFF", requested_sim_mode="OFF")[8:10] == b"\x05\x00"


def test_artifact_contents_and_exclusive_directory(tmp_path, records):
    output = tmp_path / "new" / "demo"
    summary = demo.write_demo(output)
    assert set(p.name for p in output.iterdir()) == {
        "hunt-balloon-v1.jsonl", "hunt-balloon-v1.csv", "hunt-balloon-v1.bin", "summary.json",
        "operator-examples.jsonl", "operator-examples.txt",
    }
    assert summary == json.loads((output / "summary.json").read_text())
    assert summary["record_count"] == 400 and summary["duration_ms"] == 20000
    assert summary["default_sim_mode"] == "SHADOW" and summary["default_owner"] == "PILOT"
    assert summary["actual_forwarding"] is summary["actuator_authorized"] is False
    assert summary["verified_capture"] is summary["measured_geometry"] is False
    jsonl = [json.loads(line) for line in (output / "hunt-balloon-v1.jsonl").read_text().splitlines()]
    assert jsonl == records
    with (output / "hunt-balloon-v1.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 400 and rows[0]["yaw_deg"] == "" and rows[300]["yaw_deg"] == "0.0"
    binary = (output / "hunt-balloon-v1.bin").read_bytes()
    assert len(binary) == 400 * 24 == summary["binary_bytes"]
    assert binary == b"".join(bytes.fromhex(r["packet_hex"]) for r in records)
    before = {p.name: p.read_bytes() for p in output.iterdir()}
    with pytest.raises(FileExistsError):
        demo.write_demo(output)
    assert before == {p.name: p.read_bytes() for p in output.iterdir()}


@pytest.mark.parametrize("kind", ["file", "directory", "symlink", "dangling"])
def test_existing_output_paths_are_never_overwritten(tmp_path, kind):
    output = tmp_path / "output"
    target = tmp_path / "target"
    if kind == "file":
        output.write_text("untouched")
    elif kind == "directory":
        output.mkdir()
    else:
        if kind == "symlink":
            target.mkdir()
        output.symlink_to(target, target_is_directory=True)
    with pytest.raises(FileExistsError):
        demo.write_demo(output)
    if kind == "file":
        assert output.read_text() == "untouched"
    if kind in ("symlink", "dangling"):
        assert output.is_symlink()
        assert not target.exists() or not list(target.iterdir())


def test_cli_stdlib_only_success_and_invalid_session(tmp_path):
    output = tmp_path / "demo"
    result = subprocess.run([sys.executable, "-S", str(Path(demo.__file__)), "--output", str(output),
                             "--session", "0x12345678"], check=True, text=True, capture_output=True)
    assert json.loads(result.stdout)["session"] == 0x12345678
    assert result.stderr == ""
    for session in ("0", "-1", "4294967296", "nan"):
        invalid_output = tmp_path / ("invalid" + session)
        result = subprocess.run([sys.executable, "-S", str(Path(demo.__file__)), "--output",
                                 str(invalid_output), "--session", session], text=True,
                                capture_output=True)
        assert result.returncode == 2 and not invalid_output.exists()


def test_simulator_imports_no_network_hardware_or_existing_codec():
    tree = ast.parse(Path(demo.__file__).read_text())
    modules = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            modules.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            modules.add(node.module)
    assert modules == {"argparse", "collections", "csv", "json", "math", "pathlib", "struct"}


def test_existing_enum_order_and_d7_codec_remain_separate():
    from dtr.flight import COMMANDS, LABELS, PHASES, decode_i2c, encode_i2c

    assert demo.COMMANDS == COMMANDS and demo.LABELS == LABELS and demo.PHASES == PHASES
    packet = encode_i2c(dict(cmd="TRACK", seq=321, phase="balloon",
                             target=dict(label="green_balloon", yaw_deg=25,
                                         elev_m=0.5, travel_m=6, age_ms=200)))
    assert packet.hex() == "d702410101000004c40932005802c800feff00c5"
    assert len(packet) == 20 and decode_i2c(packet)["seq"] == 321
    with pytest.raises(ValueError):
        demo.decode_sim(packet)


def test_portable_cpp_contract_matches_e1_e2_bytes(tmp_path, records):
    compiler = shutil.which("clang++") or shutil.which("g++")
    if compiler is None:
        pytest.skip("Host C++ compiler unavailable; no board compiler required")
    header = ROOT / "firmware/legacy/esp32_command_contract/command_contract.h"
    if not header.exists():
        pytest.skip("Legacy v1 command_contract.h not present in clean checkout")
    # Header alone provides only portable fixed-width types, layout and CRC.
    cpp = tmp_path / "contract.cpp"
    cpp.write_text('''
#include "firmware/legacy/esp32_command_contract/command_contract.h"
#include <cstdio>
#include <cstring>
using namespace dtr_command_contract;
int main() {
  const uint16_t endian = 1;
  if (*reinterpret_cast<const uint8_t*>(&endian) != 1) return 77;
  OperatorPacket op = {};
  op.magic = kOperatorMagic; op.version = kVersion; op.session = 0x13572468;
  op.op = static_cast<uint8_t>(OperatorOp::MODE_SHADOW);
  op.requested_sim_mode = static_cast<uint8_t>(SimMode::SHADOW);
  op.ttl_10ms = kDefaultTtl10ms;
  op.crc = crc8(reinterpret_cast<const uint8_t*>(&op));
  SimPacket sim = {};
  sim.magic = kSimMagic; sim.version = kVersion; sim.session = 0x13572468;
  sim.seq = 179; sim.source = kSimSource;
  sim.cmd = static_cast<uint8_t>(Command::TRACK);
  sim.phase = static_cast<uint8_t>(Phase::BALLOON);
  sim.label = static_cast<uint8_t>(Label::GREEN_BALLOON);
  sim.flags = YAW_VALID | ELEV_VALID | TRAVEL_VALID;
  sim.yaw_cd = -400; sim.elev_cm = 0; sim.travel_cm = 200;
  sim.age_ms = 150; sim.lost_100ms = kNotLost;
  sim.crc = crc8(reinterpret_cast<const uint8_t*>(&sim));
  const uint8_t* packets[] = {reinterpret_cast<const uint8_t*>(&op),
                             reinterpret_cast<const uint8_t*>(&sim)};
  for (const uint8_t* packet : packets) {
    for (size_t i = 0; i < kPacketSize; ++i) std::printf("%02x", packet[i]);
    std::printf("\\n");
  }
  StatusPacket status = {};
  status.magic = kStatusMagic; status.version = kVersion; status.session = 0x13572468;
  status.ack_seq = 179; status.ack_magic = kSimMagic;
  status.result = static_cast<uint8_t>(AckResult::SHADOW_LOGGED);
  status.actual_sim_mode = static_cast<uint8_t>(SimMode::SHADOW);
  status.owner = static_cast<uint8_t>(Owner::PILOT);
  status.flags = FAILSAFE; status.operator_age_ms = 50; status.sim_age_ms = 100;
  status.last_operator_seq = 7; status.last_sim_seq = 179;
  status.crc = crc8(reinterpret_cast<const uint8_t*>(&status));
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&status);
  for (size_t i = 0; i < kPacketSize; ++i) std::printf("%02x", bytes[i]);
  std::printf("\\n");
}
''')
    binary = tmp_path / "contract"
    subprocess.run([compiler, "-std=c++11", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(ROOT), str(cpp), "-o", str(binary)], check=True, capture_output=True)
    result = subprocess.run([str(binary)], text=True, capture_output=True)
    if result.returncode == 77:
        pytest.skip("Struct byte comparison requires little endian host")
    assert result.returncode == 0, result.stderr
    status = struct.pack("<BBIHBBBBBBHHHHB", 0xE3, 1, demo.DEFAULT_SESSION, 179,
                         0xE2, 3, 0, 1, 1, 2, 50, 100, 7, 179, 0)
    assert result.stdout.splitlines() == [SHADOW_PACKET, records[179]["packet_hex"],
                                         (status + bytes([demo.crc8(status)])).hex()]
