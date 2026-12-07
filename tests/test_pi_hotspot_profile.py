import configparser
import hashlib
import os
import stat
import uuid

import pytest

from scripts.pi_hotspot_profile import main, write_profile


@pytest.fixture
def files(tmp_path):
    password = tmp_path / "password"
    password.write_bytes(b"password\n")
    password.chmod(0o600)
    return password, tmp_path / "hotspot.nmconnection"


def load(output):
    profile = configparser.ConfigParser()
    profile.read(output)
    return profile


def test_wpa2_known_vector_and_private_profile(files):
    password, output = files
    connection_uuid = write_profile(password, output, ssid="IEEE")
    profile = load(output)
    assert profile["wifi-security"]["psk"] == (
        "f42c6fc52df0ebef9ebb4b90b38a5f902e83fe1b135a70e23aed762e9710a12e")
    assert dict(profile["connection"]) == {
        "id": "dtr-drone-link", "uuid": connection_uuid, "type": "wifi",
        "interface-name": "wlan0", "autoconnect": "true"}
    assert uuid.UUID(connection_uuid).version == 4
    assert dict(profile["wifi"]) == {
        "mode": "ap", "band": "bg", "channel": "6", "ssid": "IEEE"}
    assert {key: profile["wifi-security"][key]
            for key in ("key-mgmt", "proto", "pairwise", "group")} == {
                "key-mgmt": "wpa-psk", "proto": "rsn", "pairwise": "ccmp", "group": "ccmp"}
    assert dict(profile["ipv4"]) == {
        "method": "shared", "address1": "192.168.50.1/24", "never-default": "true"}
    assert dict(profile["ipv6"]) == {"method": "disabled"}
    assert stat.S_IMODE(output.stat().st_mode) == 0o600


@pytest.mark.parametrize("disable", [False, True])
def test_explicit_old_driver_pmf_compatibility_keeps_wpa2(files, disable):
    password, output = files
    write_profile(password, output, disable_pmf=disable)
    security = load(output)["wifi-security"]
    assert security.get("pmf") == ("1" if disable else None)
    assert security["key-mgmt"] == "wpa-psk" and security["proto"] == "rsn"
    assert security["pairwise"] == security["group"] == "ccmp"


@pytest.mark.parametrize("ending", [b"", b"\n"])
def test_preserves_password_spaces_and_escapes_punctuation_via_psk(files, ending):
    password, output = files
    raw = b" pass;word\\#= "
    password.write_bytes(raw + ending)
    write_profile(password, output, ssid="DTR Drone")
    expected = hashlib.pbkdf2_hmac("sha1", raw, b"DTR Drone", 4096, 32).hex()
    assert load(output)["wifi-security"]["psk"] == expected
    assert raw.decode() not in output.read_text()


@pytest.mark.parametrize("raw", [b"short", b"x" * 64, b"x" * 1000, b"x" * 8 + b"\n\n",
                                 b"password\r\n", b"pass\nword", b"pass\x00word",
                                 b"pass\tword", b"pass\xffword", b"pass\x7fword"])
def test_rejects_invalid_password_without_output(files, raw):
    password, output = files
    password.write_bytes(raw)
    with pytest.raises(ValueError, match="Password file needs"):
        write_profile(password, output)
    assert not output.exists()


@pytest.mark.parametrize("options", [
    {"ssid": ""}, {"ssid": "x" * 33}, {"ssid": "caf\u00e9"}, {"ssid": "ssid\nkey=bad"},
    {"ssid": "ssid;value"}, {"ssid": " leading"}, {"ssid": "trailing "},
    {"interface": "wlan0\nkey=bad"}, {"interface": "x" * 16}, {"interface": "-wlan0"},
    {"name": "bad/name"}, {"name": "x" * 65}, {"name": "bad\nkey=bad"},
    {"address": "192.168.50.0/24"}, {"address": "192.168.50.255/24"},
    {"address": "192.168.50.1/16"}, {"address": "192.168.50.1"},
    {"address": "8.8.8.8/24"}, {"address": "127.0.0.1/24"},
    {"address": "169.254.1.1/24"}, {"address": "fd00::1/24"},
    {"address": "192.168.50.1/24\nmethod=auto"},
])
def test_rejects_unsafe_or_inapplicable_values(files, options):
    password, output = files
    with pytest.raises(ValueError):
        write_profile(password, output, **options)
    assert not output.exists()


@pytest.mark.parametrize("address", ["10.20.30.1/24", "172.16.4.1/24", "192.168.77.254/24"])
def test_accepts_private_host_addresses_and_custom_identifiers(files, address):
    password, output = files
    write_profile(password, output, address=address, interface="wlan1", name="dtr_2")
    profile = load(output)
    assert profile["ipv4"]["address1"] == address
    assert profile["connection"]["interface-name"] == "wlan1"
    assert profile["connection"]["id"] == "dtr_2"


@pytest.mark.parametrize("symlink", [False, True])
def test_never_overwrites_existing_file_or_symlink(files, tmp_path, symlink):
    password, output = files
    target = tmp_path / "untouched"
    target.write_text("existing")
    if symlink:
        output.symlink_to(target)
    else:
        output.write_text("existing")
    with pytest.raises(FileExistsError):
        write_profile(password, output)
    assert output.read_text() == target.read_text() == "existing"
    assert output.is_symlink() is symlink


def test_dangling_symlink_and_wrong_suffix_are_rejected(files, tmp_path):
    password, output = files
    output.symlink_to(tmp_path / "absent")
    with pytest.raises(FileExistsError):
        write_profile(password, output)
    assert not (tmp_path / "absent").exists()
    with pytest.raises(ValueError, match="suffix"):
        write_profile(password, tmp_path / "wrong-extension")


def test_exact_private_mode_with_restrictive_umask(files):
    password, output = files
    previous = os.umask(0o777)
    try:
        write_profile(password, output)
    finally:
        os.umask(previous)
    assert stat.S_IMODE(output.stat().st_mode) == 0o600


def test_cli_success_contains_metadata_without_secret(files, capsys):
    password, output = files
    main(["--password-file", str(password), "--output", str(output)])
    captured = capsys.readouterr()
    psk = load(output)["wifi-security"]["psk"]
    assert str(output) in captured.out and "DTR-Drone" in captured.out
    assert "UUID=" in captured.out and "network secret" in captured.out
    assert "password" not in captured.out and psk not in captured.out
    assert captured.err == ""


@pytest.mark.parametrize("kind", ["password", "unknown", "invalid-ssid", "unreadable"])
def test_cli_errors_never_echo_secret_values(files, capsys, kind):
    password, output = files
    secret = "SECRET-never-print-this"
    argv = ["--password-file", str(password), "--output", str(output)]
    if kind == "password":
        password.write_text(secret + "\n\n")
    elif kind == "unknown":
        argv += ["--password", secret]
    elif kind == "invalid-ssid":
        argv += ["--ssid", secret + "\nkey=bad"]
    else:
        password.unlink()
    with pytest.raises(SystemExit) as exc:
        main(argv)
    assert exc.value.code == 2
    captured = capsys.readouterr()
    assert secret not in captured.out + captured.err
    assert not output.exists()
