"""Offline control fixtures; no AP or client connection claims."""

import subprocess

import pytest

from scripts.pi_ap_compat import CompatError, FIELDS, WPA_CLI, run_compat


class Supplicant:
    def __init__(self):
        self.calls = []
        self.values = dict(zip(FIELDS, ("2", "RSN", "CCMP", "CCMP", "0",
                                       "WPA-PSK WPA-PSK-SHA256")))
        self.rows = "7\tDTR-Drone-Bench\tany\t[CURRENT]"
        self.fail = None
        self.transient = False

    def __call__(self, argv, **kwargs):
        assert argv[:3] == [WPA_CLI, "-i", "wlan0"]
        assert kwargs == dict(capture_output=True, text=True, timeout=10, check=False)
        args = argv[3:]
        self.calls.append(args)
        if args == self.fail:
            self.fail = None
            return subprocess.CompletedProcess(argv, 0, "FAIL\n", "")
        if args[0] == "list_networks":
            rows = self.rows
            if self.transient and any(call[0] == "select_network" for call in self.calls):
                rows = rows.replace("[CURRENT]", "")
            value = "network id / ssid / bssid / flags\n" + rows + "\n"
        elif args[0] == "get_network":
            assert args[1] == "7"
            value = self.values[args[2]]  # Real get_network can omit final LF.
        else:
            assert args[1] == "7"
            if args[0] == "set_network":
                self.values[args[2]] = args[3]
            value = "OK\n"
        return subprocess.CompletedProcess(argv, 0, value, "")


def writes(fake):
    return [call for call in fake.calls if call[0] not in ("list_networks", "get_network")]


def test_inspect_never_writes_or_reads_secrets():
    fake = Supplicant()
    result = run_compat(runner=fake)
    assert not writes(fake)
    assert not result["applied_config_only"]
    assert not result["client_connection_verified"]
    assert {call[2] for call in fake.calls if call[0] == "get_network"} == set(FIELDS)


def test_apply_exact_ap_rebuild_and_transient_current():
    fake = Supplicant()
    fake.transient = True
    result = run_compat(apply=True, runner=fake)
    assert writes(fake) == [["set_network", "7", "key_mgmt", "WPA-PSK"],
                            ["disable_network", "7"], ["enable_network", "7"],
                            ["select_network", "7"]]
    assert result["applied_config_only"]
    assert not result["current"]
    assert not result["client_connection_verified"]


@pytest.mark.parametrize("field,value", [("mode", "0"), ("proto", "WPA RSN"),
                         ("pairwise", "CCMP TKIP"), ("group", "TKIP"),
                         ("ieee80211w", "1"), ("key_mgmt", "SAE"),
                         ("key_mgmt", "WPA-PSK SAE")])
def test_reject_security_mismatch_before_write(field, value):
    fake = Supplicant()
    fake.values[field] = value
    with pytest.raises(CompatError):
        run_compat(apply=True, runner=fake)
    assert not writes(fake)


def test_duplicate_ssid_rejected():
    fake = Supplicant()
    fake.rows += "\n9\tDTR-Drone-Bench\tany\t"
    with pytest.raises(CompatError):
        run_compat(apply=True, runner=fake)
    assert not writes(fake)


def test_noncurrent_rejected():
    fake = Supplicant()
    fake.rows = fake.rows.replace("[CURRENT]", "")
    with pytest.raises(CompatError):
        run_compat(apply=True, runner=fake)
    assert not writes(fake)


@pytest.mark.parametrize("failure", [["disable_network", "7"], ["enable_network", "7"],
                         ["select_network", "7"]])
def test_failure_restores_and_rebuilds(failure):
    fake = Supplicant()
    fake.fail = failure
    with pytest.raises(CompatError, match="rollback commands acknowledged"):
        run_compat(apply=True, runner=fake)
    assert writes(fake)[-4:] == [["set_network", "7", "key_mgmt", "WPA-PSK WPA-PSK-SHA256"],
                                 ["disable_network", "7"], ["enable_network", "7"],
                                 ["select_network", "7"]]


def test_explicit_initial_rejection_does_not_restart_any_network():
    fake = Supplicant()
    fake.fail = ["set_network", "7", "key_mgmt", "WPA-PSK"]
    with pytest.raises(CompatError, match="no rollback needed"):
        run_compat(apply=True, runner=fake)
    assert writes(fake) == [fake.calls[-1]]
    assert writes(fake)[0][0] == "set_network"


def test_other_enabled_network_prevents_select_network_side_effects():
    fake = Supplicant()
    fake.rows += "\n8\tHome-network\tany\t"
    with pytest.raises(CompatError, match="dedicated AP interface"):
        run_compat(apply=True, runner=fake)
    assert not writes(fake)


@pytest.mark.parametrize("replacement", ["9\tDTR-Drone-Bench\tany\t[CURRENT]",
                                        "7\tHome-network\tany\t[CURRENT]"])
def test_replaced_network_identity_is_never_used_for_rollback(replacement):
    fake = Supplicant()

    def runner(argv, **kwargs):
        result = fake(argv, **kwargs)
        if argv[3] == "select_network":
            fake.rows = replacement
        return result

    with pytest.raises(CompatError, match="rollback skipped"):
        run_compat(apply=True, runner=runner)
    assert len(writes(fake)) == 4


def test_output_decode_failure_is_sanitized_and_rolls_back_known_ap():
    fake = Supplicant()
    failed = False

    def runner(argv, **kwargs):
        nonlocal failed
        if argv[3] == "enable_network" and not failed:
            failed = True
            raise UnicodeDecodeError("utf-8", b"\xff", 0, 1, "private diagnostic")
        return fake(argv, **kwargs)

    with pytest.raises(CompatError, match="rollback commands acknowledged") as error:
        run_compat(apply=True, runner=runner)
    assert "private diagnostic" not in str(error.value)
    assert writes(fake)[-4:] == [["set_network", "7", "key_mgmt", "WPA-PSK WPA-PSK-SHA256"],
                                ["disable_network", "7"], ["enable_network", "7"],
                                ["select_network", "7"]]


@pytest.mark.parametrize("kwargs", [{"interface": "wlan0;bad"}, {"ssid": "bad\nSSID"},
                                    {"ssid": " Leading"}])
def test_invalid_inputs_make_no_calls(kwargs):
    fake = Supplicant()
    with pytest.raises(CompatError):
        run_compat(runner=fake, **kwargs)
    assert fake.calls == []


def test_rollback_reports_failure_and_still_attempts_remaining_commands():
    fake = Supplicant()

    def runner(argv, **kwargs):
        result = fake(argv, **kwargs)
        if argv[3] == "enable_network":
            return subprocess.CompletedProcess(argv, 0, "FAIL", "")
        return result

    with pytest.raises(CompatError, match="rollback one or more commands failed"):
        run_compat(apply=True, runner=runner)
    assert fake.calls[-1] == ["select_network", "7"]


def test_execution_error_is_sanitized():
    def runner(*args, **kwargs):
        raise OSError("sensitive injected diagnostic")

    with pytest.raises(CompatError, match=r"^wpa_cli execution failed\.$"):
        run_compat(runner=runner)


@pytest.mark.parametrize("rows", ["7 bad row", "x\tDTR-Drone-Bench\tany\t[CURRENT]",
                                  "7\tAnother-SSID\tany\t[CURRENT]"])
def test_bad_or_missing_network_never_writes(rows):
    fake = Supplicant()
    fake.rows = rows
    with pytest.raises(CompatError):
        run_compat(apply=True, runner=fake)
    assert not writes(fake)
