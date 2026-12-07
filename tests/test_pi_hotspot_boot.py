import subprocess

import pytest

from scripts import pi_hotspot_boot as boot
from scripts.pi_ap_compat import CompatError


UUID = 'e68c4663-87e8-4bb4-9e38-796f89e7d9a9'


class Supplicant:
    def __init__(self, key_mgmt='WPA-PSK'):
        self.calls = []
        self.key_mgmt = key_mgmt

    def __call__(self, args, **kwargs):
        self.calls.append((args, kwargs))
        if args[0] == boot.NMCLI:
            return subprocess.CompletedProcess(args, 0, 'activated', '')
        assert args[:3] == ['/usr/sbin/wpa_cli', '-i', 'wlan0']
        action = args[3]
        if action == 'list_networks':
            output = 'network id / ssid / bssid / flags\n17\tDTR-Drone-Bench\tany\t[CURRENT]\n'
        else:
            assert args[4] == '17', 'must use the discovered network ID'
            if action == 'get_network':
                output = dict(mode='2', proto='RSN', pairwise='CCMP', group='CCMP',
                              ieee80211w='0', key_mgmt=self.key_mgmt)[args[5]]
            else:
                if action == 'set_network':
                    assert args[5:] == ['key_mgmt', 'WPA-PSK']
                    self.key_mgmt = args[6]
                output = 'OK'
        return subprocess.CompletedProcess(args, 0, output, '')


@pytest.mark.parametrize('value', ['', 'not-a-uuid', UUID.upper(), UUID + '\n', None])
def test_invalid_uuid_is_rejected_before_any_command(value):
    backend = Supplicant()
    with pytest.raises(boot.BootError, match='canonical'):
        boot.bring_up(value, runner=backend)
    assert backend.calls == []


def test_exact_activation_and_already_compatible_ap_are_idempotent():
    backend = Supplicant()
    result = boot.bring_up(UUID, runner=backend)
    assert [row[0] for row in backend.calls[:2]] == [
        [boot.NMCLI, '--wait', '20', 'radio', 'wifi', 'on'],
        [boot.NMCLI, '--wait', '25', 'connection', 'up', 'uuid', UUID, 'ifname', 'wlan0'],
    ]
    assert not result['compatibility_changed']
    assert result['client_connection_verified'] is False
    assert not any(row[0][3] in ('set_network', 'disable_network', 'enable_network',
                               'select_network') for row in backend.calls[2:])


def test_extra_akm_is_rebuilt_once_with_dynamic_identity():
    backend = Supplicant('WPA-PSK WPA-PSK-SHA256')
    result = boot.bring_up(UUID, runner=backend)
    assert result['compatibility_changed']
    changes = [args[3] for args, _ in backend.calls[2:]
               if args[3] in ('set_network', 'disable_network', 'enable_network', 'select_network')]
    assert changes == ['set_network', 'disable_network', 'enable_network', 'select_network']


@pytest.mark.parametrize('failed_call', [0, 1])
def test_failed_activation_stops_before_compatibility_and_sanitizes(failed_call):
    calls = []

    def runner(args, **kwargs):
        calls.append(args)
        return subprocess.CompletedProcess(args, 1 if len(calls) - 1 == failed_call else 0,
                                           'SECRET-value', 'SECRET-value')

    with pytest.raises(boot.BootError) as error:
        boot.bring_up(UUID, runner=runner,
                      compat=lambda **_: pytest.fail('must not inspect after activation failure'))
    assert 'SECRET' not in str(error.value)
    assert len(calls) == failed_call + 1


def test_readiness_retries_are_bounded_and_never_mutate_unvalidated_ap():
    backend = Supplicant()
    attempts, sleeps = [], []

    def compat(**kwargs):
        attempts.append(kwargs['apply'])
        raise CompatError('not current')

    with pytest.raises(boot.BootError, match='did not become ready'):
        boot.bring_up(UUID, runner=backend, compat=compat, sleep=sleeps.append)
    assert attempts == [False] * 5
    assert sleeps == [0.5] * 4


def test_delayed_readiness_then_single_compatibility_change():
    backend = Supplicant()
    applies = []

    def compat(**kwargs):
        applies.append(kwargs['apply'])
        if len(applies) == 1:
            raise CompatError('not current')
        return {'configuration': {'key_mgmt': 'WPA-PSK WPA-PSK-SHA256'}}

    result = boot.bring_up(UUID, runner=backend, compat=compat, sleep=lambda _: None)
    assert applies == [False, False, True]
    assert result['compatibility_changed']


def test_mutation_timeout_reserves_rollback_time_and_still_fails():
    backend = Supplicant()
    now, rollbacks = [0.0], []

    def compat(**kwargs):
        if not kwargs['apply']:
            return {'configuration': {'key_mgmt': 'WPA-PSK WPA-PSK-SHA256'}}
        now[0] = 61
        with pytest.raises(subprocess.TimeoutExpired):
            kwargs['runner'](['synthetic-primary'], timeout=10)
        result = kwargs['runner'](['synthetic-rollback'], timeout=30)
        rollbacks.append(result)
        raise CompatError('rollback tried; primary failed')

    def runner(args, **kwargs):
        if args[0] == 'synthetic-rollback':
            assert kwargs['timeout'] == 19
            return subprocess.CompletedProcess(args, 0, 'OK', '')
        return backend(args, **kwargs)

    with pytest.raises(boot.BootError, match='state unverified'):
        boot.bring_up(UUID, runner=runner, compat=compat, clock=lambda: now[0])
    assert len(rollbacks) == 1


def test_activation_timeout_never_leaks_exception_arguments():
    def runner(args, **kwargs):
        raise subprocess.TimeoutExpired(['SECRET-command'], 1)

    with pytest.raises(boot.BootError) as error:
        boot.bring_up(UUID, runner=runner)
    assert 'SECRET' not in str(error.value)


def test_skip_compat_validates_ap_without_wpa_cli_mutation():
    backend = Supplicant('WPA-PSK WPA-PSK-SHA256')
    result = boot.bring_up(UUID, runner=backend, skip_compat=True)
    assert not result['compatibility_changed']
    assert result['client_connection_verified'] is False
    assert not any(
        args[3] in ('set_network', 'disable_network', 'enable_network', 'select_network')
        for args, _ in backend.calls[2:]
    )
