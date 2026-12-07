import json
from pathlib import Path
import subprocess
import sys

import pytest

from scripts import run_ground_station as station


@pytest.fixture
def configuration(tmp_path):
    binary = tmp_path / 'laptop-link'
    binary.write_text('synthetic executable')
    binary.chmod(0o700)
    key = tmp_path / 'ground.key'
    key.write_bytes(bytes(range(32)))
    key.chmod(0o600)
    identity = tmp_path / 'ssh-test-identity'
    identity.write_text('synthetic identity; never used for authentication')
    identity.chmod(0o600)
    raw = dict(binary=str(binary), key_file=str(key),
               runtime_dir=str(tmp_path / 'runtime'), wifi_interface='en1')
    filename = tmp_path / 'config.json'

    def load(**changes):
        filename.write_text(json.dumps(raw | changes))
        return station.load_config(str(filename))

    return raw, filename, identity, load


def test_config_rejects_unsafe_or_incomplete_input(configuration):
    raw, filename, _, load = configuration
    assert load().wifi_interface == 'en1'
    for changes in [dict(binary='relative'), dict(extra=True),
                    dict(wifi_interface='en1\n--other'), dict(capture_dir='/tmp/captures')]:
        with pytest.raises(station.StartupError):
            load(**changes)
    key = Path(raw['key_file'])
    key.chmod(0o644)
    with pytest.raises(station.StartupError, match='other users'):
        load()
    key.chmod(0o600)
    key.write_bytes(b'bad length')
    with pytest.raises(station.StartupError, match='32 raw bytes'):
        load()
    filename.write_text('[]')
    with pytest.raises(station.StartupError):
        station.load_config(str(filename))


def test_exact_commands_and_optional_tunnel(configuration, tmp_path):
    _, _, identity, load = configuration
    config = load()
    assert station.tunnel_command(config) is None
    command = station.station_command(config, tmp_path)
    assert command[command.index('--peer') + 1] == '192.168.50.1:47110'
    assert command[command.index('--listen') + 1] == '127.0.0.1:8782'
    assert command[command.index('--interface') + 1] == 'en1'
    assert command[command.index('--seconds') + 1] == '0'
    assert '--capture-dir' not in command
    ssh = station.tunnel_command(load(ssh_identity=str(identity)))
    for option in ('BatchMode=yes', 'StrictHostKeyChecking=yes', 'IdentitiesOnly=yes',
                   'HostKeyAlias=vision.local', 'ExitOnForwardFailure=yes',
                   'ControlMaster=no', 'ControlPath=none'):
        assert option in ssh
    assert ssh[ssh.index('-B') + 1] == 'en1'
    assert ssh[-3:] == ['-L', '127.0.0.1:8771:127.0.0.1:8771', 'pacman@192.168.50.1']
    assert not any('password' in arg.lower() for arg in ssh)


def test_single_instance_release_and_runtime_privacy(tmp_path):
    runtime = tmp_path / 'runtime'
    with station.single_instance(runtime):
        with pytest.raises(station.StartupError, match='already owns'):
            with station.single_instance(runtime):
                pass
    with station.single_instance(runtime):
        assert runtime.stat().st_mode & 0o777 == 0o700
    runtime.chmod(0o755)
    with pytest.raises(station.StartupError, match='private directory'):
        with station.single_instance(runtime):
            pass


class ClockStop:
    def __init__(self, duration):
        self.now = 0.0
        self.duration = duration

    def is_set(self):
        return self.now >= self.duration

    def wait(self, delay):
        self.now += delay


class Process:
    def __init__(self, code=None):
        self.returncode = code

    def poll(self):
        return self.returncode


def test_tunnel_retries_without_restarting_console(configuration):
    _, _, identity, load = configuration
    config = load(ssh_identity=str(identity))
    stop = ClockStop(110)
    calls, cleaned = [], []

    def spawn(command, **kwargs):
        process = Process(255 if command[0] == '/usr/bin/ssh' else None)
        calls.append((stop.now, command, process))
        assert kwargs['start_new_session'] and kwargs['close_fds']
        return process

    assert station.run(config, stop, popen=spawn, cleanup=cleaned.append,
                       clock=lambda: stop.now) == 0
    laptops = [call for call in calls if call[1][0] != '/usr/bin/ssh']
    tunnels = [call for call in calls if call[1][0] == '/usr/bin/ssh']
    assert len(laptops) == 1
    delays = [b[0] - a[0] for a, b in zip(tunnels, tunnels[1:])]
    assert delays[:3] == [1.25, 2.25, 4.25]
    assert max(delays) <= 30.25
    assert len(cleaned) == len(calls)
    assert len({id(process) for process in cleaned}) == len(cleaned)


def test_wifi_startup_failure_retries_with_new_journals(configuration):
    *_, load = configuration
    stop = ClockStop(15)
    calls, cleaned = [], []

    def spawn(command, **_):
        process = Process(1 if len(calls) < 3 else None)
        calls.append((stop.now, command, process))
        return process

    config = load()
    assert station.run(config, stop, popen=spawn, cleanup=cleaned.append,
                       clock=lambda: stop.now) == 0
    assert len(calls) == 4
    journals = [args[args.index('--journal') + 1] for _, args, _ in calls]
    assert len(set(journals)) == 4
    assert [call[0] for call in calls] == [0, 1.25, 3.5, 7.75]
    assert len(cleaned) == 4
    for journal in journals:
        assert Path(journal).parent.stat().st_mode & 0o777 == 0o700
    for log in config.runtime_dir.rglob('*.log'):
        assert log.stat().st_mode & 0o777 == 0o600


def test_start_exception_still_cleans_existing_child(configuration):
    _, _, identity, load = configuration
    child = Process()
    cleaned = []

    def spawn(command, **_):
        if command[0] == '/usr/bin/ssh':
            raise OSError('synthetic startup failure')
        return child

    with pytest.raises(OSError):
        station.run(load(ssh_identity=str(identity)), ClockStop(1), popen=spawn,
                    cleanup=cleaned.append, clock=lambda: 0)
    assert cleaned == [child]


def test_cleanup_only_stops_its_owned_process_group():
    command = [sys.executable, '-c', 'import time; time.sleep(60)']
    owned = subprocess.Popen(command, start_new_session=True, stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
    other = subprocess.Popen(command, start_new_session=True, stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
    try:
        station.stop_child(owned)
        assert owned.poll() is not None
        assert other.poll() is None
    finally:
        if owned.poll() is None:
            station.stop_child(owned)
        station.stop_child(other)
