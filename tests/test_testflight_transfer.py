import base64
import io
import json
import os
from pathlib import Path
import subprocess
import tarfile
from types import SimpleNamespace
import zipfile

import pytest

from scripts import package_testflight_transfer as builder
from scripts.testflight_templates import macbook_station as launcher


def python_archive(path, extras=()):
    with tarfile.open(path, 'w:gz') as archive:
        for name, value, kind in [('python/bin/python3.11', b'fake interpreter', 'file'), *extras]:
            member = tarfile.TarInfo(name)
            if kind == 'file':
                member.size, member.mode = len(value), 0o755
                archive.addfile(member, io.BytesIO(value))
            else:
                member.type, member.linkname = tarfile.SYMTYPE, value
                archive.addfile(member)


def wheelhouse(folder):
    folder.mkdir()
    for name, version in builder.DEPENDENCIES.items():
        distribution = name.replace('-', '_')
        with zipfile.ZipFile(folder / f'{distribution}-{version}-py3-none-any.whl', 'w') as archive:
            archive.writestr(f'{distribution}-{version}.dist-info/METADATA',
                             f'Metadata-Version: 2.1\nName: {name}\nVersion: {version}\n')


@pytest.fixture
def inputs(tmp_path):
    repo = tmp_path / 'repo'
    required = {'scripts/run_ground_station.py': 'source launcher',
                'scripts/process_raw_capture.py': 'source processor',
                'src/dtr/raw_capture.py': 'source capture',
                'network/go.mod': 'module test\ngo 1.25.0\n',
                'network/protocol/types.go': 'package protocol\nconst Version = 4\n',
                'scripts/pi_hotspot_boot.py': '# source boot helper',
                'firmware/esp32_command_contract/command_contract.h': '// proposed contract',
                'configs/camera_mount.json': '{"calibrated": false}',
                'tests/test_capture.py': 'def test_source(): pass'}
    for name, value in required.items():
        path = repo / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(value)
    secret = repo / 'output/private/key'
    secret.parent.mkdir(parents=True)
    secret.write_text('must never enter source snapshot')
    (repo / '.env').write_text('PRIVATE=must never enter source snapshot')
    credentials = {}
    for name, value in {'key_file': b'x' * 32,
                        'ssh_identity': b'fake-private-capture-identity',
                        'known_hosts': b'vision.local ssh-ed25519 ' + base64.b64encode(b'fake-public-host-key'),
                        'wifi_password_file': b'fake-private-wifi-password'}.items():
        path = tmp_path / name
        path.write_bytes(value)
        path.chmod(0o600)
        credentials[name] = path
    archives, wheels = {}, {}
    for arch in builder.ARCHITECTURES:
        archives[arch] = tmp_path / (arch + '.tar.gz')
        python_archive(archives[arch])
        wheels[arch] = tmp_path / ('wheels-' + arch)
        wheelhouse(wheels[arch])
    return repo, dict(python_archives=archives, wheelhouses=wheels, **credentials)


def fake_compiler(repo, destination, platform, architecture, command, go):
    destination.write_bytes(f'fake {platform} {architecture} {command}'.encode())


@pytest.mark.parametrize('wire_version', [4, 5])
def test_build_separates_credentials_and_pins_current_source(inputs, tmp_path, wire_version):
    repo, arguments = inputs
    (repo / 'network/protocol/types.go').write_text(f'package protocol\n/*\nVersion = 4\n*/\nconst Version = {wire_version}\n')
    output = tmp_path / 'MacBook kit'
    result = builder.package(repo, output, **arguments, compiler=fake_compiler)
    assert result['capture_review_included'] and result['credentials_separate']
    assert not result['macbook_live_check_complete']
    assert not (output / 'private').exists()
    for arch in builder.ARCHITECTURES:
        assert (output / 'bin' / ('laptop-link-' + arch)).is_file()
        assert (output / 'bin' / ('linkctl-' + arch)).is_file()
        assert (output / 'offline' / ('python-' + arch + '.tar.gz')).is_file()
    manifest = json.loads((output / 'MANIFEST.json').read_text())
    assert manifest['wire_version'] == wire_version and not manifest['includes_credentials']
    assert f'wire protocol v{wire_version}.' in (output / 'README.txt').read_text()
    assert manifest['minimum_macos'] == 13
    assert (output / 'source/scripts/pi_hotspot_boot.py').is_file()
    assert (output / 'source/firmware/esp32_command_contract/command_contract.h').is_file()
    assert manifest['files']['source/configs/camera_mount.json'] == builder.digest(
        repo / 'configs/camera_mount.json')
    source = json.loads((output / 'SOURCE-MANIFEST.json').read_text())
    assert source['kind'] == 'uncommitted-working-tree-snapshot'
    assert not source['snapshot_is_committed']
    assert not (output / 'source/.env').exists()
    assert not (output / 'source/output').exists()
    with zipfile.ZipFile(result['program_zip']) as archive:
        content = b''.join(archive.read(info) for info in archive.infolist() if not info.is_dir())
        for name in ('key_file', 'ssh_identity', 'wifi_password_file'):
            assert arguments[name].read_bytes() not in content
    private = Path(result['private_folder']) / 'private'
    assert (private / 'ground.key').read_bytes() == b'x' * 32
    assert (private / 'ground.key').stat().st_mode & 0o777 == 0o600
    subprocess.run(['/usr/bin/shasum', '-a', '256', '-c', 'SHA256SUMS'],
                   cwd=output, check=True, capture_output=True)
    for command in output.glob('*.command'):
        subprocess.run(['/bin/bash', '-n', str(command)], check=True)


def test_existing_outputs_and_source_snapshot_are_preserved(inputs, tmp_path):
    repo, arguments = inputs
    output = tmp_path / 'existing'
    output.mkdir()
    marker = output / 'mine'
    marker.write_text('unchanged')
    with pytest.raises(FileExistsError):
        builder.package(repo, output, **arguments, compiler=fake_compiler)
    assert marker.read_text() == 'unchanged'
    output = tmp_path / 'new'

    compile_roots = []

    def changing_compiler(snapshot, *args):
        compile_roots.append(snapshot)
        assert snapshot != repo
        assert (snapshot / 'src/dtr/raw_capture.py').read_text() == 'source capture'
        fake_compiler(snapshot, *args)
        (repo / 'src/dtr/raw_capture.py').unlink(missing_ok=True)
        (repo / 'network/late.go').write_text('package late')
        assert not (snapshot / 'network/late.go').exists()

    builder.package(repo, output, **arguments, compiler=changing_compiler)
    assert len(compile_roots) == 5
    assert (output / 'source/src/dtr/raw_capture.py').read_text() == 'source capture'
    assert not (output / 'source/network/late.go').exists()


@pytest.mark.parametrize('extras', [
    [('../escaped', b'bad', 'file')],
    [('python/escape', '/outside', 'link')],
    [('python/escape', '../../outside', 'link')],
    [('python/link', 'bin', 'link'), ('python/link/member', b'bad', 'file')],
    [('python/a', 'b', 'link'), ('python/b', 'a', 'link')],
])
def test_runtime_archive_rejects_unsafe_extraction(tmp_path, extras):
    archive = tmp_path / 'bad.tar.gz'
    python_archive(archive, extras)
    with pytest.raises(ValueError):
        builder.validate_python_archive(archive)


def test_credential_import_never_overwrites_existing_pairing(inputs, tmp_path):
    repo, arguments = inputs
    output = tmp_path / 'kit'
    result = builder.package(repo, output, **arguments, compiler=fake_compiler)
    imported = launcher.import_private(output)
    assert (imported / 'ground.key').read_bytes() == b'x' * 32
    (imported / 'ground.key').write_bytes(b'y' * 32)
    launcher.import_private(output)
    assert (imported / 'ground.key').read_bytes() == b'y' * 32
    (imported / 'capture_ed25519').unlink()
    (imported / 'capture_ed25519').symlink_to(arguments['ssh_identity'])
    with pytest.raises(ValueError, match='regular file'):
        launcher.import_private(output)
    assert Path(result['private_zip']).is_file()


def test_setup_is_offline_and_uses_kit_relative_capture_source(inputs, tmp_path):
    repo, arguments = inputs
    kit = tmp_path / 'kit with spaces'
    builder.package(repo, kit, **arguments, compiler=fake_compiler)
    python = launcher.paths(kit, 'arm64')['python']
    python.parent.mkdir(parents=True)
    python.write_text('fake runtime')
    calls = []

    def run(command, **kwargs):
        calls.append((command, kwargs))

    launcher.setup(kit, 'arm64', runner=run)
    assert len(calls) == 2
    install = calls[0][0]
    for option in ('--isolated', '--no-index', '--no-deps', '--require-hashes'):
        assert option in install
    assert install[install.index('--find-links') + 1] == str(kit / 'offline/wheels-arm64')
    env = calls[0][1]['env']
    assert str(kit / 'source/src') in env['PYTHONPATH']
    assert launcher.paths(kit, 'arm64')['site'].is_dir()
    calls.clear()
    launcher.setup(kit, 'arm64', runner=run)
    assert len(calls) == 1  # Re-check imports; never reinstall an existing site silently.


def test_wifi_detection_and_pinned_tunnel_handle_spaces(tmp_path):
    class Result:
        stdout = 'Hardware Port: Ethernet\nDevice: en0\n\nHardware Port: Wi-Fi\nDevice: en7\n'

    assert launcher.wifi_interface(runner=lambda *args, **kwargs: Result()) == 'en7'
    host_file = tmp_path / 'kit with spaces/private/known_hosts'
    command = launcher.private_tunnel(lambda config: ['/usr/bin/ssh', '-N', 'pacman@192.168.50.1'],
                                      None, host_file)
    assert 'IdentityAgent=none' in command and 'GlobalKnownHostsFile=/dev/null' in command
    assert '-F' in command and '/dev/null' in command
    host_option = next(value for value in command if value.startswith('UserKnownHostsFile='))
    assert host_option == 'UserKnownHostsFile="' + str(host_file) + '"'


def test_incomplete_wheelhouse_fails_before_publishing(inputs, tmp_path):
    repo, arguments = inputs
    next(arguments['wheelhouses']['arm64'].glob('numpy*.whl')).unlink()
    output = tmp_path / 'not-built'
    with pytest.raises(ValueError, match='missing a pinned'):
        builder.package(repo, output, **arguments, compiler=fake_compiler)
    assert not output.exists()


def test_start_wires_existing_supervisor_with_capture_and_pinned_host(inputs, tmp_path, monkeypatch):
    repo, arguments = inputs
    kit = tmp_path / 'MacBook kit'
    builder.package(repo, kit, **arguments, compiler=fake_compiler)
    launcher.paths(kit, 'arm64')['site'].mkdir(parents=True)
    calls = []

    class Probe:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def setsockopt(self, level, option, value):
            assert (level, option, value) == (launcher.socket.SOL_SOCKET, launcher.socket.SO_REUSEADDR, 1)

        def bind(self, address):
            assert address[0] == '127.0.0.1' and address[1] in (8782, 8771)

    station = SimpleNamespace(Config=lambda **values: SimpleNamespace(**values),
                              tunnel_command=lambda config: ['/usr/bin/ssh', '-N',
                                                              'pacman@192.168.50.1'],
                              StartupError=RuntimeError)

    def supervise(config, stop):
        calls.append((config, station.tunnel_command(config)))
        return 0

    station.run = supervise
    monkeypatch.setattr(launcher, 'architecture', lambda: 'arm64')
    monkeypatch.setattr(launcher, 'wifi_interface', lambda: 'en7')
    monkeypatch.setattr(launcher, 'load_station', lambda kit: station)
    monkeypatch.setattr(launcher.socket, 'socket', Probe)
    monkeypatch.setattr(launcher.signal, 'signal', lambda *args: None)
    monkeypatch.setattr(launcher.os, 'environ', dict(os.environ))
    assert launcher.start(kit) == 0
    config, ssh = calls[0]
    assert config.capture_python == kit / 'tools/capture-python'
    assert config.capture_processor == kit / 'source/scripts/process_raw_capture.py'
    assert config.capture_dir == kit / 'Captures'
    assert config.wifi_interface == 'en7'
    assert 'StrictHostKeyChecking=no' not in ssh
    assert 'IdentityAgent=none' in ssh
    assert any(value == 'UserKnownHostsFile="' + str(kit / 'private/known_hosts') + '"'
               for value in ssh)


@pytest.mark.parametrize('occupied', (8771, 8782))
def test_start_refuses_existing_capture_or_console_service(inputs, tmp_path, monkeypatch, occupied):
    repo, arguments = inputs
    kit = tmp_path / 'MacBook kit'
    builder.package(repo, kit, **arguments, compiler=fake_compiler)
    launcher.paths(kit, 'arm64')['site'].mkdir(parents=True)

    class Probe:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def setsockopt(self, level, option, value):
            assert (level, option, value) == (launcher.socket.SOL_SOCKET, launcher.socket.SO_REUSEADDR, 1)

        def bind(self, address):
            if address[1] == occupied:
                raise OSError('Address already in use')

    monkeypatch.setattr(launcher, 'architecture', lambda: 'arm64')
    monkeypatch.setattr(launcher.socket, 'socket', Probe)
    monkeypatch.setattr(launcher, 'load_station', lambda kit: pytest.fail('Started despite conflict'))
    with pytest.raises(ValueError, match=f'Port {occupied} is already in use'):
        launcher.start(kit)
