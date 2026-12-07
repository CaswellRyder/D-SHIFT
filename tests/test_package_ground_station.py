"""Portable-kit tests use synthetic keys, fake tools and no Pi/network access."""

import os
from pathlib import Path
import signal
import subprocess
import time
import zipfile

import pytest

from scripts import package_ground_station as kit


@pytest.fixture
def inputs(tmp_path):
    repo = tmp_path / 'source repo'
    (repo / 'network').mkdir(parents=True)
    (repo / 'network/go.mod').write_text('module synthetic\n')
    key = tmp_path / 'synthetic.key'
    key.write_bytes(bytes(range(32)))
    key.chmod(0o600)

    def compile_fake(repo, destination, architecture, go):
        assert repo.name == 'source repo' and architecture in ('arm64', 'amd64')
        destination.write_text('#!/bin/bash\nexit 1\n')

    return dict(repo=repo, key_file=key, output=tmp_path / 'private kit', compiler=compile_fake)


def test_private_kit_is_relocatable_and_contains_only_declared_material(inputs, tmp_path):
    result = kit.package(**inputs)
    folder = Path(result['folder'])
    expected = {'bin/laptop-link-arm64', 'bin/laptop-link-amd64', 'private/ground.key',
                'Start Ground Station.command', 'Verify Kit.command', 'README.txt', 'SHA256SUMS'}
    assert {p.relative_to(folder).as_posix() for p in folder.rglob('*') if p.is_file()} == expected
    assert result['private'] and result['includes_pairing_key']
    assert not result['capture_service_configured'] and not result['motor_execution_available']
    assert (folder / 'private/ground.key').read_bytes() == bytes(range(32))
    assert folder.stat().st_mode & 0o777 == 0o700
    assert (folder / 'private').stat().st_mode & 0o777 == 0o700
    assert (folder / 'private/ground.key').stat().st_mode & 0o777 == 0o600
    assert Path(result['zip']).stat().st_mode & 0o777 == 0o600
    assert result['zip_sha256'] == kit.digest(result['zip'])
    sums = (folder / 'SHA256SUMS').read_text()
    assert 'ground.key' not in sums
    assert str(inputs['repo']) not in (folder / 'Start Ground Station.command').read_text()
    assert str(inputs['key_file']) not in (folder / 'README.txt').read_text()
    with zipfile.ZipFile(result['zip']) as archive:
        assert archive.testzip() is None
        assert archive.getinfo(folder.name + '/private/ground.key').external_attr >> 16 & 0o777 == 0o600
        assert archive.getinfo(folder.name + '/').external_attr >> 16 & 0o777 == 0o700
    relocated = tmp_path / 'laptop folder $(touch NOT_RUN) with spaces'
    folder.rename(relocated)
    check = subprocess.run(['/usr/bin/shasum', '-a', '256', '-c', 'SHA256SUMS'],
                           cwd=relocated, capture_output=True, text=True)
    assert check.returncode == 0, check.stderr
    assert not (tmp_path / 'NOT_RUN').exists()
    (relocated / 'bin/laptop-link-arm64').write_text('corrupt')
    check = subprocess.run(['/usr/bin/shasum', '-a', '256', '-c', 'SHA256SUMS'],
                           cwd=relocated, capture_output=True)
    assert check.returncode != 0


@pytest.mark.parametrize('destination', ['folder', 'zip', 'symlink'])
def test_existing_destination_is_not_overwritten(inputs, tmp_path, destination):
    output = inputs['output']
    if destination == 'folder':
        output.mkdir()
        original = output / 'keep'
    elif destination == 'zip':
        original = output.with_name(output.name + '-PRIVATE.zip')
    else:
        original = tmp_path / 'original'
        output.symlink_to(original)
    original.write_text('keep')
    with pytest.raises(FileExistsError):
        kit.package(**inputs)
    assert original.read_text() == 'keep'


@pytest.mark.parametrize('kind', ['size', 'public', 'symlink'])
def test_rejects_invalid_pairing_keys_without_publishing(inputs, tmp_path, kind):
    key = inputs['key_file']
    if kind == 'size':
        key.write_bytes(b'short')
    elif kind == 'public':
        key.chmod(0o644)
    else:
        target = tmp_path / 'target'
        key.rename(target)
        key.symlink_to(target)
    with pytest.raises(ValueError):
        kit.package(**inputs)
    assert not inputs['output'].exists()
    assert not inputs['output'].with_name(inputs['output'].name + '-PRIVATE.zip').exists()


def test_compiler_failure_does_not_publish_private_material(inputs):
    def fail(*args):
        raise subprocess.CalledProcessError(1, ['synthetic compiler'])
    with pytest.raises(subprocess.CalledProcessError):
        kit.package(**dict(inputs, compiler=fail))
    assert not inputs['output'].exists()
    assert not list(inputs['output'].parent.glob('.ground-station-*'))


def test_concurrent_output_directory_is_never_replaced(inputs):
    original_compiler = inputs['compiler']

    def compile_and_reserve(*args):
        original_compiler(*args)
        if not inputs['output'].exists():
            inputs['output'].mkdir()
            (inputs['output'] / 'keep').write_text('other build')

    with pytest.raises(FileExistsError):
        kit.package(**dict(inputs, compiler=compile_and_reserve))
    assert (inputs['output'] / 'keep').read_text() == 'other build'
    assert not inputs['output'].with_name(inputs['output'].name + '-PRIVATE.zip').exists()


def write_tool(root, name, script):
    path = root / name
    path.write_text('#!/bin/bash\n' + script)
    path.chmod(0o700)
    return str(path)


def shell_fixture(tmp_path, *, occupied=False):
    folder = tmp_path / 'flight kit $(touch should-not-exist)'
    tools = tmp_path / 'fake system tools'
    tools.mkdir()
    folder.mkdir(mode=0o700)
    (folder / 'bin').mkdir()
    (folder / 'private').mkdir(mode=0o700)
    (folder / 'private/ground.key').write_bytes(bytes(range(32)))
    (folder / 'private/ground.key').chmod(0o600)
    fake_binary = '''#!/bin/bash
printf '%s\\n' "$$" > "$FAKE_STATE/child.pid"
printf '%s\\n' "$@" > "$FAKE_STATE/args"
trap 'exit 0' TERM INT
while :; do /bin/sleep 0.1; done
'''
    for arch in ('arm64', 'amd64'):
        binary = folder / 'bin' / ('laptop-link-' + arch)
        binary.write_text(fake_binary)
        binary.chmod(0o700)
    replacements = {
        'uname': write_tool(tools, 'uname', 'if [ "$1" = -s ]; then echo Darwin; else echo arm64; fi\n'),
        'networksetup': write_tool(tools, 'networksetup',
                                  "printf 'Hardware Port: Ethernet\\nDevice: en0\\n\\nHardware Port: Wi-Fi\\nDevice: en7\\n'\n"),
        'shasum': write_tool(tools, 'shasum', 'exit 0\n'),
        'stat': write_tool(tools, 'stat', "printf '32\\n'\n"),
        'lsof': write_tool(tools, 'lsof',
                           ('exit 0\n' if occupied else
                            'if [ "$1" = -a ] && [ -f "$FAKE_STATE/child.pid" ]; then exit 0; fi; exit 1\n')),
        'curl': write_tool(tools, 'curl',
                           'echo curl >> "$FAKE_STATE/events"; echo \'{"connected":false}\'\n'),
        'open': write_tool(tools, 'open', 'echo open >> "$FAKE_STATE/events"\n'),
    }
    command = folder / 'Start Ground Station.command'
    command.write_text(kit.launcher_script(replacements))
    command.chmod(0o700)
    state = tmp_path / 'state'
    state.mkdir()
    return folder, command, state, dict(os.environ, FAKE_STATE=str(state))


def wait_for(path, timeout=4):
    deadline = time.monotonic() + timeout
    while not path.exists():
        if time.monotonic() >= deadline:
            raise AssertionError('Timed out waiting for synthetic launcher')
        time.sleep(0.02)


def test_launcher_uses_detected_wifi_opens_only_after_http_and_stops_only_own_child(tmp_path):
    folder, command, state, env = shell_fixture(tmp_path)
    foreign = subprocess.Popen(['/bin/sleep', '30'])
    process = subprocess.Popen(['/bin/bash', str(command)], env=env,
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        wait_for(state / 'events')
        deadline = time.monotonic() + 4
        while 'open' not in (state / 'events').read_text():
            assert time.monotonic() < deadline
            time.sleep(0.02)
        args = (state / 'args').read_text().splitlines()
        assert args[args.index('--interface') + 1] == 'en7'
        assert args[args.index('--key-file') + 1] == str(folder / 'private/ground.key')
        assert args[args.index('--listen') + 1] == '127.0.0.1:8782'
        assert '--capture-dir' not in args
        assert not any(value in args for value in ('/api/resume', '/api/launch', '/api/manual'))
        assert (state / 'events').read_text().splitlines()[:2] == ['curl', 'open']
        duplicate = subprocess.run(['/bin/bash', str(command)], env=env, capture_output=True,
                                   text=True, timeout=3)
        assert duplicate.returncode != 0 and 'already running' in duplicate.stderr
        process.send_signal(signal.SIGTERM)
        process.communicate(timeout=7)
        child = int((state / 'child.pid').read_text())
        with pytest.raises(ProcessLookupError):
            os.kill(child, 0)
        assert foreign.poll() is None
        assert not (folder / '.runtime/station.lock').exists()
        assert not (tmp_path / 'should-not-exist').exists()
    finally:
        if process.poll() is None:
            process.kill()
            process.communicate(timeout=3)
        foreign.terminate()
        foreign.wait(timeout=3)


def test_launcher_refuses_foreign_listener_without_starting_or_opening(tmp_path):
    folder, command, state, env = shell_fixture(tmp_path, occupied=True)
    result = subprocess.run(['/bin/bash', str(command)], env=env, capture_output=True,
                            text=True, timeout=3)
    assert result.returncode != 0 and 'another service' in result.stderr
    assert not (state / 'child.pid').exists()
    assert not (state / 'events').exists()
    assert not (folder / '.runtime/station.lock').exists()


def test_generated_commands_have_valid_shell_syntax():
    for script in (kit.launcher_script(), kit.VERIFY_SCRIPT):
        result = subprocess.run(['/bin/bash', '-n'], input=script, text=True, capture_output=True)
        assert result.returncode == 0, result.stderr


def test_build_invokes_go_with_exact_cross_compilation_flags(monkeypatch, tmp_path):
    calls = []
    monkeypatch.setattr(kit.subprocess, 'run', lambda *args, **kwargs: calls.append((args, kwargs)))
    kit.build_binary(tmp_path, tmp_path / 'binary', 'amd64', '/fake/go')
    args, options = calls[0]
    assert args[0] == ['/fake/go', 'build', '-trimpath', '-ldflags=-s -w', '-o',
                       str(tmp_path / 'binary'), './cmd/laptop-link']
    assert options['env']['GOOS'] == 'darwin'
    assert options['env']['GOARCH'] == 'amd64'
    assert options['env']['CGO_ENABLED'] == '0'
    assert options['cwd'] == tmp_path / 'network'
