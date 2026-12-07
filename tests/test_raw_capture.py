"""Offline raw transport validation with synthetic frames only."""
import hashlib
import io
import json
import tarfile

import numpy as np
import pytest

from dtr.flight_lab import CaptureBuffer
from dtr.raw_capture import load_capture, process_capture, spool_capture
from tests.test_flight_lab import captured_row, valid_metadata


def take(tmp_path):
    capture = CaptureBuffer(duration_s=.2)
    capture.start(dict(valid_metadata(), source='replay'), 10.)
    for stamp in (10., 10.1):
        capture.append(np.zeros((24, 32, 3), np.uint8), captured_row(stamp), stamp)
    capture.finish(now=10.2)
    result = spool_capture(capture, tmp_path, dict(source='replay'))
    return tmp_path / result['id'] / 'capture.tar', result


def rewrite(path, mutate):
    with tarfile.open(path, 'r:') as archive:
        entries = [(m.name, archive.extractfile(m).read()) for m in archive]
    manifest = json.loads(entries[0][1])
    mutate(manifest)
    entries[0] = ('manifest.json', json.dumps(manifest).encode())
    with tarfile.open(path, 'w') as archive:
        for name, data in entries:
            member = tarfile.TarInfo(name)
            member.size = len(data)
            archive.addfile(member, io.BytesIO(data))


def test_round_trip_and_laptop_export(tmp_path):
    archive, result = take(tmp_path / 'pi')
    original = archive.read_bytes()
    assert result['sha256'] == hashlib.sha256(original).hexdigest()
    capture, identities, _ = load_capture(archive)
    assert identities['source'] == 'replay'
    assert capture.frames[1][1]['frame_time'] == 10.1
    summary = process_capture(archive, tmp_path / 'laptop')
    assert summary['export_complete'] and summary['complete']
    assert (tmp_path / 'laptop' / result['id'] / 'raw-manifest.json').exists()
    assert archive.read_bytes() == original


@pytest.mark.parametrize('mutate', [
    lambda m: m['frames'][0].update(path='../escape'),
    lambda m: m['frames'][0].update(sha256='0' * 64),
    lambda m: m['frames'][0].update(shape=[999999, 32, 3]),
    lambda m: m['frames'][1]['row'].update(frame_time=9.),
    lambda m: m['metadata'].update(source='camera'),
    lambda m: m.update(finished_at=10.1),
])
def test_reject_corruption_before_export(tmp_path, mutate):
    archive, _ = take(tmp_path / 'pi')
    rewrite(archive, mutate)
    with pytest.raises(ValueError):
        process_capture(archive, tmp_path / 'laptop')
    assert not (tmp_path / 'laptop').exists()


def test_reject_link(tmp_path):
    archive, _ = take(tmp_path)
    with tarfile.open(archive, 'a') as stream:
        member = tarfile.TarInfo('bad')
        member.type = tarfile.SYMTYPE
        member.linkname = '/etc/passwd'
        stream.addfile(member)
    with pytest.raises(ValueError):
        load_capture(archive)


def test_diagnostic_capture_is_explicitly_unmeasured_development():
    from dtr.flight_lab import validate_capture
    data = validate_capture(dict(diagnostic=True, target_label='green_balloon'), 'balloon', 'orange')
    assert data['distance_m'] is None and data['distance_source'] == 'not measured'
    assert data['expected_count'] is None and data['training_use'] is False
    with pytest.raises(ValueError):
        validate_capture(dict(diagnostic=True, target_label='green_balloon',
                              data_purpose='training', session_group='a'), 'balloon', 'orange')


def test_laptop_publication_is_retryable_and_bundle_contains_provenance(tmp_path):
    import zipfile
    archive, result = take(tmp_path / 'pi')
    output = tmp_path / 'laptop'
    first = process_capture(archive, output)
    assert process_capture(archive, output) == first
    with zipfile.ZipFile(output / result['id'] / 'download.zip') as bundle:
        assert {'review.html', 'raw-manifest.json', 'raw-provenance.json'} <= set(bundle.namelist())
