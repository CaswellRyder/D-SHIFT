import hashlib
import json

import pytest

from scripts.verify_current_models import verify


@pytest.fixture
def model_tree(tmp_path):
    model = tmp_path / "models/v1.0.0/student.tflite"
    model.parent.mkdir(parents=True)
    model.write_bytes(b"generated model fixture")
    manifest = {
        "deployment_approved": False,
        "files": {
            str(model.relative_to(tmp_path)): {
                "bytes": model.stat().st_size,
                "sha256": hashlib.sha256(model.read_bytes()).hexdigest(),
            },
        },
        "source_file_sha256": {"source.py": hashlib.sha256(b"v1 source").hexdigest()},
    }
    (tmp_path / "source.py").write_bytes(b"v1 source")
    (model.parent / "manifest.json").write_text(json.dumps(manifest))
    return tmp_path, model, manifest


def write_manifest(root, manifest):
    (root / "models/v1.0.0/manifest.json").write_text(json.dumps(manifest))


def test_valid_artifacts_do_not_certify_source_identity(model_tree):
    root, _, _ = model_tree
    result = verify(root)
    assert result["files_verified"] == 1
    assert result["deployment_approved"] is False
    assert result["source_identity_verified"] is False
    assert result["source_files_verified"] == result["assets_verified"] == 0
    assert "no frozen source identity" in result["scope"]


def test_source_drift_does_not_change_model_only_verification(model_tree):
    root, _, _ = model_tree
    before = verify(root)
    (root / "source.py").write_bytes(b"evolved development source")
    assert verify(root) == before
    (root / "source.py").unlink()
    assert verify(root) == before


@pytest.mark.parametrize("change", ["same_size_corruption", "size_change", "missing"])
def test_rejects_corrupt_or_missing_artifact(model_tree, change):
    root, model, _ = model_tree
    if change == "same_size_corruption":
        model.write_bytes(b"x" * model.stat().st_size)
    elif change == "size_change":
        model.write_bytes(b"truncated")
    else:
        model.unlink()
    with pytest.raises((ValueError, FileNotFoundError)):
        verify(root)


@pytest.mark.parametrize("kind", ["relative", "absolute", "symlink"])
def test_rejects_artifact_paths_escaping_repository(model_tree, kind):
    root, model, manifest = model_tree
    info = next(iter(manifest["files"].values()))
    if kind == "relative":
        name = "../outside.tflite"
    elif kind == "absolute":
        name = str(model)
    else:
        link = root / "linked-model"
        link.symlink_to(root.parent / "outside.tflite")
        name = link.name
    manifest["files"] = {name: info}
    write_manifest(root, manifest)
    with pytest.raises(ValueError, match="escapes root"):
        verify(root)


@pytest.mark.parametrize("approval", [True, "false", 0, None])
def test_requires_explicit_unapproved_deployment_status(model_tree, approval):
    root, _, manifest = model_tree
    manifest["deployment_approved"] = approval
    write_manifest(root, manifest)
    with pytest.raises(ValueError, match="unapproved for deployment"):
        verify(root)


@pytest.mark.parametrize("files", [{}, [], None])
def test_empty_or_invalid_artifact_list_cannot_pass(model_tree, files):
    root, _, manifest = model_tree
    manifest["files"] = files
    write_manifest(root, manifest)
    with pytest.raises(ValueError, match="must contain files"):
        verify(root)


def test_verifies_additional_version_manifests_and_detects_corruption(model_tree):
    root, _, _ = model_tree
    v11_model = root / "models/v1.1.0/balloon/student.float.tflite"
    v11_model.parent.mkdir(parents=True)
    v11_model.write_bytes(b"v1.1.0 balloon fixture")
    v11_manifest = {
        "version": "1.1.0",
        "deployment_approved": False,
        "files": {
            str(v11_model.relative_to(root)): {
                "bytes": v11_model.stat().st_size,
                "sha256": hashlib.sha256(v11_model.read_bytes()).hexdigest(),
            },
        },
    }
    (root / "models/v1.1.0/manifest.json").write_text(json.dumps(v11_manifest))
    result = verify(root)
    assert result["versions_verified"] == ["v1.0.0", "v1.1.0"]
    assert result["files_verified"] == 2
    v11_model.write_bytes(b"corrupted v1.1.0 bytes")
    with pytest.raises(ValueError, match="Checksum/size mismatch"):
        verify(root)
