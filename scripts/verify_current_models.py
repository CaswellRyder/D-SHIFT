"""Check frozen model release artifacts in the evolving source tree. No network.

Verifies `models/v1.0.0/manifest.json` plus any newer `models/v*/manifest.json`
releases present in the checkout (such as `models/v1.1.0`). Use
`verify_release.py` from the `v1.0.0` tag for strict historical source checks.
"""

import argparse
import json
from pathlib import Path

if __package__:
    from .verify_release import check_file, smoke as smoke_v1
else:
    from verify_release import check_file, smoke as smoke_v1


def _manifest_paths(root):
    models_dir = root / "models"
    v1 = models_dir / "v1.0.0" / "manifest.json"
    paths = [v1]
    if models_dir.is_dir():
        for candidate in sorted(models_dir.glob("v*/manifest.json")):
            if candidate != v1:
                paths.append(candidate)
    return paths


def verify(root):
    root = Path(root)
    manifests = _manifest_paths(root)
    total_files = 0
    versions = []
    for manifest_path in manifests:
        manifest = json.loads(manifest_path.read_text())
        if manifest["deployment_approved"] is not False:
            raise ValueError("This snapshot must remain unapproved for deployment")
        files = manifest["files"]
        if not isinstance(files, dict) or not files:
            raise ValueError("Model artifact manifest must contain files")
        for name, info in files.items():
            check_file(root, name, info)
        total_files += len(files)
        versions.append(manifest_path.parent.name)
    return {
        "versions_verified": versions,
        "files_verified": total_files,
        "source_files_verified": 0,
        "source_identity_verified": False,
        "assets_verified": 0,
        "deployment_approved": False,
        "scope": "Committed model artifact bytes only; no frozen source identity or flight approval",
    }


def smoke(root):
    import keras
    import numpy as np
    from dtr.runtime import Predictor, softmax

    results = smoke_v1(root)
    v11 = Path(root) / "models/v1.1.0"
    if not (v11 / "manifest.json").exists():
        return results

    image = np.random.default_rng(42).integers(0, 256, (64, 64, 3), dtype=np.uint8)
    for task, formats in (("goal", ("float", "int8")), ("balloon", ("float", "int8"))):
        directory = v11 / task
        model = keras.models.load_model(directory / "student.keras", compile=False)
        reference = softmax(np.asarray(model(image[None].astype(np.float32), training=False))[0])
        for encoding in formats:
            predictor = Predictor(directory / f"student.{encoding}.tflite", allow_unvalidated=True)
            result = predictor.predict(image)
            scores = np.asarray(result["scores"])
            if not np.isfinite(scores).all() or not np.isclose(scores.sum(), 1):
                raise ValueError("Invalid inference scores")
            delta = float(np.max(np.abs(scores - reference)))
            if encoding == "float" and delta > 0.001:
                raise ValueError("FP32 export differs from selected Keras checkpoint")
            if result["deployment_approved"]:
                raise ValueError("Unexpected deployment approval")
            results[f"v1.1.0-{task}-{encoding}"] = {
                "parameters": model.count_params(),
                "max_score_delta_vs_keras": delta,
            }
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--smoke", action="store_true",
                        help="Also run generated inference probes with local ML dependencies")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    result = verify(root)
    if args.smoke:
        result["generated_probe_checks"] = smoke(root)
        result["scope"] += "; generated model probes are not recognition accuracy or Pi timing"
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
