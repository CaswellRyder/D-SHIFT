"""Offline numerical parity check for the arm64 TFLite C runtime build.

Read-only over an artifact directory such as output/tflite-arm64-20261201/:

  a) SHA-256 of the built arm64 library, the ARMv6 reference library, both models, the
     wrapper and the primary corpus against every receipt that names them
     (runtime-build.json, inputs/runtime-build.json, validation.json);
  b) the primary 144-input corpus: exact per-model tensor contracts in validation.json,
     then max abs error, finiteness and argmax changes recomputed from the saved
     reference/candidate logits in work/{reference,candidate}.json and cross-checked
     against the recorded summary (the recorded summary alone is gated, and labelled so,
     only when no logits were saved);
  c) the independent 70-input review corpus: review/armv6/*.npy (reference) against
     review/arm64/*.npy (candidate), element by element, under the same contracts;
  d) an inventory of every file saved in work/, with the receipted ones checked.

Tensor contracts: balloon float32 [1,64,64,3] -> [1,3]; goal float32 [1,64,64,3] -> [1,7].

Nothing is run, trained or calibrated; no image data is read. Exit 0 when every check
passes at --max-abs-diff, 1 when any check fails, 2 on unusable input.

    python scripts/tflite_rebuild/verify_parity.py \\
        --artifact-dir output/tflite-arm64-20261201 --max-abs-diff 1e-5
"""

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

MODELS = ("balloon", "goal")
MODEL_CLASSES = {"balloon": 3, "goal": 7}
INPUT_SHAPE = [1, 64, 64, 3]
TENSOR_DTYPE = "float32"
PRIMARY_THREADS = ("1", "4")
PRIMARY_INPUTS = 144
CORPUS_SHAPE = (PRIMARY_INPUTS, 64, 64, 3)
CORPUS_DTYPE = "uint8"
REVIEW_INPUTS = 70
DEFAULT_MAX_ABS_DIFF = 1e-5
# Relative tolerance when cross-checking recomputed primary metrics against validation.json.
RECORDED_REL_TOL = 1e-9


class ArtifactError(Exception):
    """The artifact directory is missing a file or receipt this check needs."""


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def load_json(path):
    try:
        return json.loads(Path(path).read_text())
    except FileNotFoundError:
        raise ArtifactError(f"missing receipt {path}") from None
    except ValueError as error:
        raise ArtifactError(f"unreadable receipt {path}: {error}") from None


def _load_optional_json(path):
    return load_json(path) if Path(path).is_file() else None


def _dig(data, *keys):
    for key in keys:
        if not isinstance(data, dict) or key not in data:
            return None
        data = data[key]
    return data


def expected_tensor_contract(model):
    return dict(input_shape=INPUT_SHAPE, output_shape=[1, MODEL_CLASSES[model]],
                input_dtype=TENSOR_DTYPE, output_dtype=TENSOR_DTYPE)


def tensor_contract_problems(record, model, where):
    """Problems with one run's recorded tensor metadata against the model's exact contract."""
    if not isinstance(record, dict):
        return [f"{where}: missing tensor metadata"]
    problems = []
    for key, want in expected_tensor_contract(model).items():
        got = record.get(key)
        exact = (got == want and (not isinstance(got, list)
                                  or all(type(v) is int for v in got)))
        if not exact:
            problems.append(f"{where}.{key} is {got!r}, expected {want!r}")
    return problems


def expected_hashes(runtime_build, validation, inputs_build=None):
    """{relative path: [(receipt field, expected sha256), ...]} for every receipted artifact."""
    return {
        "libtensorflowlite_c.so": [
            ("runtime-build.json:files.libtensorflowlite_c.so",
             _dig(runtime_build, "files", "libtensorflowlite_c.so")),
            ("validation.json:candidate_container.library_sha256",
             _dig(validation, "candidate_container", "library_sha256")),
        ],
        "inputs/libtensorflowlite_c.armv6.so": [
            ("inputs/runtime-build.json:files.build-armv6/libtensorflowlite_c.so",
             _dig(inputs_build, "files", "build-armv6/libtensorflowlite_c.so")),
            ("validation.json:reference_container.library_sha256",
             _dig(validation, "reference_container", "library_sha256")),
        ],
        "inputs/balloon.tflite": [
            ("validation.json:models.balloon.sha256", _dig(validation, "models", "balloon", "sha256")),
        ],
        "inputs/goal.tflite": [
            ("validation.json:models.goal.sha256", _dig(validation, "models", "goal", "sha256")),
        ],
        "inputs/native_tflite.py": [
            ("validation.json:candidate_container.wrapper.sha256",
             _dig(validation, "candidate_container", "wrapper", "sha256")),
            ("validation.json:reference_container.wrapper.sha256",
             _dig(validation, "reference_container", "wrapper", "sha256")),
        ],
        "work/corpus.npy": [
            ("validation.json:corpus.sha256", _dig(validation, "corpus", "sha256")),
            ("validation.json:candidate_container.corpus_sha256",
             _dig(validation, "candidate_container", "corpus_sha256")),
            ("validation.json:reference_container.corpus_sha256",
             _dig(validation, "reference_container", "corpus_sha256")),
        ],
    }


def check_hashes(artifact_dir, runtime_build, validation, inputs_build=None):
    results = []
    for relative, receipts in expected_hashes(runtime_build, validation, inputs_build).items():
        path = Path(artifact_dir) / relative
        actual = sha256_file(path) if path.is_file() else None
        for field, expected in receipts:
            results.append(dict(file=relative, receipt=field, expected=expected, actual=actual,
                                passed=bool(actual and expected and actual == expected)))
    return results


def compare_outputs(reference, candidate, max_abs_diff, expected_rows=None, expected_classes=None):
    """Element-wise comparison of two (N, C) float32 logit arrays."""
    reference, candidate = np.asarray(reference), np.asarray(candidate)
    result = dict(reference_shape=list(reference.shape), candidate_shape=list(candidate.shape),
                  reference_dtype=str(reference.dtype), candidate_dtype=str(candidate.dtype),
                  problems=[])
    problems = result["problems"]
    malformed = reference.ndim != 2 or reference.shape != candidate.shape
    if malformed:
        problems.append("shapes differ or are not (N, C)")
    else:
        if expected_rows is not None and reference.shape[0] != expected_rows:
            problems.append(f"expected {expected_rows} inputs, found {reference.shape[0]}")
        if expected_classes is not None and reference.shape[1] != expected_classes:
            problems.append(f"expected {expected_classes} classes, found {reference.shape[1]}")
            malformed = True  # An incomplete logit row cannot be compared meaningfully.
    if reference.dtype != np.float32 or candidate.dtype != np.float32:
        problems.append("dtype is not float32")
    if malformed:
        result["passed"] = False
        return result
    finite = bool(np.isfinite(reference).all() and np.isfinite(candidate).all())
    result["all_finite"] = finite
    if not finite:
        problems.append("non-finite logits")
        result["passed"] = False
        return result
    diff = np.abs(reference.astype(np.float64) - candidate.astype(np.float64))
    worst_input, worst_class = (int(v) for v in np.unravel_index(int(diff.argmax()), diff.shape))
    per_input = diff.max(axis=1)
    over = np.flatnonzero(per_input > max_abs_diff)
    changed = np.flatnonzero(reference.argmax(axis=1) != candidate.argmax(axis=1))
    result.update(
        max_abs_diff=float(diff.max()), mean_abs_diff=float(diff.mean()),
        worst_input=worst_input, worst_class=worst_class,
        exceeding=[dict(input=int(i), class_index=int(diff[i].argmax()), max_abs_diff=float(per_input[i]))
                   for i in over],
        argmax_changes=[dict(input=int(i), reference=int(reference[i].argmax()),
                             candidate=int(candidate[i].argmax())) for i in changed])
    if len(over):
        problems.append(f"{len(over)} input(s) exceed {max_abs_diff:.6g}")
    if len(changed):
        problems.append(f"{len(changed)} argmax change(s)")
    result["passed"] = not problems
    return result


def saved_logits(values, where, expected_shape):
    """(float32 array or None, problems) for logits saved as JSON lists of float32 values."""
    try:
        array = np.asarray(values, dtype=np.float64)
    except (TypeError, ValueError):
        return None, [f"{where}: logits are missing or ragged"]
    if list(array.shape) != list(expected_shape):
        return None, [f"{where}: logits are {list(array.shape)}, expected {list(expected_shape)}"]
    narrowed = array.astype(np.float32)
    if not np.array_equal(narrowed.astype(np.float64), array, equal_nan=True):
        return None, [f"{where}: logits are not float32 values"]
    return narrowed, []


def _without(record, *keys):
    return {k: v for k, v in record.items() if k not in keys} if isinstance(record, dict) else record


def _close(recomputed, recorded):
    return (isinstance(recorded, (int, float)) and not isinstance(recorded, bool)
            and math.isclose(recomputed, recorded, rel_tol=RECORDED_REL_TOL, abs_tol=1e-12))


def check_primary(validation, max_abs_diff, saved=None):
    """Gate the 144-input primary corpus per model and thread count.

    `saved` is {"reference": work/reference.json, "candidate": work/candidate.json} when the
    per-input logits exist; the metrics are then recomputed and the recorded ones must agree.
    """
    results = []
    recompute = bool(saved) and all(saved.get(k) is not None for k in ("reference", "candidate"))
    for model in MODELS:
        entry = _dig(validation, "models", model) or {}
        classes = MODEL_CLASSES[model]
        base = []
        if entry.get("inputs") != PRIMARY_INPUTS:
            base.append(f"recorded {entry.get('inputs')} inputs, expected {PRIMARY_INPUTS}")
        base += tensor_contract_problems(entry.get("reference"), model,
                                         f"validation.json:models.{model}.reference")
        reference = None
        if recompute:
            saved_ref = _dig(saved["reference"], "models", model) or {}
            ref_run = _dig(saved_ref, "runs", "1")
            where = f"work/reference.json:models.{model}.runs.1"
            if saved_ref.get("sha256") != entry.get("sha256"):
                base.append(f"work/reference.json:models.{model}.sha256 differs from validation.json")
            base += tensor_contract_problems(ref_run, model, where)
            if _without(ref_run, "logits") != entry.get("reference"):
                base.append(f"{where} metadata differs from validation.json:models.{model}.reference")
            reference, problems = saved_logits(_dig(ref_run, "logits"), where, (PRIMARY_INPUTS, classes))
            base += problems
        for threads in PRIMARY_THREADS:
            recorded_run = _dig(entry, "candidate", threads)
            parity = _dig(recorded_run, "parity") or {}
            diff, flips = parity.get("max_absolute_logit_diff"), parity.get("argmax_flips")
            problems = list(base)
            problems += tensor_contract_problems(recorded_run, model,
                                                 f"validation.json:models.{model}.candidate.{threads}")
            row = dict(model=model, threads=int(threads), inputs=entry.get("inputs"),
                       source="recomputed" if recompute else "recorded",
                       recorded_max_abs_diff=diff, recorded_argmax_flips=flips)
            if recompute:
                saved_cand = _dig(saved["candidate"], "models", model) or {}
                cand_run = _dig(saved_cand, "runs", threads)
                where = f"work/candidate.json:models.{model}.runs.{threads}"
                if saved_cand.get("sha256") != entry.get("sha256"):
                    problems.append(f"work/candidate.json:models.{model}.sha256 differs from validation.json")
                problems += tensor_contract_problems(cand_run, model, where)
                if _without(cand_run, "logits") != _without(recorded_run, "parity"):
                    problems.append(f"{where} metadata differs from validation.json")
                candidate, logit_problems = saved_logits(_dig(cand_run, "logits"), where,
                                                         (PRIMARY_INPUTS, classes))
                problems += logit_problems
                if reference is not None and candidate is not None:
                    compared = compare_outputs(reference, candidate, max_abs_diff,
                                               PRIMARY_INPUTS, classes)
                    problems += compared["problems"]
                    row.update(all_finite=compared.get("all_finite"),
                               max_abs_diff=compared.get("max_abs_diff"),
                               mean_abs_diff=compared.get("mean_abs_diff"),
                               argmax_flips=(len(compared["argmax_changes"])
                                             if "argmax_changes" in compared else None),
                               exceeding=compared.get("exceeding", []),
                               argmax_changes=compared.get("argmax_changes", []))
                    if "max_abs_diff" in compared:
                        if not _close(compared["max_abs_diff"], diff):
                            problems.append(f"recorded max abs diff {diff!r} != recomputed "
                                            f"{compared['max_abs_diff']:.6g}")
                        if not _close(compared["mean_abs_diff"], parity.get("mean_absolute_logit_diff")):
                            problems.append("recorded mean abs diff != recomputed")
                        if flips != row["argmax_flips"]:
                            problems.append(f"recorded argmax flips {flips!r} != recomputed "
                                            f"{row['argmax_flips']}")
                elif reference is None and candidate is not None:
                    problems.append("no usable reference logits to compare against")
            else:
                row.update(max_abs_diff=diff, argmax_flips=flips)
                if not isinstance(diff, (int, float)) or not math.isfinite(diff):
                    problems.append("missing max_absolute_logit_diff")
                elif diff > max_abs_diff:
                    problems.append(f"max abs diff {diff:.6g} > {max_abs_diff:.6g}")
                if flips != 0:
                    problems.append(f"argmax flips {flips}")
            row.update(problems=problems, passed=not problems)
            results.append(row)
    return results


def _load_array(path):
    if not Path(path).is_file():
        raise ArtifactError(f"missing review array {path}")
    return np.load(path, allow_pickle=False)


def check_review(artifact_dir, max_abs_diff):
    review = Path(artifact_dir) / "review"
    results = {}
    for model in MODELS:
        reference = _load_array(review / "armv6" / f"{model}.npy")
        candidate = _load_array(review / "arm64" / f"{model}.npy")
        results[model] = compare_outputs(reference, candidate, max_abs_diff, REVIEW_INPUTS,
                                         MODEL_CLASSES[model])
    return results


def check_work(artifact_dir, validation, saved):
    """Inventory every file saved in work/ and check the receipted ones."""
    work = Path(artifact_dir) / "work"
    files = sorted(p for p in work.rglob("*") if p.is_file()) if work.is_dir() else []
    inventory = []
    for path in files:
        relative = str(path.relative_to(artifact_dir))
        entry = dict(file=relative, bytes=path.stat().st_size, sha256=sha256_file(path),
                     checked=False, problems=[])
        problems = entry["problems"]
        if path.name == "corpus.npy":
            entry["checked"] = True
            try:
                corpus = np.load(path, allow_pickle=False, mmap_mode="r")
                if corpus.shape != CORPUS_SHAPE or str(corpus.dtype) != CORPUS_DTYPE:
                    problems.append(f"corpus is {list(corpus.shape)} {corpus.dtype}, expected "
                                    f"{list(CORPUS_SHAPE)} {CORPUS_DTYPE}")
            except (OSError, ValueError) as error:
                problems.append(f"unreadable corpus: {error}")
        elif path.name == "corpus.json":
            entry["checked"] = True
            if _load_optional_json(path) != validation.get("corpus"):
                problems.append("differs from validation.json:corpus")
        elif path.name in ("reference.json", "candidate.json"):
            entry["checked"] = True
            kind = path.stem
            container = _without(saved.get(kind), "models")
            if container != validation.get(f"{kind}_container"):
                problems.append(f"container record differs from validation.json:{kind}_container")
        entry["passed"] = not problems
        inventory.append(entry)
    present = {e["file"] for e in inventory}
    missing = [dict(file=f"work/{name}", bytes=None, sha256=None, checked=True,
                    problems=["missing"], passed=False)
               for name in ("corpus.npy",) if f"work/{name}" not in present]
    halves = [name for name in ("reference.json", "candidate.json") if f"work/{name}" in present]
    if len(halves) == 1:
        other = "candidate.json" if halves[0] == "reference.json" else "reference.json"
        missing.append(dict(file=f"work/{other}", bytes=None, sha256=None, checked=True,
                            problems=[f"missing while work/{halves[0]} exists"], passed=False))
    return inventory + missing


def verify(artifact_dir, max_abs_diff=DEFAULT_MAX_ABS_DIFF):
    if not isinstance(max_abs_diff, (int, float)) or not math.isfinite(max_abs_diff) or max_abs_diff <= 0:
        raise ValueError("max_abs_diff must be a positive finite number")
    artifact_dir = Path(artifact_dir)
    if not artifact_dir.is_dir():
        raise ArtifactError(f"artifact directory not found: {artifact_dir}")
    runtime_build = load_json(artifact_dir / "runtime-build.json")
    validation = load_json(artifact_dir / "validation.json")
    inputs_build = _load_optional_json(artifact_dir / "inputs" / "runtime-build.json")
    saved = {kind: _load_optional_json(artifact_dir / "work" / f"{kind}.json")
             for kind in ("reference", "candidate")}
    hashes = check_hashes(artifact_dir, runtime_build, validation, inputs_build)
    primary = check_primary(validation, max_abs_diff, saved)
    review = check_review(artifact_dir, max_abs_diff)
    work = check_work(artifact_dir, validation, saved)
    passed = (all(h["passed"] for h in hashes) and all(p["passed"] for p in primary)
              and all(r["passed"] for r in review.values()) and all(w["passed"] for w in work))
    return dict(artifact_dir=str(artifact_dir), max_abs_diff_limit=max_abs_diff,
                recorded_acceptance_passed=validation.get("acceptance_passed"),
                recorded_limit=validation.get("parity_max_absolute_logit_diff_limit"),
                hashes=hashes, primary=primary, review=review, work=work, passed=passed)


def format_report(report):
    mark = lambda ok: "PASS" if ok else "FAIL"  # noqa: E731
    lines = [f"artifact: {report['artifact_dir']}  limit: {report['max_abs_diff_limit']:.6g}"]
    lines.append("[a] artifact hashes")
    for h in report["hashes"]:
        lines.append(f"  {mark(h['passed'])} {h['file']} vs {h['receipt']}")
    sources = sorted({p["source"] for p in report["primary"]})
    label = ("recomputed from work/*.json logits" if sources == ["recomputed"]
             else "recorded summary only; no saved logits")
    lines.append(f"[b] primary {PRIMARY_INPUTS}-input corpus ({label})")
    for p in report["primary"]:
        if p["problems"]:
            detail = "; ".join(p["problems"])
        else:
            detail = f"max abs diff {p['max_abs_diff']:.6g}, 0 argmax flips"
            if p["source"] == "recomputed":
                detail += ", matches validation.json"
        lines.append(f"  {mark(p['passed'])} {p['model']} {p['threads']}-thread: {detail}")
    lines.append(f"[c] independent {REVIEW_INPUTS}-input review corpus (armv6 vs arm64)")
    for model, r in report["review"].items():
        if "max_abs_diff" not in r:
            lines.append(f"  FAIL {model} {tuple(r['candidate_shape'])} {r['candidate_dtype']}: "
                         f"{'; '.join(r['problems'])}")
            continue
        lines.append(f"  {mark(r['passed'])} {model} {tuple(r['candidate_shape'])} {r['candidate_dtype']}: "
                     f"max abs diff {r['max_abs_diff']:.6g} at input {r['worst_input']} "
                     f"class {r['worst_class']}; argmax changes {len(r['argmax_changes'])}")
        for e in r["exceeding"]:
            lines.append(f"       exceeds: input {e['input']} class {e['class_index']} "
                         f"diff {e['max_abs_diff']:.6g}")
        for c in r["argmax_changes"]:
            lines.append(f"       argmax change: input {c['input']} {c['reference']} -> {c['candidate']}")
    lines.append("[d] work/ inventory")
    for w in report["work"]:
        digest = w["sha256"][:16] + "..." if w["sha256"] else "-"
        state = "; ".join(w["problems"]) or ("checked" if w["checked"] else "listed")
        lines.append(f"  {mark(w['passed'])} {w['file']} {digest} {state}")
    lines.append(f"RESULT: {mark(report['passed'])}")
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--artifact-dir", default="output/tflite-arm64-20261201")
    parser.add_argument("--max-abs-diff", type=float, default=DEFAULT_MAX_ABS_DIFF)
    parser.add_argument("--report-json", help="Write the full report here (outside the artifact dir)")
    args = parser.parse_args(argv)
    if not math.isfinite(args.max_abs_diff) or args.max_abs_diff <= 0:
        parser.error("--max-abs-diff must be a positive finite number")
    artifact_dir = Path(args.artifact_dir).resolve()
    if args.report_json:
        target = Path(args.report_json).resolve()
        if target == artifact_dir or artifact_dir in target.parents:
            parser.error("--report-json must not be inside the artifact directory (it is read-only)")
    try:
        report = verify(artifact_dir, args.max_abs_diff)
    except ArtifactError as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    print(format_report(report))
    if args.report_json:
        Path(args.report_json).write_text(json.dumps(report, indent=2) + "\n")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
