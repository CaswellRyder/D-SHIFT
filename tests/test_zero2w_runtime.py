"""Pi Zero 2 W (arm64) runtime/process settings and the offline parity verifier."""

import hashlib
import importlib.util
import json
import pickle
import platform
import sys
import types
from pathlib import Path

import numpy as np
import pytest

from dtr import native_tflite, runtime
from dtr.search_worker import ModelSearch

ROOT = Path(__file__).resolve().parents[1]
ARTIFACT_DIR = ROOT / "output/tflite-arm64-20261201"


def _load_verify_parity():
    spec = importlib.util.spec_from_file_location(
        "verify_parity", ROOT / "scripts/tflite_rebuild/verify_parity.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


verify_parity = _load_verify_parity()


# ----------------------------------------------------------------------------- native_tflite

class FakeFn:
    def __init__(self, impl):
        self.impl, self.restype, self.argtypes = impl, None, None

    def __call__(self, *args):
        return self.impl(*args)


class FakeLib:
    """Just enough of the TFLite C API for Interpreter.__init__/close."""

    def __init__(self, path):
        self.path, self.threads = path, None
        impls = {
            "TfLiteVersion": lambda: b"2.20.0",
            "TfLiteModelCreateFromFile": lambda _p: 11,
            "TfLiteInterpreterOptionsCreate": lambda: 22,
            "TfLiteInterpreterCreate": lambda _m, _o: 33,
            "TfLiteInterpreterOptionsSetNumThreads": self._set_threads,
        }
        self._impls = impls

    def _set_threads(self, _options, count):
        self.threads = count

    def __getattr__(self, name):
        if name.startswith("TfLite"):
            fn = FakeFn(self._impls.get(name, lambda *a: None))
            object.__setattr__(self, name, fn)
            return fn
        raise AttributeError(name)


@pytest.fixture
def fake_cdll(monkeypatch):
    loaded = []

    def cdll(path):
        lib = FakeLib(path)
        loaded.append(lib)
        return lib

    monkeypatch.setattr(native_tflite.ct, "CDLL", cdll)
    return loaded


@pytest.mark.parametrize("machine, expected", [
    ("aarch64", "/usr/lib/aarch64-linux-gnu/libtensorflow-lite.so.2.20.0"),
    ("armv6l", "/usr/lib/arm-linux-gnueabihf/libtensorflow-lite.so.2.20.0"),
    ("armv7l", "/usr/lib/arm-linux-gnueabihf/libtensorflow-lite.so.2.20.0"),
])
def test_native_fallback_library_is_architecture_aware(monkeypatch, fake_cdll, machine, expected):
    monkeypatch.delenv("DTR_TFLITE_LIBRARY", raising=False)
    monkeypatch.setattr(native_tflite, "find_library", lambda _name: None)
    monkeypatch.setattr(native_tflite.platform, "machine", lambda: machine)
    interp = native_tflite.Interpreter("model.tflite", num_threads=2)
    assert interp.library_path == expected
    assert fake_cdll[-1].path == expected
    assert interp.num_threads == 2 and fake_cdll[-1].threads == 2
    assert interp.version == "2.20.0"


def test_native_explicit_library_and_ldconfig_win_over_fallback(monkeypatch, fake_cdll, tmp_path):
    monkeypatch.setattr(native_tflite.platform, "machine", lambda: "aarch64")
    monkeypatch.setattr(native_tflite, "find_library", lambda _name: "libtensorflow-lite.so.2")
    monkeypatch.delenv("DTR_TFLITE_LIBRARY", raising=False)
    assert native_tflite.Interpreter("m.tflite").library_path == "libtensorflow-lite.so.2"
    explicit = tmp_path / "libtensorflowlite_c.so"
    monkeypatch.setenv("DTR_TFLITE_LIBRARY", str(explicit))
    interp = native_tflite.Interpreter("m.tflite")
    assert interp.library_path == str(explicit) and interp.num_threads == 1


@pytest.mark.parametrize("bad", [0, 9, -1, True, False, 1.0, "2", None])
def test_native_rejects_invalid_thread_counts_before_loading(fake_cdll, bad):
    with pytest.raises(ValueError):
        native_tflite.Interpreter("m.tflite", num_threads=bad)
    assert fake_cdll == []


@pytest.mark.parametrize("good", [1, 4, 8])
def test_native_accepts_thread_range(fake_cdll, good):
    assert native_tflite.Interpreter("m.tflite", num_threads=good).num_threads == good


# ----------------------------------------------------------------------------- runtime

def test_resolve_tflite_threads_explicit_and_env(monkeypatch):
    monkeypatch.delenv("DTR_TFLITE_THREADS", raising=False)
    assert runtime.resolve_tflite_threads() == 1
    monkeypatch.setenv("DTR_TFLITE_THREADS", "")
    assert runtime.resolve_tflite_threads() == 1
    monkeypatch.setenv("DTR_TFLITE_THREADS", " 4 ")
    assert runtime.resolve_tflite_threads() == 4
    assert runtime.resolve_tflite_threads(2) == 2  # Explicit beats the environment.


@pytest.mark.parametrize("raw", ["0", "9", "-2", "two", "1.5"])
def test_resolve_tflite_threads_rejects_bad_env(monkeypatch, raw):
    monkeypatch.setenv("DTR_TFLITE_THREADS", raw)
    with pytest.raises(ValueError):
        runtime.resolve_tflite_threads()


@pytest.mark.parametrize("bad", [0, 9, True, 2.0, "3"])
def test_resolve_tflite_threads_rejects_bad_explicit(monkeypatch, bad):
    monkeypatch.delenv("DTR_TFLITE_THREADS", raising=False)
    with pytest.raises(ValueError):
        runtime.resolve_tflite_threads(bad)


def make_fake_interpreter(name, library_path=None, size=8, classes=2):
    created = []

    class FakeInterpreter:
        backend_name = name

        def __init__(self, model_path, num_threads):
            self.model_path, self.num_threads = model_path, num_threads
            if library_path is not None:
                self.library_path = library_path
            created.append(self)

        def allocate_tensors(self):
            pass

        def get_input_details(self):
            return [dict(index=0, shape=np.array([1, size, size, 3]), dtype=np.float32,
                         quantization=(0.0, 0))]

        def get_output_details(self):
            return [dict(index=1, shape=np.array([1, classes]), dtype=np.float32,
                         quantization=(0.0, 0))]

        def set_tensor(self, index, values):
            self.last = values

        def invoke(self):
            pass

        def get_tensor(self, index):
            return np.array([[2.0, 0.0]], np.float32)

    FakeInterpreter.created = created
    return FakeInterpreter


@pytest.fixture
def model(tmp_path):
    path = tmp_path / "fake.tflite"
    path.write_bytes(b"not a real flatbuffer")
    path.with_suffix(".json").write_text(json.dumps(dict(
        sha256=hashlib.sha256(path.read_bytes()).hexdigest(), size=8, classes=["background", "x"],
        threshold=0.5, task="balloon", tensor_dtype="float32", synthetic_training=False,
        deployment_approved=True)))
    return path


@pytest.fixture
def backends(monkeypatch):
    """Fake all three backends; returns them so tests can block or inspect each."""
    fakes = dict(tflite_runtime=make_fake_interpreter("tflite_runtime"),
                 tensorflow=make_fake_interpreter("tensorflow"),
                 native=make_fake_interpreter("native", library_path="/explicit/libtensorflowlite_c.so"))
    package = types.ModuleType("tflite_runtime")
    submodule = types.ModuleType("tflite_runtime.interpreter")
    submodule.Interpreter = fakes["tflite_runtime"]
    package.interpreter = submodule
    monkeypatch.setitem(sys.modules, "tflite_runtime", package)
    monkeypatch.setitem(sys.modules, "tflite_runtime.interpreter", submodule)
    tf = types.ModuleType("tensorflow")
    tf.lite = types.SimpleNamespace(Interpreter=fakes["tensorflow"])
    monkeypatch.setitem(sys.modules, "tensorflow", tf)
    monkeypatch.setattr(native_tflite, "Interpreter", fakes["native"])
    monkeypatch.delenv("DTR_TFLITE_LIBRARY", raising=False)
    monkeypatch.delenv("DTR_TFLITE_THREADS", raising=False)
    return fakes


def test_explicit_library_forces_native_over_installed_wheels(monkeypatch, backends, model):
    monkeypatch.setenv("DTR_TFLITE_LIBRARY", "/explicit/libtensorflowlite_c.so")
    predictor = runtime.Predictor(model, num_threads=3)
    assert predictor.backend == "native_tflite"
    assert predictor.library_path == "/explicit/libtensorflowlite_c.so"
    assert predictor.num_threads == 3
    assert backends["native"].created[-1].num_threads == 3
    assert backends["tflite_runtime"].created == [] and backends["tensorflow"].created == []


def test_unset_library_keeps_fallback_order(monkeypatch, backends, model):
    predictor = runtime.Predictor(model)
    assert predictor.backend == "tflite_runtime" and predictor.library_path is None
    assert predictor.num_threads == 1 and backends["tflite_runtime"].created[-1].num_threads == 1

    monkeypatch.setitem(sys.modules, "tflite_runtime", None)
    monkeypatch.setitem(sys.modules, "tflite_runtime.interpreter", None)
    assert runtime.Predictor(model).backend == "tensorflow"

    monkeypatch.setitem(sys.modules, "tensorflow", None)
    predictor = runtime.Predictor(model)
    assert predictor.backend == "native_tflite"
    assert predictor.library_path == "/explicit/libtensorflowlite_c.so"


def test_empty_library_env_does_not_force_native(monkeypatch, backends, model):
    monkeypatch.setenv("DTR_TFLITE_LIBRARY", "")
    assert runtime.Predictor(model).backend == "tflite_runtime"


def test_predictor_reads_thread_env_and_rejects_bad_value(monkeypatch, backends, model):
    monkeypatch.setenv("DTR_TFLITE_THREADS", "4")
    predictor = runtime.Predictor(model)
    assert predictor.num_threads == 4 and backends["tflite_runtime"].created[-1].num_threads == 4
    with pytest.raises(ValueError):
        runtime.Predictor(model, num_threads=0)


def test_benchmark_keeps_old_keys_and_adds_runtime_identity(monkeypatch, backends, model, tmp_path):
    from PIL import Image
    image = tmp_path / "crop.png"
    Image.fromarray(np.zeros((16, 16, 3), np.uint8)).save(image)
    monkeypatch.setenv("DTR_TFLITE_LIBRARY", "/explicit/libtensorflowlite_c.so")
    monkeypatch.setattr(runtime.platform, "machine", lambda: "aarch64")
    result = runtime.benchmark(model, image, count=3, num_threads=2)
    for key in ("host", "machine", "samples", "p50_ms", "p95_ms", "max_ms", "scope",
                "armv6_runtime_exercised", "pi_zero_verified"):
        assert key in result
    assert result["armv6_runtime_exercised"] is False and result["pi_zero_verified"] is False
    assert result["arm64_runtime_exercised"] is True
    assert result["backend"] == "native_tflite"
    assert result["library_path"] == "/explicit/libtensorflowlite_c.so"
    assert result["num_threads"] == 2 and result["samples"] == 3


# ----------------------------------------------------------------------------- search_worker

def test_model_search_defaults_are_backward_compatible_and_picklable():
    search = ModelSearch("b.tflite", "g.tflite")
    assert search.num_threads is None and search.cv_threads is None
    copy = pickle.loads(pickle.dumps(search))
    assert vars(copy) == vars(search)
    threaded = pickle.loads(pickle.dumps(ModelSearch("b.tflite", "g.tflite", 2, num_threads=4, cv_threads=1)))
    assert (threaded.balloon_limit, threaded.num_threads, threaded.cv_threads) == (2, 4, 1)


@pytest.mark.parametrize("cv_threads", [None, 2])
def test_model_search_forwards_threads(monkeypatch, cv_threads):
    import cv2
    made, cv_calls = [], []

    class FakePredictor:
        def __init__(self, path, allow_unvalidated=False, num_threads=None):
            made.append((path, allow_unvalidated, num_threads))

    monkeypatch.setattr(runtime, "Predictor", FakePredictor)
    monkeypatch.setattr(cv2, "setNumThreads", cv_calls.append)
    search = ModelSearch("b.tflite", "g.tflite", num_threads=3, cv_threads=cv_threads)()
    assert callable(search)
    assert made == [("b.tflite", True, 3), ("g.tflite", True, 3)]
    assert cv_calls == ([] if cv_threads is None else [cv_threads])


# ----------------------------------------------------------------------------- pi_flight_lab

@pytest.fixture
def lab_module():
    from scripts import pi_flight_lab
    return pi_flight_lab


BASE_ARGS = ["--balloon-model", "b.tflite", "--goal-model", "g.tflite", "--output", "out"]


def test_flight_lab_defaults_unchanged(monkeypatch, lab_module):
    monkeypatch.delenv("DTR_TFLITE_THREADS", raising=False)
    monkeypatch.delenv("DTR_CV_THREADS", raising=False)
    args = lab_module.parse_args(BASE_ARGS)
    assert (args.search_niceness, args.tflite_threads, args.cv_threads) == (19, 1, None)
    assert args.port == 8770 and args.capture_mode == "raw"


def test_flight_lab_env_and_flags(monkeypatch, lab_module):
    monkeypatch.setenv("DTR_TFLITE_THREADS", "4")
    monkeypatch.setenv("DTR_CV_THREADS", "2")
    args = lab_module.parse_args(BASE_ARGS)
    assert (args.tflite_threads, args.cv_threads) == (4, 2)
    args = lab_module.parse_args(BASE_ARGS + ["--search-niceness", "0", "--tflite-threads", "2",
                                              "--cv-threads", "1"])
    assert (args.search_niceness, args.tflite_threads, args.cv_threads) == (0, 2, 1)


@pytest.mark.parametrize("extra, env", [
    (["--search-niceness", "20"], {}),
    (["--search-niceness", "-1"], {}),
    (["--tflite-threads", "0"], {}),
    (["--tflite-threads", "9"], {}),
    (["--cv-threads", "0"], {}),
    (["--cv-threads", "9"], {}),
    (["--tflite-threads", "x"], {}),
    ([], {"DTR_TFLITE_THREADS": "12"}),
    ([], {"DTR_CV_THREADS": "zero"}),
    ([], {"DTR_CV_THREADS": "9"}),
])
def test_flight_lab_rejects_out_of_range(monkeypatch, lab_module, extra, env):
    monkeypatch.delenv("DTR_TFLITE_THREADS", raising=False)
    monkeypatch.delenv("DTR_CV_THREADS", raising=False)
    for key, value in env.items():
        monkeypatch.setenv(key, value)
    with pytest.raises(SystemExit) as raised:
        lab_module.parse_args(BASE_ARGS + extra)
    assert raised.value.code == 2


def test_flight_lab_identities_record_runtime_settings(monkeypatch, lab_module):
    monkeypatch.delenv("DTR_TFLITE_THREADS", raising=False)
    monkeypatch.delenv("DTR_CV_THREADS", raising=False)
    args = lab_module.parse_args(BASE_ARGS + ["--tflite-threads", "4", "--cv-threads", "2",
                                              "--search-niceness", "10"])
    identities = lab_module.runtime_identities(args)
    assert identities == dict(search_niceness=10, tflite_threads=4, cv_threads=2,
                              machine=platform.machine(), cpu_count=__import__("os").cpu_count())
    json.dumps(identities)  # Recorded in take summaries.


# ----------------------------------------------------------------------------- verify_parity

def test_compare_outputs_identifies_worst_and_exceeding():
    reference = np.zeros((5, 3), np.float32)
    reference[1, 0] = 1.0  # Clear winner: a small diff must not flip it.
    candidate = reference.copy()
    candidate[3, 1] = 1.5e-5
    candidate[1, 2] = 4e-6
    result = verify_parity.compare_outputs(reference, candidate, 1e-5, expected_rows=5)
    assert not result["passed"] and result["all_finite"]
    assert (result["worst_input"], result["worst_class"]) == (3, 1)
    assert result["max_abs_diff"] == pytest.approx(1.5e-5, rel=1e-3)
    assert [e["input"] for e in result["exceeding"]] == [3]
    assert result["argmax_changes"] == [dict(input=3, reference=0, candidate=1)]
    loose = verify_parity.compare_outputs(reference, candidate, 2e-5)
    assert loose["exceeding"] == [] and (loose["worst_input"], loose["worst_class"]) == (3, 1)


def test_compare_outputs_passes_within_limit_without_argmax_change():
    reference = np.array([[3.0, 1.0], [0.0, 2.0]], np.float32)
    candidate = reference + np.float32(5e-6)
    result = verify_parity.compare_outputs(reference, candidate, 1e-5, expected_rows=2)
    assert result["passed"] and result["exceeding"] == [] and result["argmax_changes"] == []


@pytest.mark.parametrize("candidate, problem", [
    (np.zeros((4, 3), np.float32), "shapes"),
    (np.zeros((5, 3), np.float64), "float32"),
    (np.full((5, 3), np.nan, np.float32), "non-finite"),
])
def test_compare_outputs_rejects_malformed(candidate, problem):
    result = verify_parity.compare_outputs(np.zeros((5, 3), np.float32), candidate, 1e-5)
    assert not result["passed"] and any(problem in p for p in result["problems"])


def test_compare_outputs_checks_row_count():
    result = verify_parity.compare_outputs(np.zeros((5, 3), np.float32), np.zeros((5, 3), np.float32),
                                           1e-5, expected_rows=70)
    assert not result["passed"]


def _float32_logits(rng, rows, classes):
    return rng.normal(size=(rows, classes)).astype(np.float32)


def _synthetic_artifacts(root, goal_delta=0.0, saved_logits=True):
    """A miniature, self-consistent copy of output/tflite-arm64-20261201."""
    (root / "inputs").mkdir(parents=True)
    (root / "work").mkdir()
    files = {"libtensorflowlite_c.so": b"lib", "inputs/libtensorflowlite_c.armv6.so": b"armv6",
             "inputs/balloon.tflite": b"b", "inputs/goal.tflite": b"g", "inputs/native_tflite.py": b"w"}
    digest = {}
    for name, data in files.items():
        (root / name).write_bytes(data)
        digest[name] = hashlib.sha256(data).hexdigest()
    np.save(root / "work/corpus.npy", np.zeros((144, 64, 64, 3), np.uint8))
    digest["work/corpus.npy"] = hashlib.sha256((root / "work/corpus.npy").read_bytes()).hexdigest()
    (root / "runtime-build.json").write_text(json.dumps(dict(files={"libtensorflowlite_c.so": digest["libtensorflowlite_c.so"]})))
    (root / "inputs/runtime-build.json").write_text(json.dumps(dict(files={
        "build-armv6/libtensorflowlite_c.so": digest["inputs/libtensorflowlite_c.armv6.so"]})))
    corpus = dict(sha256=digest["work/corpus.npy"], seed=1, random_images=128, real_frames=[])
    (root / "work/corpus.json").write_text(json.dumps(corpus))

    def container(library):
        return dict(architecture="x", library_sha256=digest[library], corpus_sha256=digest["work/corpus.npy"],
                    wrapper=dict(sha256=digest["inputs/native_tflite.py"]))

    rng = np.random.default_rng(1)
    saved = {kind: dict(container(lib), models={}) for kind, lib in
             (("reference", "inputs/libtensorflowlite_c.armv6.so"), ("candidate", "libtensorflowlite_c.so"))}
    models = {}
    for model, classes in (("balloon", 3), ("goal", 7)):
        meta = dict(version="2.20.0", input_shape=[1, 64, 64, 3], output_shape=[1, classes],
                    input_dtype="float32", output_dtype="float32", invoke_median_ms=None)
        reference = _float32_logits(rng, 144, classes)
        sha = digest[f"inputs/{model}.tflite"]
        saved["reference"]["models"][model] = dict(sha256=sha, runs={"1": dict(meta, logits=reference.tolist())})
        runs, recorded = {}, {}
        for threads in ("1", "4"):
            candidate = reference + np.float32(4e-6) * (1 if threads == "1" else -1)
            runs[threads] = dict(meta, logits=candidate.tolist())
            diff = np.abs(candidate.astype(np.float64) - reference.astype(np.float64))
            recorded[threads] = dict(meta, parity=dict(
                max_absolute_logit_diff=float(diff.max()), mean_absolute_logit_diff=float(diff.mean()),
                argmax_flips=int((candidate.argmax(1) != reference.argmax(1)).sum())))
        saved["candidate"]["models"][model] = dict(sha256=sha, runs=runs)
        models[model] = dict(sha256=sha, inputs=144, reference=meta, candidate=recorded)
    if saved_logits:
        for kind, record in saved.items():
            (root / "work" / f"{kind}.json").write_text(json.dumps(record))
    (root / "validation.json").write_text(json.dumps(dict(
        acceptance_passed=True, corpus=corpus, models=models,
        candidate_container=container("libtensorflowlite_c.so"),
        reference_container=container("inputs/libtensorflowlite_c.armv6.so"))))
    for model, classes in (("balloon", 3), ("goal", 7)):
        reference = _float32_logits(rng, 70, classes)
        candidate = reference.copy()
        if model == "goal":
            candidate[66, 2] += np.float32(goal_delta)
        for arch, values in (("armv6", reference), ("arm64", candidate)):
            (root / "review" / arch).mkdir(parents=True, exist_ok=True)
            np.save(root / "review" / arch / f"{model}.npy", values)
    return digest


def _edit_json(path, change):
    data = json.loads(path.read_text())
    change(data)
    path.write_text(json.dumps(data))


def test_verify_synthetic_artifacts(tmp_path):
    _synthetic_artifacts(tmp_path, goal_delta=1.4e-5)
    report = verify_parity.verify(tmp_path, 1e-5)
    assert all(h["passed"] for h in report["hashes"]) and all(p["passed"] for p in report["primary"])
    assert report["review"]["balloon"]["passed"] and not report["passed"]
    assert [e["input"] for e in report["review"]["goal"]["exceeding"]] == [66]
    assert verify_parity.verify(tmp_path, 2e-5)["passed"]


def test_verify_detects_hash_and_primary_regressions(tmp_path):
    _synthetic_artifacts(tmp_path)
    (tmp_path / "inputs/goal.tflite").write_bytes(b"tampered")
    validation = json.loads((tmp_path / "validation.json").read_text())
    validation["models"]["balloon"]["candidate"]["4"]["parity"]["argmax_flips"] = 1
    (tmp_path / "validation.json").write_text(json.dumps(validation))
    report = verify_parity.verify(tmp_path, 1e-5)
    assert not report["passed"]
    assert [h["file"] for h in report["hashes"] if not h["passed"]] == ["inputs/goal.tflite"]
    assert [(p["model"], p["threads"]) for p in report["primary"] if not p["passed"]] == [("balloon", 4)]


def test_verify_cli_exit_codes_and_report_location(tmp_path, capsys):
    artifacts = tmp_path / "artifacts"
    _synthetic_artifacts(artifacts, goal_delta=1.4e-5)
    assert verify_parity.main(["--artifact-dir", str(artifacts), "--max-abs-diff", "1e-5"]) == 1
    report = tmp_path / "report.json"
    assert verify_parity.main(["--artifact-dir", str(artifacts), "--max-abs-diff", "2e-5",
                               "--report-json", str(report)]) == 0
    assert json.loads(report.read_text())["passed"] is True
    with pytest.raises(SystemExit):
        verify_parity.main(["--artifact-dir", str(artifacts), "--report-json", str(artifacts / "r.json")])
    with pytest.raises(SystemExit):
        verify_parity.main(["--artifact-dir", str(artifacts), "--max-abs-diff", "0"])
    assert verify_parity.main(["--artifact-dir", str(tmp_path / "missing")]) == 2
    capsys.readouterr()


def _snapshot(directory):
    return {str(p.relative_to(directory)): (p.stat().st_mtime_ns, hashlib.sha256(p.read_bytes()).hexdigest())
            for p in sorted(directory.rglob("*")) if p.is_file()}


@pytest.mark.skipif(not (ARTIFACT_DIR / "review/arm64/goal.npy").is_file(),
                    reason="Dec 1 arm64 TFLite artifacts not present")
def test_live_dec1_artifacts_goal_input_66(capsys):
    before = _snapshot(ARTIFACT_DIR)
    strict = verify_parity.verify(ARTIFACT_DIR, 1e-5)
    assert all(h["passed"] for h in strict["hashes"])
    assert {"inputs/libtensorflowlite_c.armv6.so", "work/corpus.npy"} <= {h["file"] for h in strict["hashes"]}
    assert all(p["passed"] for p in strict["primary"])
    assert {p["source"] for p in strict["primary"]} == {"recomputed"}
    recomputed = {(p["model"], p["threads"]): p["max_abs_diff"] for p in strict["primary"]}
    assert recomputed[("goal", 1)] == pytest.approx(8.106231689453125e-06, rel=1e-9)
    assert recomputed[("balloon", 4)] == pytest.approx(5.245208740234375e-06, rel=1e-9)
    assert all(w["passed"] for w in strict["work"])
    balloon, goal = strict["review"]["balloon"], strict["review"]["goal"]
    assert balloon["passed"] and balloon["candidate_shape"] == [70, 3]
    assert goal["candidate_shape"] == [70, 7] and goal["candidate_dtype"] == "float32"
    assert (goal["worst_input"], goal["worst_class"]) == (66, 2)
    assert goal["max_abs_diff"] == pytest.approx(1.3113e-5, rel=1e-3)
    assert [e["input"] for e in goal["exceeding"]] == [66] and goal["argmax_changes"] == []
    assert not strict["passed"]
    assert verify_parity.main(["--artifact-dir", str(ARTIFACT_DIR), "--max-abs-diff", "1e-5"]) == 1
    assert "exceeds: input 66 class 2" in capsys.readouterr().out
    assert verify_parity.verify(ARTIFACT_DIR, 2e-5)["passed"]
    assert verify_parity.main(["--artifact-dir", str(ARTIFACT_DIR), "--max-abs-diff", "2e-5"]) == 0
    assert _snapshot(ARTIFACT_DIR) == before  # Receipts and arrays untouched.


# ----------------------------------------------------------------------------- verify_parity contracts

def test_verify_recomputes_primary_from_saved_logits(tmp_path):
    _synthetic_artifacts(tmp_path)
    report = verify_parity.verify(tmp_path, 1e-5)
    assert report["passed"]
    assert {p["source"] for p in report["primary"]} == {"recomputed"}
    assert all(p["max_abs_diff"] == pytest.approx(4e-6, rel=0.1) and p["all_finite"]
               for p in report["primary"])
    checked = {w["file"] for w in report["work"] if w["checked"]}
    assert checked == {"work/corpus.npy", "work/corpus.json", "work/reference.json", "work/candidate.json"}
    hashed = {(h["file"], h["receipt"]) for h in report["hashes"]}
    assert ("inputs/libtensorflowlite_c.armv6.so",
            "inputs/runtime-build.json:files.build-armv6/libtensorflowlite_c.so") in hashed
    assert ("work/corpus.npy", "validation.json:corpus.sha256") in hashed


def test_verify_without_saved_logits_gates_recorded_summary(tmp_path, capsys):
    _synthetic_artifacts(tmp_path, saved_logits=False)
    report = verify_parity.verify(tmp_path, 1e-5)
    assert report["passed"] and {p["source"] for p in report["primary"]} == {"recorded"}
    print(verify_parity.format_report(report))
    assert "recorded summary only" in capsys.readouterr().out


@pytest.mark.parametrize("model, classes", [("balloon", 3), ("goal", 7)])
def test_verify_rejects_incomplete_review_arrays(tmp_path, model, classes):
    _synthetic_artifacts(tmp_path)
    for arch in ("armv6", "arm64"):
        np.save(tmp_path / "review" / arch / f"{model}.npy", np.zeros((70, 1), np.float32))
    report = verify_parity.verify(tmp_path, 1e-5)
    assert not report["passed"] and not report["review"][model]["passed"]
    assert any(f"expected {classes} classes" in p for p in report["review"][model]["problems"])


def test_compare_outputs_rejects_wrong_class_count_and_dtype():
    result = verify_parity.compare_outputs(np.zeros((70, 1), np.float32), np.zeros((70, 1), np.float32),
                                           1e-5, 70, 3)
    assert not result["passed"] and "max_abs_diff" not in result
    result = verify_parity.compare_outputs(np.zeros((70, 3), np.int8), np.zeros((70, 3), np.int8),
                                           1e-5, 70, 3)
    assert not result["passed"] and "dtype is not float32" in result["problems"]


@pytest.mark.parametrize("where", ["reference", "candidate"])
@pytest.mark.parametrize("key, value", [("output_shape", [1, 1]), ("output_dtype", "int8"),
                                        ("input_dtype", "int8"), ("input_shape", [1, 32, 32, 3])])
def test_verify_rejects_tampered_validation_tensor_contract(tmp_path, where, key, value):
    _synthetic_artifacts(tmp_path)

    def tamper(data):
        target = data["models"]["goal"]
        (target["reference"] if where == "reference" else target["candidate"]["4"])[key] = value

    _edit_json(tmp_path / "validation.json", tamper)
    report = verify_parity.verify(tmp_path, 1e-5)
    failed = [p for p in report["primary"] if not p["passed"]]
    assert not report["passed"] and failed and all(p["model"] == "goal" for p in failed)
    assert any(f".{key} is {value!r}" in problem for p in failed for problem in p["problems"])


def test_verify_contract_holds_without_saved_logits(tmp_path):
    _synthetic_artifacts(tmp_path, saved_logits=False)
    _edit_json(tmp_path / "validation.json",
               lambda d: d["models"]["balloon"]["candidate"]["1"].update(output_shape=[1, 1]))
    report = verify_parity.verify(tmp_path, 1e-5)
    assert [(p["model"], p["threads"]) for p in report["primary"] if not p["passed"]] == [("balloon", 1)]


@pytest.mark.parametrize("tamper, file", [
    (lambda root: _edit_json(root / "validation.json", lambda d: d["reference_container"].update(
        library_sha256="0" * 64)), "inputs/libtensorflowlite_c.armv6.so"),
    (lambda root: _edit_json(root / "inputs/runtime-build.json", lambda d: d["files"].update(
        {"build-armv6/libtensorflowlite_c.so": "0" * 64})), "inputs/libtensorflowlite_c.armv6.so"),
    (lambda root: (root / "inputs/libtensorflowlite_c.armv6.so").write_bytes(b"swapped"),
     "inputs/libtensorflowlite_c.armv6.so"),
    (lambda root: _edit_json(root / "validation.json", lambda d: d["corpus"].update(sha256="0" * 64)),
     "work/corpus.npy"),
    (lambda root: _edit_json(root / "validation.json", lambda d: d["candidate_container"].update(
        corpus_sha256="0" * 64)), "work/corpus.npy"),
])
def test_verify_rejects_tampered_armv6_and_corpus_digests(tmp_path, tamper, file):
    _synthetic_artifacts(tmp_path)
    tamper(tmp_path)
    report = verify_parity.verify(tmp_path, 1e-5)
    assert not report["passed"]
    assert {h["file"] for h in report["hashes"] if not h["passed"]} == {file}


def test_verify_rejects_missing_armv6_receipt(tmp_path):
    _synthetic_artifacts(tmp_path)
    (tmp_path / "inputs/runtime-build.json").unlink()
    report = verify_parity.verify(tmp_path, 1e-5)
    assert not report["passed"]
    assert any(h["file"] == "inputs/libtensorflowlite_c.armv6.so" and h["expected"] is None
               for h in report["hashes"])


def test_verify_recomputation_catches_recorded_summary_and_logit_tampering(tmp_path):
    _synthetic_artifacts(tmp_path)
    _edit_json(tmp_path / "validation.json", lambda d: d["models"]["goal"]["candidate"]["1"]["parity"].update(
        max_absolute_logit_diff=1e-7))
    report = verify_parity.verify(tmp_path, 1e-5)
    assert [(p["model"], p["threads"]) for p in report["primary"] if not p["passed"]] == [("goal", 1)]

    def bump(d):
        d["models"]["balloon"]["runs"]["4"]["logits"][7][0] += 1.0

    _edit_json(tmp_path / "work/candidate.json", bump)
    failed = {(p["model"], p["threads"]) for p in verify_parity.verify(tmp_path, 1e-5)["primary"]
              if not p["passed"]}
    assert failed == {("goal", 1), ("balloon", 4)}


@pytest.mark.parametrize("change, problem", [
    (lambda d: d["models"]["goal"]["runs"]["1"].update(logits=[[0.0]] * 144), "[144, 1], expected [144, 7]"),
    (lambda d: d["models"]["goal"]["runs"]["1"].update(logits=[[0.1] * 7] * 144), "not float32 values"),
    (lambda d: d["models"]["goal"]["runs"]["1"].update(logits=[[0.0] * 7] * 70), "[70, 7], expected [144, 7]"),
    (lambda d: d["models"]["goal"]["runs"]["1"].update(output_dtype="int8"), "output_dtype"),
])
def test_verify_rejects_malformed_saved_primary_logits(tmp_path, change, problem):
    _synthetic_artifacts(tmp_path)
    _edit_json(tmp_path / "work/candidate.json", change)
    report = verify_parity.verify(tmp_path, 1e-5)
    failed = [p for p in report["primary"] if not p["passed"]]
    assert [(p["model"], p["threads"]) for p in failed] == [("goal", 1)]
    assert any(problem in text for text in failed[0]["problems"])


def test_verify_checks_saved_work_files(tmp_path):
    _synthetic_artifacts(tmp_path)
    np.save(tmp_path / "work/corpus.npy", np.zeros((144, 64, 64, 3), np.float32))
    _edit_json(tmp_path / "work/corpus.json", lambda d: d.update(seed=2))
    report = verify_parity.verify(tmp_path, 1e-5)
    bad = {w["file"] for w in report["work"] if not w["passed"]}
    assert bad == {"work/corpus.npy", "work/corpus.json"} and not report["passed"]
    (tmp_path / "work/reference.json").unlink()
    report = verify_parity.verify(tmp_path, 1e-5)
    assert any(w["file"] == "work/reference.json" and not w["passed"] for w in report["work"])


# ----------------------------------------------------------------------------- 64-bit process ABI

@pytest.mark.parametrize("machine, pointer_bytes, expected", [
    ("aarch64", 8, "/usr/lib/aarch64-linux-gnu/libtensorflow-lite.so.2.20.0"),
    ("aarch64", 4, "/usr/lib/arm-linux-gnueabihf/libtensorflow-lite.so.2.20.0"),
    ("armv7l", 4, "/usr/lib/arm-linux-gnueabihf/libtensorflow-lite.so.2.20.0"),
])
def test_native_fallback_uses_process_abi_not_kernel(monkeypatch, fake_cdll, machine, pointer_bytes, expected):
    monkeypatch.delenv("DTR_TFLITE_LIBRARY", raising=False)
    monkeypatch.setattr(native_tflite, "find_library", lambda _name: None)
    monkeypatch.setattr(native_tflite.platform, "machine", lambda: machine)
    monkeypatch.setattr(native_tflite, "process_pointer_bytes", lambda: pointer_bytes)
    assert native_tflite.Interpreter("m.tflite").library_path == expected
    assert native_tflite.is_arm64_process() is (expected.startswith("/usr/lib/aarch64"))


@pytest.mark.parametrize("abi, arm64, armv6", [
    (("aarch64", 8), True, False), (("aarch64", 4), False, False),
    (("armv6l", 4), False, True), (("x86_64", 8), False, False),
])
def test_benchmark_reports_process_abi(monkeypatch, backends, model, tmp_path, abi, arm64, armv6):
    from PIL import Image
    image = tmp_path / "crop.png"
    Image.fromarray(np.zeros((16, 16, 3), np.uint8)).save(image)
    monkeypatch.setattr(runtime, "process_abi", lambda: abi)
    result = runtime.benchmark(model, image, count=1)
    assert result["machine"] == abi[0]
    assert result["arm64_runtime_exercised"] is arm64 and result["armv6_runtime_exercised"] is armv6


# ----------------------------------------------------------------------------- loaded library provenance

def test_maps_path_finds_mapping_that_contains_address():
    maps = ("00400000-00452000 r-xp 00000000 08:02 173521 /usr/bin/python3.13\n"
            "7f0000-7f8000 rw-p 00000000 00:00 0 [heap]\n"
            "ffff8000-ffff9000 r-xp 00000000 08:02 99 /usr/lib/aarch64-linux-gnu/libtensorflow-lite.so.2.20.0\n"
            "ffff9000-ffffa000 rw-p 00000000 00:00 0\n")
    found = native_tflite._maps_path(0xFFFF8123, maps)
    assert found == "/usr/lib/aarch64-linux-gnu/libtensorflow-lite.so.2.20.0"
    assert native_tflite._maps_path(0xFFFF9010, maps) is None
    assert native_tflite._maps_path(0x7F0010, maps) is None  # Anonymous and pseudo mappings.


def test_bare_soname_resolves_to_loaded_file(monkeypatch, fake_cdll, tmp_path):
    real = tmp_path / "libtensorflow-lite.so.2.20.0"
    real.write_bytes(b"elf")
    link = tmp_path / "libtensorflow-lite.so.2"
    link.symlink_to(real.name)
    monkeypatch.delenv("DTR_TFLITE_LIBRARY", raising=False)
    monkeypatch.setattr(native_tflite, "find_library", lambda _name: "libtensorflow-lite.so.2")
    monkeypatch.setattr(native_tflite, "_symbol_address", lambda _lib, _symbol: 0x1234)
    monkeypatch.setattr(native_tflite, "_dladdr_path", lambda _address: str(link))
    assert native_tflite.Interpreter("m.tflite").library_path == str(real.resolve())
    assert fake_cdll[-1].path == "libtensorflow-lite.so.2"  # The loader still gets the soname.

    monkeypatch.setattr(native_tflite, "_dladdr_path", lambda _address: None)
    monkeypatch.setattr(native_tflite, "_maps_path", lambda _address: "/gone/libtensorflow-lite.so.2.20.0")
    assert native_tflite.Interpreter("m.tflite").library_path == "/gone/libtensorflow-lite.so.2.20.0"

    monkeypatch.setattr(native_tflite, "_maps_path", lambda _address: None)
    assert native_tflite.Interpreter("m.tflite").library_path == "libtensorflow-lite.so.2"


def test_existing_library_path_resolves_symlinks(monkeypatch, fake_cdll, tmp_path):
    real = tmp_path / "libtensorflowlite_c.so.real"
    real.write_bytes(b"elf")
    link = tmp_path / "libtensorflowlite_c.so"
    link.symlink_to(real.name)
    monkeypatch.setenv("DTR_TFLITE_LIBRARY", str(link))
    assert native_tflite.Interpreter("m.tflite").library_path == str(real.resolve())


def test_loaded_library_path_with_real_dladdr():
    import ctypes
    from ctypes.util import find_library
    soname = find_library("z")
    if not soname:
        pytest.skip("no zlib shared library")
    bare = Path(soname).name
    try:
        lib = ctypes.CDLL(bare)
    except OSError:
        pytest.skip("zlib not loadable by bare name")
    resolved = native_tflite.loaded_library_path(lib, bare, symbol="zlibVersion")
    assert resolved != bare and "libz" in Path(resolved).name


# ----------------------------------------------------------------------------- search_worker start method

def _forkserver_factory():
    def search(rgb, phase):
        if phase == "crash":
            import os
            os._exit(3)
        return [dict(label="green_balloon", box=[0, 0, 1, 1], score=float(rgb[0, 0, 0]) / 255)]
    return search


@pytest.mark.parametrize("platform_name, method", [("linux", "forkserver"), ("darwin", "spawn")])
def test_search_worker_never_plain_forks_by_default(monkeypatch, platform_name, method):
    from dtr import search_worker
    monkeypatch.setattr(search_worker.sys, "platform", platform_name)
    assert search_worker.default_start_method() == method


@pytest.mark.skipif(sys.platform == "win32", reason="forkserver is POSIX-only")
def test_search_worker_restarts_cleanly_under_forkserver_with_parent_threads(monkeypatch):
    import multiprocessing as mp
    import shutil
    import tempfile
    import threading
    import time
    from dtr.search_worker import SearchWorker

    short_tmp = tempfile.mkdtemp(dir="/tmp", prefix="dtr-fs-")
    monkeypatch.setitem(mp.current_process()._config, "tempdir", short_tmp)
    held, stop = threading.Lock(), threading.Event()

    def busy():  # Like a capture thread that holds a lock when a restart happens.
        with held:
            stop.wait(30)

    thread = threading.Thread(target=busy, daemon=True)
    thread.start()
    try:
        with SearchWorker(_forkserver_factory, niceness=0, restart_delay=0.1,
                          start_method="forkserver") as worker:
            assert worker.context.get_start_method() == "forkserver"
            worker.start()
            worker.wait_ready(30)
            worker.submit(np.full((240, 320, 3), 51, np.uint8), 1.0, "crash")
            end = time.monotonic() + 15
            while worker.restarts == 0 and time.monotonic() < end:
                worker.poll(wait=0.05)
            assert worker.restarts == 1
            worker.wait_ready(30)
            assert worker.submit(np.full((240, 320, 3), 51, np.uint8), 2.0, "balloon")
            end, result = time.monotonic() + 15, None
            while result is None and time.monotonic() < end:
                result = worker.poll(wait=0.05)
            assert result["frame_time"] == 2.0
            assert result["detections"][0]["score"] == pytest.approx(0.2)
    finally:
        stop.set()
        thread.join(5)
        shutil.rmtree(short_tmp, ignore_errors=True)


def test_search_worker_close_handles_failed_start(monkeypatch):
    from dtr.search_worker import SearchWorker

    class FailingProcess:
        pid = None

        def start(self):
            raise OSError("simulated AF_UNIX start failure")

    with pytest.raises(OSError, match="simulated AF_UNIX start failure"):
        with SearchWorker(_forkserver_factory, niceness=0) as worker:
            monkeypatch.setattr(worker.context, "Process", lambda **kwargs: FailingProcess())
            worker.start()
    assert worker.process is None
    assert worker.shm is None


# ----------------------------------------------------------------------------- provisioning shell

SD_KIT = ROOT / "output/sd-rebuild-20261129"


@pytest.mark.parametrize("script", ["provision_pi.sh", "install_zero2w_runtime.sh"])
def test_shell_scripts_parse(script):
    import subprocess
    path = SD_KIT / script
    if not path.is_file():
        pytest.skip(f"{script} not present")
    subprocess.run(["bash", "-n", str(path)], check=True)
    if script == "install_zero2w_runtime.sh":
        import os
        assert os.access(path, os.X_OK)


def _report_swap_function():
    text = (SD_KIT / "provision_pi.sh").read_text()
    start = text.index("report_swap() {")
    return text[start:text.index("\n}\n", start) + 3]


@pytest.mark.skipif(not (SD_KIT / "provision_pi.sh").is_file(), reason="SD rebuild kit not present")
@pytest.mark.parametrize("swapon_body, status, expected", [
    ("printf '/dev/zram0 partition 256M 0B 100\\n/swapfile file 512M 0B -2\\n'", 0,
     "ok: swap/zram active: /dev/zram0 partition 256M; /swapfile file 512M"),
    ("exit 0", 1, "WARNING: no active swap/zram (tight on 512 MiB arm64)"),
    ("exit 32", 1, "WARNING: swap/zram status unknown (swapon failed)"),
])
def test_provision_swap_report_distinguishes_failure_from_empty(tmp_path, swapon_body, status, expected):
    import subprocess
    fake = tmp_path / "swapon"
    fake.write_text(f"#!/bin/bash\n{swapon_body}\n")
    fake.chmod(0o755)
    script = ("set -euo pipefail\nWARNINGS=0\n"
              "ok()   { printf '    ok: %s\\n' \"$*\"; }\n"
              "warn() { printf '    WARNING: %s\\n' \"$*\"; WARNINGS=$((WARNINGS + 1)); }\n"
              + _report_swap_function() + "report_swap\necho \"warnings=$WARNINGS\"\n")
    done = subprocess.run(["bash", "-c", script], capture_output=True, text=True,
                          env={"PATH": f"{tmp_path}:/usr/bin:/bin"})
    assert done.returncode == 0, done.stderr
    assert expected in done.stdout and f"warnings={status}" in done.stdout
