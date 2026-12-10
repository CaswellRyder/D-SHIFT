"""CPU crop inference. Imports TensorFlow only if tflite_runtime is unavailable.

No implicit camera capture, network calls, or flight commands.
"""

import hashlib
import json
import os
import platform
import struct
import time
from pathlib import Path

import numpy as np
from PIL import Image

from .goal_evidence import goal_evidence


def quantize(values, scale, zero_point, dtype=np.int8):
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("Invalid quantization scale")
    bounds = np.iinfo(dtype)
    return np.clip(np.rint(values / scale + zero_point), bounds.min, bounds.max).astype(dtype)


def softmax(logits):
    if not np.isfinite(logits).all():
        raise ValueError("Non-finite model logits")
    exp = np.exp(logits - np.max(logits, axis=-1, keepdims=True))
    return exp / exp.sum(axis=-1, keepdims=True)


MAX_TFLITE_THREADS = 8


def _check_threads(value):
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"TFLite threads must be an integer from 1 to {MAX_TFLITE_THREADS}")
    if not 1 <= value <= MAX_TFLITE_THREADS:
        raise ValueError(f"TFLite threads must be from 1 to {MAX_TFLITE_THREADS}, got {value}")
    return int(value)


def resolve_tflite_threads(num_threads=None):
    """Explicit value, else DTR_TFLITE_THREADS, else 1. Always 1..8."""
    if num_threads is not None:
        return _check_threads(num_threads)
    raw = os.environ.get("DTR_TFLITE_THREADS")
    if raw is None or not raw.strip():
        return 1
    try:
        value = int(raw.strip())
    except ValueError:
        raise ValueError(f"DTR_TFLITE_THREADS must be an integer, got {raw!r}") from None
    return _check_threads(value)


def _load_interpreter():
    """Return (Interpreter class, backend name).

    An explicit DTR_TFLITE_LIBRARY always wins: the native adapter is loaded first so a
    system tflite_runtime or tensorflow wheel cannot silently shadow the requested library.
    """
    if os.environ.get("DTR_TFLITE_LIBRARY"):
        from .native_tflite import Interpreter

        return Interpreter, "native_tflite"
    try:
        from tflite_runtime.interpreter import Interpreter
        return Interpreter, "tflite_runtime"
    except ImportError:
        pass
    try:
        import tensorflow as tf
        return tf.lite.Interpreter, "tensorflow"
    except ImportError:
        from .native_tflite import Interpreter

        return Interpreter, "native_tflite"


class Predictor:
    """Single-owner crop classifier with a reusable batch-1 interpreter."""

    def __init__(self, model_path, allow_unvalidated=False, num_threads=None):
        threads = resolve_tflite_threads(num_threads)
        path = Path(model_path)
        self.metadata = json.loads(path.with_suffix(".json").read_text())
        if hashlib.sha256(path.read_bytes()).hexdigest() != self.metadata["sha256"]:
            raise ValueError("Model checksum does not match metadata")
        if self.metadata.get("kind") == "balloon_fragment_research":
            raise ValueError("Fragment research requires its explicit non-target-rejecting adapter")
        if not allow_unvalidated and not self.metadata.get("deployment_approved", False):
            raise ValueError(
                "Unvalidated research model: explicitly enable allow_unvalidated for testing"
            )
        Interpreter, self.backend = _load_interpreter()
        self.num_threads = threads
        self.interpreter = Interpreter(model_path=str(path), num_threads=threads)
        self.library_path = getattr(self.interpreter, "library_path", None)
        self.interpreter.allocate_tensors()
        self.input = self.interpreter.get_input_details()[0]
        self.output = self.interpreter.get_output_details()[0]
        expected = [1, self.metadata["size"], self.metadata["size"], 3]
        if self.input["shape"].tolist() != expected:
            raise ValueError("Unexpected model input shape")
        encoding = self.metadata.get("tensor_dtype", "int8")
        if encoding not in ("int8", "float32"):
            raise ValueError("Unsupported model tensor dtype")
        expected_dtype = np.dtype(encoding)
        if self.input["dtype"] != expected_dtype or self.output["dtype"] != expected_dtype:
            raise ValueError("Model tensor dtype does not match metadata")
        if self.output["shape"].tolist() != [1, len(self.metadata["classes"])]:
            raise ValueError("Output classes do not match metadata")
        self._input_buf = np.empty(expected, dtype=expected_dtype)
        self._tensor_view = getattr(self.interpreter, "_tensor_view", None)
        self._quant_lut = None
        if self.input["dtype"] == np.int8:
            scale, zero = self.input["quantization"]
            self._quant_lut = quantize(np.arange(256, dtype=np.float32), scale, zero, np.int8)

    def _resize(self, rgb):
        if isinstance(rgb, (str, Path)):
            with Image.open(rgb) as opened:
                im = opened.convert("RGB")
        else:
            array = np.asarray(rgb)
            if array.ndim != 3 or array.shape[2] != 3 or array.dtype != np.uint8:
                raise ValueError("Expected HWC RGB uint8 image")
            im = Image.fromarray(array)
        size = self.metadata["size"]
        return np.asarray(im.resize((size, size), Image.Resampling.BILINEAR), dtype=np.uint8)

    def _encode_input(self, resized, destination):
        if self._quant_lut is None:
            np.copyto(destination, resized)
        else:
            # Every uint8 index is valid. Clip mode lets take write directly into the buffer.
            np.take(self._quant_lut, resized, out=destination, mode="clip")

    def _write_input(self, rgb):
        resized = self._resize(rgb)
        index = self.input["index"]
        view = self._tensor_view(index) if self._tensor_view is not None else None
        if view is not None:
            self._encode_input(resized, view[0])
            return
        self._encode_input(resized, self._input_buf[0])
        self.interpreter.set_tensor(index, self._input_buf)

    def predict_many(self, images):
        """Classify crops in order using the same batch-1 path as predict."""
        return [self.predict(image) for image in images]

    def predict(self, rgb):
        start = time.perf_counter()
        self._write_input(rgb)
        self.interpreter.invoke()
        index = self.output["index"]
        view = self._tensor_view(index) if self._tensor_view is not None else None
        logits = (self.interpreter.get_tensor(index) if view is None else view)[0]
        if self.output["dtype"] == np.int8:
            scale, zero = self.output["quantization"]
            logits = (logits.astype(np.float32) - zero) * scale
        return self._result(softmax(logits), start)

    def _result(self, scores, start):
        best = int(scores.argmax())
        label = self.metadata["classes"][best]
        result = {
            "label": label,
            "score": float(scores[best]),
            "scores": scores.tolist(),
            "accepted": bool(label != "background" and scores[best] >= self.metadata["threshold"]),
            "latency_ms": 0.0,
            "synthetic_training": self.metadata["synthetic_training"],
            "deployment_approved": self.metadata["deployment_approved"],
        }
        if self.metadata["task"] == "goal":
            result["goal_evidence"] = goal_evidence(scores, self.metadata["classes"])
        result["latency_ms"] = (time.perf_counter() - start) * 1000
        return result


def process_abi():
    """(machine, pointer bytes) of this process. An aarch64 kernel may run a 32-bit userland."""
    return platform.machine(), struct.calcsize("P")


def benchmark(model, image, count=100, allow_unvalidated=False, num_threads=None):
    if count < 1:
        raise ValueError("Benchmark count must be positive")
    predictor = Predictor(model, allow_unvalidated=allow_unvalidated, num_threads=num_threads)
    with Image.open(image) as opened:
        rgb = np.array(opened.convert("RGB"))
    for _ in range(5):
        predictor.predict(rgb)
    times = [predictor.predict(rgb)["latency_ms"] for _ in range(count)]
    machine, pointer_bytes = process_abi()
    return {
        "host": platform.node(),
        "machine": machine,
        "samples": count,
        "p50_ms": float(np.percentile(times, 50)),
        "p95_ms": float(np.percentile(times, 95)),
        "max_ms": max(times),
        "scope": "crop resize + quantize + invoke + softmax; not camera loop",
        "armv6_runtime_exercised": machine == "armv6l" and pointer_bytes == 4,
        "pi_zero_verified": False,
        "arm64_runtime_exercised": machine == "aarch64" and pointer_bytes == 8,
        "backend": predictor.backend,
        "library_path": predictor.library_path,
        "num_threads": predictor.num_threads,
        "xnnpack": getattr(predictor.interpreter, "xnnpack", None),
    }
