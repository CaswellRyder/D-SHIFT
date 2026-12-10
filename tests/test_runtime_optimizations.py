"""Frozen predictor parity and native tensor buffer lifetime checks."""

import ctypes
import gc
import weakref
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from PIL import Image

from dtr import native_tflite
from dtr.runtime import Predictor, benchmark, quantize, softmax

MODELS = Path(__file__).resolve().parents[1] / "models/v1.1.0"


@pytest.mark.parametrize("task", ["balloon", "goal"])
@pytest.mark.parametrize("encoding", ["float", "int8"])
def test_predict_many_matches_single_and_legacy_preprocessing(task, encoding, tmp_path):
    predictor = Predictor(MODELS / task / f"student.{encoding}.tflite", allow_unvalidated=True)
    rng = np.random.default_rng(7)
    pixels = rng.integers(0, 256, (97, 153, 3), dtype=np.uint8)
    path = tmp_path / "crop.png"
    Image.fromarray(pixels).save(path)
    crops = [pixels, pixels[:, ::-2], path, np.zeros((64, 64, 3), np.uint8)]
    assert predictor.predict_many([]) == []
    buffer_id = id(predictor._input_buf)
    results = predictor.predict_many(iter(crops))
    for crop, result in zip(crops, results, strict=True):
        single = predictor.predict(crop)
        assert result.pop("latency_ms") >= 0
        assert single.pop("latency_ms") >= 0
        assert result == single

        array = pixels if crop is path else crop
        resized = Image.fromarray(array).resize((64, 64), Image.Resampling.BILINEAR)
        if encoding == "int8":
            values = predictor._quant_lut[np.asarray(resized)]
        else:
            values = np.asarray(resized, dtype=np.float32)
        interpreter = predictor.interpreter
        interpreter.set_tensor(predictor.input["index"], values[None])
        interpreter.invoke()
        logits = interpreter.get_tensor(predictor.output["index"])[0].astype(np.float32)
        if encoding == "int8":
            scale, zero = predictor.output["quantization"]
            logits = (logits - zero) * scale
        assert result["scores"] == softmax(logits).tolist()
    assert id(predictor._input_buf) == buffer_id
    with pytest.raises(ValueError, match="Expected HWC RGB uint8 image"):
        predictor.predict_many([crops[0], pixels.astype(np.float32)])


class Function:
    def __init__(self, body):
        self.body = body

    def __call__(self, *args):
        return self.body(*args)


def mock_native_library(monkeypatch, *, has_data_symbol=True, xnnpack=False):
    library = SimpleNamespace()
    state = SimpleNamespace(
        input=(ctypes.c_float * (64 * 64 * 3))(),
        output=(ctypes.c_float * 3)(),
        copies=[],
        lifecycle=[],
    )

    def invoke(_interpreter):
        # Force the output pointer to change each time.
        state.output = (ctypes.c_float * 3)(0, state.input[0], 1)
        return 0

    def from_buffer(_tensor, address, length):
        state.copies.append("from")
        ctypes.memmove(state.input, address, length)
        return 0

    def to_buffer(_tensor, address, length):
        state.copies.append("to")
        ctypes.memmove(address, state.output, length)
        return 0

    shapes = {1: (1, 64, 64, 3), 2: (1, 3)}

    def noop(*_args):
        return None

    def create_delegate(pointer):
        options = ctypes.cast(pointer, ctypes.POINTER(native_tflite._XNNPackOptions220)).contents
        assert (options.num_threads, options.flags, options.weight_cache_file_descriptor) == (
            2, 1, -1,
        )
        state.lifecycle.append("create_delegate")
        return 4

    def add_delegate(options, delegate):
        assert (options, delegate) == (2, 4)
        state.lifecycle.append("add_delegate")

    def create_interpreter(model, options):
        assert (model, options) == (1, 2)
        state.lifecycle.append("create_interpreter")
        return 3

    for name, implementation in {
        "Version": lambda: b"2.20.0",
        "ModelCreateFromFile": lambda _path: 1,
        "ModelDelete": lambda _model: state.lifecycle.append("delete_model"),
        "InterpreterOptionsCreate": lambda: 2,
        "InterpreterOptionsDelete": lambda _options: state.lifecycle.append("delete_options"),
        "InterpreterOptionsSetNumThreads": noop,
        "InterpreterCreate": create_interpreter,
        "InterpreterDelete": lambda _interpreter: state.lifecycle.append("delete_interpreter"),
        "InterpreterAllocateTensors": lambda _interpreter: 0,
        "InterpreterInvoke": invoke,
        "InterpreterGetInputTensorCount": lambda _interpreter: 1,
        "InterpreterGetOutputTensorCount": lambda _interpreter: 1,
        "InterpreterGetInputTensor": lambda _interpreter, _index: 1,
        "InterpreterGetOutputTensor": lambda _interpreter, _index: 2,
        "TensorType": lambda _tensor: 1,
        "TensorNumDims": lambda tensor: len(shapes[tensor]),
        "TensorDim": lambda tensor, axis: shapes[tensor][axis],
        "TensorByteSize": lambda tensor: ctypes.sizeof(state.input if tensor == 1 else state.output),
        "TensorQuantizationParams": lambda _tensor: native_tflite.Quantization(0, 0),
        "TensorCopyFromBuffer": from_buffer,
        "TensorCopyToBuffer": to_buffer,
    }.items():
        setattr(library, f"TfLite{name}", Function(implementation))
    if has_data_symbol:
        library.TfLiteTensorData = Function(
            lambda tensor: ctypes.addressof(state.input if tensor == 1 else state.output)
        )
    if xnnpack:
        library.TfLiteXNNPackDelegateOptionsDefault = Function(
            lambda: native_tflite._XNNPackOptions220(flags=1, weight_cache_file_descriptor=-1)
        )
        library.TfLiteXNNPackDelegateCreate = Function(create_delegate)
        library.TfLiteXNNPackDelegateDelete = Function(
            lambda _delegate: state.lifecycle.append("delete_delegate")
        )
        library.TfLiteInterpreterOptionsAddDelegate = Function(add_delegate)
    monkeypatch.setattr(native_tflite, "_load_library", lambda _candidate: library)
    monkeypatch.setenv("DTR_TFLITE_LIBRARY", "test-stand-in")
    monkeypatch.setenv("DTR_TFLITE_XNNPACK", "1" if xnnpack else "0")
    return library, state


@pytest.mark.parametrize(
    "has_data_symbol, xnnpack", [(True, False), (False, False), (True, True)],
)
def test_native_predict_uses_borrowed_views_or_copy_fallback(monkeypatch, has_data_symbol, xnnpack):
    library, state = mock_native_library(monkeypatch, has_data_symbol=has_data_symbol, xnnpack=xnnpack)
    predictor = Predictor(MODELS / "balloon/student.float.tflite", allow_unvalidated=True,
                          num_threads=2)
    assert predictor.interpreter.xnnpack is xnnpack
    dark = np.zeros((12, 8, 3), np.uint8)
    bright = np.full_like(dark, 20)
    results = predictor.predict_many([dark, bright])
    assert [result["scores"] for result in results] == [
        softmax(np.array([0, 0, 1], np.float32)).tolist(),
        softmax(np.array([0, 20, 1], np.float32)).tolist(),
    ]
    assert state.copies == ([] if has_data_symbol else ["from", "to"] * 2)
    owned_output = predictor.interpreter.get_tensor(1)
    predictor.predict(dark)
    np.testing.assert_array_equal(owned_output, [[0, 20, 1]])
    if has_data_symbol:
        library.TfLiteTensorData.body = lambda _tensor: None
        with pytest.raises(RuntimeError, match="no CPU buffer"):
            predictor.predict(dark)
    predictor.interpreter.close()
    if xnnpack:
        assert state.lifecycle == [
            "create_delegate", "add_delegate", "create_interpreter",
            "delete_interpreter", "delete_options", "delete_delegate", "delete_model",
        ]
    else:
        assert state.lifecycle == [
            "create_interpreter", "delete_interpreter", "delete_options", "delete_model",
        ]
        monkeypatch.setenv("DTR_TFLITE_XNNPACK", "1")
        with pytest.raises(RuntimeError, match="requires native export"):
            native_tflite.Interpreter("model.tflite")
        assert state.lifecycle[-2:] == ["delete_options", "delete_model"]


@pytest.mark.parametrize("has_data_symbol", [True, False])
def test_native_guards_calls_before_allocation_and_after_close(monkeypatch, has_data_symbol):
    library, state = mock_native_library(monkeypatch, has_data_symbol=has_data_symbol)
    interpreter = native_tflite.Interpreter("model.tflite")
    values = np.zeros((1, 64, 64, 3), dtype=np.float32)
    tensor_calls = (
        lambda: interpreter.set_tensor(0, values), interpreter.invoke,
        lambda: interpreter.get_tensor(1), lambda: interpreter._tensor_view(0),
        interpreter.get_input_details, interpreter.get_output_details,
    )
    for call in tensor_calls:
        with pytest.raises(RuntimeError, match="tensors are not allocated"):
            call()
    interpreter.allocate_tensors()
    library.TfLiteInterpreterAllocateTensors.body = lambda _pointer: 1
    with pytest.raises(RuntimeError, match="operation failed"):
        interpreter.allocate_tensors()
    for call in tensor_calls:
        with pytest.raises(RuntimeError, match="tensors are not allocated"):
            call()
    library.TfLiteInterpreterAllocateTensors.body = lambda _pointer: 0
    interpreter.allocate_tensors()
    interpreter.close()
    interpreter.close()
    for call in (*tensor_calls, interpreter.allocate_tensors):
        with pytest.raises(RuntimeError, match="interpreter is closed"):
            call()
    assert not interpreter._tensors and not interpreter._tensor_layouts
    assert state.copies == []
    assert state.lifecycle == [
        "create_interpreter", "delete_interpreter", "delete_options", "delete_model",
    ]


def test_native_derived_view_keeps_interpreter_alive(monkeypatch):
    _, state = mock_native_library(monkeypatch)
    interpreter = native_tflite.Interpreter("model.tflite")
    interpreter.allocate_tensors()
    owner = weakref.ref(interpreter)
    view = interpreter._tensor_view(1)[0]
    assert not view.flags.writeable
    del interpreter
    gc.collect()
    assert owner() is not None
    np.testing.assert_array_equal(view, [0, 0, 0])
    assert state.lifecycle == ["create_interpreter"]
    del view
    gc.collect()
    assert owner() is None
    assert state.lifecycle[-3:] == ["delete_interpreter", "delete_options", "delete_model"]


@pytest.mark.parametrize("raw", ["2", "true", " 1", "1\n"])
def test_native_rejects_invalid_xnnpack_before_loading_library(monkeypatch, raw):
    monkeypatch.setenv("DTR_TFLITE_XNNPACK", raw)
    monkeypatch.setattr(native_tflite, "_load_library", lambda _: pytest.fail("loaded library"))
    with pytest.raises(ValueError, match="DTR_TFLITE_XNNPACK must be 0 or 1"):
        native_tflite.Interpreter("model.tflite")


@pytest.mark.parametrize("raw", [None, "", "0", "1"])
def test_benchmark_reports_native_xnnpack(monkeypatch, tmp_path, raw):
    mock_native_library(monkeypatch, xnnpack=raw == "1")
    if raw is None:
        monkeypatch.delenv("DTR_TFLITE_XNNPACK")
    else:
        monkeypatch.setenv("DTR_TFLITE_XNNPACK", raw)
    image = tmp_path / "crop.png"
    Image.fromarray(np.zeros((8, 12, 3), np.uint8)).save(image)
    result = benchmark(MODELS / "balloon/student.float.tflite", image, count=1,
                       allow_unvalidated=True, num_threads=2)
    assert result["xnnpack"] is (raw == "1")


@pytest.mark.parametrize("scale", [np.nan, np.inf, -np.inf, 0, -1])
def test_quantize_rejects_invalid_scales(scale):
    with pytest.raises(ValueError, match="Invalid quantization scale"):
        quantize(np.array([1], dtype=np.float32), scale, 0)


@pytest.mark.parametrize("task", ["balloon", "goal"])
@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
def test_predict_rejects_nonfinite_logits_before_building_result(monkeypatch, task, value):
    monkeypatch.delenv("DTR_TFLITE_LIBRARY", raising=False)
    predictor = Predictor(MODELS / task / "student.float.tflite", allow_unvalidated=True)
    logits = np.zeros((1, len(predictor.metadata["classes"])), dtype=np.float32)
    logits[0, 0] = value
    monkeypatch.setattr(predictor.interpreter, "get_tensor", lambda _index: logits)
    with pytest.raises(ValueError, match="Non-finite model logits"):
        predictor.predict(np.zeros((8, 12, 3), np.uint8))
