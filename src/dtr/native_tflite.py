"""Small INT8/FP32 adapter for the system TensorFlow Lite C API.

Uses the existing shared library, not TensorFlow or Python-version-specific wheels.
API contract: tensorflow/lite/core/c/c_api.h. One input and one output only.
"""

import ctypes as ct
import os
import platform
import struct
from ctypes.util import find_library
from pathlib import Path

import numpy as np


class Quantization(ct.Structure):
    _fields_ = [("scale", ct.c_float), ("zero_point", ct.c_int32)]


class _XNNPackOptions220(ct.Structure):
    """TfLiteXNNPackDelegateOptions from the v2.20.0 delegate header."""

    _fields_ = [
        ("num_threads", ct.c_int32),
        ("runtime_flags", ct.c_uint32),
        ("flags", ct.c_uint32),
        ("weights_cache", ct.c_void_p),
        ("handle_variable_ops", ct.c_bool),
        ("weight_cache_file_path", ct.c_char_p),
        ("weight_cache_file_descriptor", ct.c_int),
        ("weight_cache_provider", ct.c_void_p),
    ]


MAX_THREADS = 8
FALLBACK_LIBRARIES = {
    "aarch64": "/usr/lib/aarch64-linux-gnu/libtensorflow-lite.so.2.20.0",
    "armhf": "/usr/lib/arm-linux-gnueabihf/libtensorflow-lite.so.2.20.0",
}


def validate_threads(num_threads):
    """Thread count must be a real int (not bool) in 1..MAX_THREADS."""
    if isinstance(num_threads, bool) or not isinstance(num_threads, int):
        raise ValueError(f"num_threads must be an integer from 1 to {MAX_THREADS}")
    if not 1 <= num_threads <= MAX_THREADS:
        raise ValueError(f"num_threads must be from 1 to {MAX_THREADS}, got {num_threads}")
    return int(num_threads)


def process_pointer_bytes():
    """Pointer size of this Python process: 8 on a 64-bit userland, 4 on 32-bit."""
    return struct.calcsize("P")


def is_arm64_process(machine=None, pointer_bytes=None):
    """True only for a 64-bit process on aarch64. An aarch64 kernel can run a 32-bit
    armhf userland, which must load the armhf library."""
    machine = platform.machine() if machine is None else machine
    pointer_bytes = process_pointer_bytes() if pointer_bytes is None else pointer_bytes
    return machine == "aarch64" and pointer_bytes == 8


def default_library(machine=None, pointer_bytes=None):
    """System library path for this process ABI when no explicit or ldconfig match exists."""
    return FALLBACK_LIBRARIES["aarch64" if is_arm64_process(machine, pointer_bytes) else "armhf"]


def resolve_library():
    return (os.environ.get("DTR_TFLITE_LIBRARY") or find_library("tensorflow-lite")
            or default_library())


def _load_library(candidate):
    return ct.CDLL(candidate)


class _DlInfo(ct.Structure):
    _fields_ = [("dli_fname", ct.c_char_p), ("dli_fbase", ct.c_void_p),
                ("dli_sname", ct.c_char_p), ("dli_saddr", ct.c_void_p)]


def _symbol_address(lib, symbol):
    try:
        return ct.cast(getattr(lib, symbol), ct.c_void_p).value
    except Exception:  # A non-ctypes stand-in or a missing symbol: no address to look up.
        return None


def _dladdr_path(address):
    """File that the dynamic loader mapped `address` from, via POSIX dladdr()."""
    try:
        dladdr = ct.pythonapi.dladdr
    except (AttributeError, OSError):
        return None
    dladdr.restype, dladdr.argtypes = ct.c_int, [ct.c_void_p, ct.POINTER(_DlInfo)]
    info = _DlInfo()
    if not dladdr(address, ct.byref(info)) or not info.dli_fname:
        return None
    return os.fsdecode(info.dli_fname)


def _maps_path(address, maps_text=None):
    """File backing `address` in /proc/self/maps (Linux), or None."""
    if maps_text is None:
        try:
            maps_text = Path("/proc/self/maps").read_text()
        except OSError:
            return None
    for line in maps_text.splitlines():
        fields = line.split(None, 5)
        if len(fields) < 6 or not fields[5].startswith("/"):
            continue
        start, _, end = fields[0].partition("-")
        try:
            if int(start, 16) <= address < int(end, 16):
                return fields[5].strip()
        except ValueError:
            continue
    return None


def loaded_library_path(lib, candidate, symbol="TfLiteVersion"):
    """The real file behind a loaded library, for provenance.

    An existing path resolves through symlinks. A bare soname (what ldconfig's
    find_library returns) is located through the address of `symbol`: dladdr first,
    then /proc/self/maps. Otherwise the candidate is returned unchanged.
    """
    candidate = str(candidate)
    if os.path.exists(candidate):
        return os.path.realpath(candidate)
    if os.path.basename(candidate) == candidate:
        address = _symbol_address(lib, symbol)
        if address:
            found = _dladdr_path(address) or _maps_path(address)
            if found:
                return os.path.realpath(found) if os.path.exists(found) else found
    return candidate


class Interpreter:
    def __init__(self, model_path, num_threads=1):
        num_threads = validate_threads(num_threads)
        xnnpack = os.environ.get("DTR_TFLITE_XNNPACK", "")
        if xnnpack not in ("", "0", "1"):
            raise ValueError(f"DTR_TFLITE_XNNPACK must be 0 or 1, got {xnnpack!r}")
        candidate = resolve_library()
        self.num_threads = num_threads
        self.xnnpack = xnnpack == "1"
        self.lib = _load_library(candidate)
        self.library_path = loaded_library_path(self.lib, candidate)
        self._model = self._options = self._interpreter = self._delegate = None
        self._clear_tensors()
        definitions = {
            "TfLiteVersion": (ct.c_char_p, []),
            "TfLiteModelCreateFromFile": (ct.c_void_p, [ct.c_char_p]),
            "TfLiteModelDelete": (None, [ct.c_void_p]),
            "TfLiteInterpreterOptionsCreate": (ct.c_void_p, []),
            "TfLiteInterpreterOptionsDelete": (None, [ct.c_void_p]),
            "TfLiteInterpreterOptionsSetNumThreads": (None, [ct.c_void_p, ct.c_int32]),
            "TfLiteInterpreterCreate": (ct.c_void_p, [ct.c_void_p, ct.c_void_p]),
            "TfLiteInterpreterDelete": (None, [ct.c_void_p]),
            "TfLiteInterpreterAllocateTensors": (ct.c_int, [ct.c_void_p]),
            "TfLiteInterpreterInvoke": (ct.c_int, [ct.c_void_p]),
            "TfLiteInterpreterGetInputTensorCount": (ct.c_int32, [ct.c_void_p]),
            "TfLiteInterpreterGetOutputTensorCount": (ct.c_int32, [ct.c_void_p]),
            "TfLiteInterpreterGetInputTensor": (ct.c_void_p, [ct.c_void_p, ct.c_int32]),
            "TfLiteInterpreterGetOutputTensor": (ct.c_void_p, [ct.c_void_p, ct.c_int32]),
            "TfLiteTensorType": (ct.c_int, [ct.c_void_p]),
            "TfLiteTensorNumDims": (ct.c_int32, [ct.c_void_p]),
            "TfLiteTensorDim": (ct.c_int32, [ct.c_void_p, ct.c_int32]),
            "TfLiteTensorByteSize": (ct.c_size_t, [ct.c_void_p]),
            "TfLiteTensorQuantizationParams": (Quantization, [ct.c_void_p]),
            "TfLiteTensorCopyFromBuffer": (ct.c_int, [ct.c_void_p, ct.c_void_p, ct.c_size_t]),
            "TfLiteTensorCopyToBuffer": (ct.c_int, [ct.c_void_p, ct.c_void_p, ct.c_size_t]),
        }
        for name, (result, arguments) in definitions.items():
            fn = getattr(self.lib, name)
            fn.restype, fn.argtypes = result, arguments
        self._tensor_data = getattr(self.lib, "TfLiteTensorData", None)
        if self._tensor_data is not None:
            self._tensor_data.restype, self._tensor_data.argtypes = ct.c_void_p, [ct.c_void_p]
        self.version = self.lib.TfLiteVersion().decode()
        try:
            self._model = self.lib.TfLiteModelCreateFromFile(os.fsencode(Path(model_path)))
            self._options = self.lib.TfLiteInterpreterOptionsCreate()
            if not self._model or not self._options:
                raise RuntimeError("Native TFLite could not load model/options")
            self.lib.TfLiteInterpreterOptionsSetNumThreads(self._options, num_threads)
            if self.xnnpack:
                self._add_xnnpack()
            self._interpreter = self.lib.TfLiteInterpreterCreate(self._model, self._options)
            if not self._interpreter:
                raise RuntimeError("Native TFLite could not create interpreter")
        except BaseException:
            self.close()
            raise

    def _add_xnnpack(self):
        if self.version != "2.20.0":
            raise RuntimeError("DTR_TFLITE_XNNPACK requires the TFLite 2.20.0 options ABI")
        definitions = {
            "TfLiteXNNPackDelegateOptionsDefault": (_XNNPackOptions220, []),
            "TfLiteXNNPackDelegateCreate": (ct.c_void_p, [ct.POINTER(_XNNPackOptions220)]),
            "TfLiteXNNPackDelegateDelete": (None, [ct.c_void_p]),
            "TfLiteInterpreterOptionsAddDelegate": (None, [ct.c_void_p, ct.c_void_p]),
        }
        for name, (result, arguments) in definitions.items():
            fn = getattr(self.lib, name, None)
            if fn is None:
                raise RuntimeError(f"DTR_TFLITE_XNNPACK requires native export {name}")
            fn.restype, fn.argtypes = result, arguments
        options = self.lib.TfLiteXNNPackDelegateOptionsDefault()
        options.num_threads = self.num_threads
        self._delegate = self.lib.TfLiteXNNPackDelegateCreate(ct.byref(options))
        if not self._delegate:
            raise RuntimeError("Native TFLite could not create the XNNPACK delegate")
        self.lib.TfLiteInterpreterOptionsAddDelegate(self._options, self._delegate)

    @staticmethod
    def _check(status):
        if status != 0:
            raise RuntimeError(f"Native TFLite operation failed: {status}")

    def _clear_tensors(self):
        self._tensors = []
        self._tensor_layouts = ()
        self._details = []

    def _require_open(self):
        if not self._interpreter:
            raise RuntimeError("Native TFLite interpreter is closed")

    def _require_allocated(self):
        self._require_open()
        if not self._tensor_layouts:
            raise RuntimeError("Native TFLite tensors are not allocated")

    def allocate_tensors(self):
        self._require_open()
        self._clear_tensors()
        self._check(self.lib.TfLiteInterpreterAllocateTensors(self._interpreter))
        if (self.lib.TfLiteInterpreterGetInputTensorCount(self._interpreter) != 1
                or self.lib.TfLiteInterpreterGetOutputTensorCount(self._interpreter) != 1):
            raise ValueError("Native adapter requires exactly one input and one output")
        tensors = [self.lib.TfLiteInterpreterGetInputTensor(self._interpreter, 0),
                   self.lib.TfLiteInterpreterGetOutputTensor(self._interpreter, 0)]
        details = []
        layouts = []
        for index, tensor in enumerate(tensors):
            kind = self.lib.TfLiteTensorType(tensor) if tensor else None
            if kind not in (9, 1):  # kTfLiteInt8, kTfLiteFloat32
                raise ValueError("Native adapter supports INT8 or FP32 tensors only")
            dtype = np.int8 if kind == 9 else np.float32
            rank = self.lib.TfLiteTensorNumDims(tensor)
            if not 1 <= rank <= 4:
                raise ValueError("Invalid tensor rank")
            shape = np.array([self.lib.TfLiteTensorDim(tensor, d) for d in range(rank)])
            quant = self.lib.TfLiteTensorQuantizationParams(tensor)
            nbytes = int(np.prod(shape)) * np.dtype(dtype).itemsize
            if (np.any(shape <= 0) or nbytes != self.lib.TfLiteTensorByteSize(tensor)
                    or (kind == 9 and (not np.isfinite(quant.scale) or quant.scale <= 0))):
                raise ValueError("Invalid tensor shape/quantization")
            details.append(dict(index=index, shape=shape, dtype=dtype,
                                quantization=(quant.scale, quant.zero_point)))
            layouts.append((tuple(map(int, shape)), dtype, ct.c_ubyte * nbytes))
        self._tensors = tensors
        self._details = details
        self._tensor_layouts = tuple(layouts)

    def _tensor_view(self, index):
        """Borrow CPU memory until the next invoke, allocation or close.

        Predictor consumes input views before invoking and obtains output views afterward.
        The view pins the interpreter against GC. The caller must honor the borrow lifetime.
        Public get_tensor still returns an independent array.
        """
        self._require_allocated()
        if self._tensor_data is None:
            return None
        shape, dtype, layout = self._tensor_layouts[index]
        get_tensor = (self.lib.TfLiteInterpreterGetInputTensor if index == 0
                      else self.lib.TfLiteInterpreterGetOutputTensor)
        tensor = get_tensor(self._interpreter, 0)
        if not tensor or self.lib.TfLiteTensorByteSize(tensor) != ct.sizeof(layout):
            raise RuntimeError("Native TFLite tensor storage changed")
        address = self._tensor_data(tensor)
        if not address:
            # CopyFromBuffer/CopyToBuffer use the same data pointer.
            raise RuntimeError("Native TFLite tensor has no CPU buffer")
        storage = layout.from_address(address)
        storage._owner = self
        view = np.ndarray(shape, dtype=dtype, buffer=storage)
        if index == 1:
            view.flags.writeable = False
        return view

    def get_input_details(self):
        self._require_allocated()
        return [self._details[0]]

    def get_output_details(self):
        self._require_allocated()
        return [self._details[1]]

    def set_tensor(self, index, values):
        self._require_allocated()
        shape, dtype, _ = self._tensor_layouts[0]
        if index != 0 or values.dtype != dtype or values.shape != shape:
            raise ValueError("Native input shape/type/index mismatch")
        if not values.flags.c_contiguous:
            values = np.ascontiguousarray(values)
        self._check(self.lib.TfLiteTensorCopyFromBuffer(
            self._tensors[0], values.ctypes.data, values.nbytes,
        ))

    def invoke(self):
        self._require_allocated()
        self._check(self.lib.TfLiteInterpreterInvoke(self._interpreter))

    def get_tensor(self, index):
        self._require_allocated()
        if index != 1:
            raise ValueError("Invalid native output index")
        values = np.empty(self._details[1]["shape"], dtype=self._details[1]["dtype"])
        self._check(self.lib.TfLiteTensorCopyToBuffer(
            self._tensors[1], values.ctypes.data, values.nbytes,
        ))
        return values

    def close(self):
        self._clear_tensors()
        for field, deleter in [("_interpreter", "TfLiteInterpreterDelete"),
                               ("_options", "TfLiteInterpreterOptionsDelete"),
                               ("_delegate", "TfLiteXNNPackDelegateDelete"),
                               ("_model", "TfLiteModelDelete")]:
            pointer = getattr(self, field, None)
            if pointer:
                getattr(self.lib, deleter)(pointer)
                setattr(self, field, None)

    def __del__(self):
        self.close()
