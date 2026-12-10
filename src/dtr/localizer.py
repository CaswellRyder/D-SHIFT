"""Stride-four full-frame target proposals for the frozen crop classifiers."""

import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from .runtime import _load_interpreter, quantize, resolve_tflite_threads
from .tracking import iou

GROUPS = ("green_balloon", "purple_balloon", "orange_goal", "yellow_goal")
STRIDE = 4
INPUT_HW = (120, 160)
DEFAULT_SCORE = 0.20
DEFAULT_NMS_IOU = 0.60


def build_localizer(input_hw=INPUT_HW, *, batch_size=None):
    """Build an RGB [0,255] Keras model with four logits and four sigmoid box values."""
    import keras
    from keras import layers as L

    height, width = input_hw
    if min(height, width) < 16 or height % 8 or width % 8:
        raise ValueError("Input height and width must be multiples of eight, at least 16")

    def conv(x, channels, kernel, stride, name):
        x = L.Conv2D(channels, kernel, strides=stride, padding="same", use_bias=False,
                     name=name)(x)
        x = L.BatchNormalization(name=name + "_bn")(x)
        return L.ReLU(max_value=6, name=name + "_relu")(x)

    def separable(x, channels, stride, name, residual=False):
        y = L.DepthwiseConv2D(3, strides=stride, padding="same", use_bias=False,
                              name=name + "_dw")(x)
        y = L.BatchNormalization(name=name + "_dw_bn")(y)
        y = L.ReLU(max_value=6, name=name + "_dw_relu")(y)
        y = L.Conv2D(channels, 1, use_bias=False, name=name + "_pw")(y)
        y = L.BatchNormalization(name=name + "_pw_bn")(y)
        if residual:
            y = L.Add(name=name + "_add")([x, y])
        return L.ReLU(max_value=6, name=name + "_relu")(y)

    def fuse(coarse, lateral, channels, name):
        coarse = conv(coarse, channels, 1, 1, name + "_projection")
        coarse = L.UpSampling2D(2, name=name + "_upsample")(coarse)
        extra_h = coarse.shape[1] - lateral.shape[1]
        extra_w = coarse.shape[2] - lateral.shape[2]
        if extra_h or extra_w:
            coarse = L.Cropping2D(((0, extra_h), (0, extra_w)), name=name + "_trim")(coarse)
        return L.Add(name=name + "_fusion")([coarse, lateral])

    image = L.Input((height, width, 3), batch_size=batch_size, name="rgb")
    x = L.Rescaling(1 / 255.0, name="pixel_scale")(image)
    x = conv(x, 16, 3, 2, "stem")
    fine = separable(x, 24, 2, "stride4")
    fine = separable(fine, 24, 1, "fine_context", residual=True)
    medium = separable(fine, 48, 2, "stride8")
    medium = separable(medium, 48, 1, "medium_context", residual=True)
    coarse = separable(medium, 80, 2, "stride16")
    coarse = separable(coarse, 80, 1, "coarse_context1", residual=True)
    coarse = separable(coarse, 80, 1, "coarse_context2", residual=True)
    medium = fuse(coarse, medium, 48, "neck8")
    fine = fuse(medium, fine, 24, "neck4")
    features = separable(fine, 32, 1, "head_context")
    heatmap = L.Conv2D(4, 1, bias_initializer=keras.initializers.Constant(-2.19),
                       name="heatmap_logits")(features)
    raw_boxes = L.Conv2D(4, 1, bias_initializer=keras.initializers.Constant([0, 0, -3, -3]),
                         name="box_logits")(features)
    boxes = L.Activation("sigmoid", name="box_values")(raw_boxes)
    output = L.Concatenate(name="localizer_grid")([heatmap, boxes])
    return keras.Model(image, output, name="tiny_fpn_localizer")


def localizer_macs(model):
    """Count exact inference convolution MACs per image, excluding bias and elementwise ops."""
    from keras import layers as L

    total = 0
    for layer in model.layers:
        if isinstance(layer, (L.Conv2D, L.DepthwiseConv2D)):
            height, width = layer.output.shape[1:3]
            total += height * width * int(np.prod(layer.kernel.shape))
    return total


def resize_localizer_input(rgb, input_hw=INPUT_HW):
    if (rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8
            or min(rgb.shape[:2]) == 0):
        raise ValueError("Expected a nonempty HWC RGB uint8 frame")
    height, width = input_hw
    if rgb.shape[:2] == input_hw:
        return rgb
    return cv2.resize(rgb, (width, height), interpolation=cv2.INTER_AREA)


def _sigmoid(values):
    return 1.0 / (1.0 + np.exp(-np.clip(values, -80, 80)))


def padded_crop_box(box, frame_hw, padding=0.12):
    """Round the visible box outward for slicing, then add bounded long-side padding."""
    height, width = frame_hw
    x1, y1, x2, y2 = box
    pad = int(max(x2 - x1, y2 - y1) * padding)
    return [max(0, int(np.floor(x1)) - pad), max(0, int(np.floor(y1)) - pad),
            min(width, int(np.ceil(x2)) + pad), min(height, int(np.ceil(y2)) + pad)]


def decode_localizer_outputs(
    output, frame_hw, *, threshold=DEFAULT_SCORE, nms_iou=DEFAULT_NMS_IOU, limit=12,
    groups=GROUPS,
):
    """Return score-ranked proposals in source-frame pixel coordinates.

    Input is H×W×8 (optionally with a leading singleton batch). The first four
    channels are heatmap logits. The rest are (ox, oy, bw, bh) in [0,1].
    Overlapping same-group boxes are suppressed. Groups are filtered before the budget.
    Color group uses the phase-local 0/1 convention used by HSV proposals.
    """
    grid = np.asarray(output, dtype=np.float32)
    if grid.ndim == 4 and grid.shape[0] == 1:
        grid = grid[0]
    if grid.ndim != 3 or grid.shape[2] != 8 or min(grid.shape[:2]) == 0:
        raise ValueError("Expected one nonempty H×W×8 localizer output")
    height, width = frame_hw
    if min(height, width) <= 0 or not 0 < threshold <= 1 or not 0 < nms_iou <= 1:
        raise ValueError("Invalid frame size, threshold or NMS IoU")
    if isinstance(limit, bool) or not isinstance(limit, int) or limit < 0:
        raise ValueError("Limit must be a nonnegative integer")
    enabled = [GROUPS.index(group) for group in dict.fromkeys(groups)]
    if not limit or not enabled:
        return []

    gh, gw = grid.shape[:2]
    logits = grid[..., :4]
    # Saturate positive infinity and exclude NaN and negative infinity before dilation.
    scores = np.where(np.isnan(logits) | np.isneginf(logits), -1.0, _sigmoid(logits))
    maxima = cv2.dilate(scores, np.ones((3, 3), dtype=np.uint8))
    is_peak = (scores >= threshold) & (scores == maxima)
    y, x, g = np.nonzero(is_peak[..., enabled])
    g = np.asarray(enabled)[g]
    selected = []
    for index in np.argsort(-scores[y, x, g], kind="stable"):
        row, col, group = y[index], x[index], g[index]
        offsets = grid[row, col, 4:]
        if not np.isfinite(offsets).all():
            continue
        ox, oy, bw, bh = np.clip(offsets, 0, 1)
        cx, cy = (col + ox) * width / gw, (row + oy) * height / gh
        dx, dy = bw * width / 2, bh * height / 2
        box = [float(max(0, cx - dx)), float(max(0, cy - dy)),
               float(min(width, cx + dx)), float(min(height, cy + dy))]
        area = (box[2] - box[0]) * (box[3] - box[1])
        if area <= 0:
            continue
        label = GROUPS[group]
        if any(p["group"] == label and iou(p["box"], box) > nms_iou for p in selected):
            continue
        selected.append(dict(box=box, crop_box=padded_crop_box(box, frame_hw), area=area,
                             color_group=int(group % 2), group=label,
                             proposal_score=float(scores[row, col, group]),
                             proposal_source="fcn_localizer"))
        if len(selected) == limit:
            break
    return selected


def export_localizer_tflite(model, *, representative_images=None, batch_size=1):
    """Export one packed logits tensor. The predictor applies sigmoid to box logits.

    Packing logits keeps INT8 box size precision proportional to width/height,
    including far targets. The first convolution absorbs the input rescaling.
    A callable yielding resized training RGB images enables full-integer export.
    """
    import keras
    import tensorflow as tf
    from tensorflow.python.framework.convert_to_constants import convert_variables_to_constants_v2

    height, width = model.input_shape[1:3]
    logits = keras.layers.Concatenate()([
        model.get_layer("heatmap_logits").output, model.get_layer("box_logits").output,
    ])
    raw = keras.Model(model.input, logits)

    def clone(layer):
        if layer.name == "pixel_scale":
            return keras.layers.Activation("linear", name=layer.name)
        return layer.__class__.from_config(layer.get_config())

    folded = keras.models.clone_model(raw, clone_function=clone)
    folded.set_weights(raw.get_weights())
    stem = folded.get_layer("stem")
    # Supplying one weight intentionally requires a bias-free stem.
    stem.set_weights([stem.get_weights()[0] / 255.0])

    @tf.function(input_signature=[tf.TensorSpec((batch_size, height, width, 3), tf.float32)])
    def serve(rgb):
        return folded(rgb, training=False)

    frozen = convert_variables_to_constants_v2(serve.get_concrete_function())
    converter = tf.lite.TFLiteConverter.from_concrete_functions([frozen])
    converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS]
    if representative_images is not None:
        if batch_size not in (1, None):
            raise ValueError("Integer calibration uses one frame at a time")

        def representative():
            for image in representative_images():
                if image.shape != (height, width, 3) or image.dtype != np.uint8:
                    raise ValueError("Representative images must be resized RGB uint8")
                yield [image[None].astype(np.float32)]

        converter.optimizations = [tf.lite.Optimize.DEFAULT]
        converter.representative_dataset = representative
        converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
        converter.inference_input_type = tf.int8
        converter.inference_output_type = tf.int8
    return converter.convert()


def _verified_localizer_input_hw(path, allow_unvalidated):
    try:
        metadata = json.loads(path.with_suffix(".json").read_text())
    except FileNotFoundError:
        if allow_unvalidated:
            return None
        raise ValueError(
            "Localizer metadata is required; enable allow_unvalidated for research checkpoints"
        ) from None
    if not isinstance(metadata, dict):
        raise ValueError("Invalid localizer metadata")
    if hashlib.sha256(path.read_bytes()).hexdigest() != metadata.get("sha256"):
        raise ValueError("Localizer model checksum does not match metadata")
    if not allow_unvalidated and metadata.get("deployment_approved") is not True:
        raise ValueError("Unvalidated localizer model; enable allow_unvalidated for testing")
    if (metadata.get("task") != "localizer" or metadata.get("groups") != list(GROUPS)
            or type(metadata.get("stride")) is not int or metadata["stride"] != STRIDE):
        raise ValueError("Localizer metadata must match the task, groups and stride")
    input_hw = metadata.get("input_hw")
    if (not isinstance(input_hw, list) or len(input_hw) != 2
            or any(type(dim) is not int or dim <= 0 or dim % STRIDE for dim in input_hw)):
        raise ValueError("Invalid localizer metadata input_hw")
    return tuple(input_hw)


class LocalizerPredictor:
    """Single-owner batch-one TFLite localizer with a reusable input buffer.

    The sibling .json declares sha256, task, groups, stride, input_hw and deployment_approved.
    Research callers can pass allow_unvalidated=True to use an unapproved or bare checkpoint.
    Any sidecar present must still match the model and localizer contract.
    """

    def __init__(self, model_path, *, allow_unvalidated=False, num_threads=None):
        self.num_threads = resolve_tflite_threads(num_threads)
        path = Path(model_path)
        expected_hw = _verified_localizer_input_hw(path, allow_unvalidated)
        Interpreter, self.backend = _load_interpreter()
        self.interpreter = Interpreter(model_path=str(path), num_threads=self.num_threads)
        self.interpreter.allocate_tensors()
        inputs = self.interpreter.get_input_details()
        outputs = self.interpreter.get_output_details()
        if len(inputs) != 1 or len(outputs) != 1:
            raise ValueError("Expected one localizer input and one packed output")
        self.input = inputs[0]
        self.output = outputs[0]
        if len(self.input["shape"]) != 4:
            raise ValueError("Unexpected localizer input rank")
        batch, height, width, channels = self.input["shape"]
        self.input_hw = (int(height), int(width))
        if expected_hw is not None and self.input_hw != expected_hw:
            raise ValueError("Localizer model input shape does not match metadata input_hw")
        expected = (1, height // STRIDE, width // STRIDE, 8)
        if (batch != 1 or channels != 3 or min(height, width) <= 0
                or height % STRIDE or width % STRIDE or tuple(self.output["shape"]) != expected
                or self.input["dtype"] != self.output["dtype"]
                or self.input["dtype"] not in (np.float32, np.int8)):
            raise ValueError("Unexpected localizer tensor layout or dtype")
        self._buffer = np.empty((1, height, width, 3), dtype=self.input["dtype"])
        self._lut = None
        if self.input["dtype"] == np.int8:
            self._lut = quantize(np.arange(256, dtype=np.float32), *self.input["quantization"])

    def prepare(self, rgb):
        """Write one resized image into the interpreter."""
        resized = resize_localizer_input(rgb, self.input_hw)
        if self._lut is None:
            np.copyto(self._buffer[0], resized)
        else:
            np.take(self._lut, resized, out=self._buffer[0], mode="clip")
        self.interpreter.set_tensor(self.input["index"], self._buffer)

    def invoke(self):
        """Invoke a prepared tensor and return the canonical grid (with sigmoid boxes)."""
        self.interpreter.invoke()
        grid = self.interpreter.get_tensor(self.output["index"])[0]
        if self.output["dtype"] == np.int8:
            scale, zero = self.output["quantization"]
            grid = (grid.astype(np.float32) - zero) * scale
        grid[..., 4:] = _sigmoid(grid[..., 4:])
        return grid

    def predict_grid(self, rgb):
        self.prepare(rgb)
        return self.invoke()

    def predict(self, rgb, **decode_options):
        return decode_localizer_outputs(self.predict_grid(rgb), rgb.shape[:2], **decode_options)
