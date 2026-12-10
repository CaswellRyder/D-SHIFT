import numpy as np
import pytest
import tensorflow as tf
from keras import layers
from keras.utils import set_random_seed

from dtr.export import export_student_tflite
from dtr.models import apply_temperature, fuse_student_v2, student_v2


@pytest.mark.parametrize(
    ("size", "head", "aux_box", "features"),
    [(48, "dual_pool", True, 256), (64, "avg", False, 128), (80, "dual_pool", False, 256)],
)
def test_student_v2_folding(size, head, aux_box, features):
    set_random_seed(81)
    rng = np.random.default_rng(81)
    model = student_v2(7, size, head=head, aux_box=aux_box)
    for layer in model.layers:
        if isinstance(layer, layers.BatchNormalization):
            width = int(layer.gamma.shape[0])
            layer.set_weights([
                rng.uniform(0.6, 1.4, width),
                rng.normal(0, 0.2, width),
                rng.normal(0, 0.2, width),
                rng.uniform(0.5, 1.4, width),
            ])
    images = rng.uniform(0, 255, (4, size, size, 3)).astype(np.float32)
    fused = fuse_student_v2(model)
    assert fused.get_layer("spatial_features").output.shape[-1] == features
    assert not any(isinstance(layer, (layers.BatchNormalization, layers.Rescaling, layers.Add))
                   for layer in fused.layers)
    assert sum(isinstance(layer, layers.Conv2D) for layer in fused.layers) == 4
    assert fused.get_layer("context").filters == 32
    assert fused.get_layer("context").kernel_size == (3, 3)
    fused_outputs = fused(images, training=False)
    changed = apply_temperature(fused, 2.3)(images, training=False)
    reference = model(images, training=False)
    if aux_box:
        np.testing.assert_allclose(fused_outputs[1], reference[1], rtol=0, atol=1e-5)
        np.testing.assert_array_equal(changed[1], fused_outputs[1])
        fused_outputs, reference, changed = fused_outputs[0], reference[0], changed[0]
    np.testing.assert_allclose(fused_outputs, reference, rtol=0, atol=1e-5)
    np.testing.assert_allclose(changed, fused_outputs / 2.3, rtol=0, atol=1e-6)
    copied, original = fuse_student_v2(fused)(images), fused(images)
    if aux_box:
        for copy, value in zip(copied, original, strict=True):
            np.testing.assert_array_equal(copy, value)
    else:
        np.testing.assert_array_equal(copied, original)


@pytest.mark.parametrize("temperature", [0, -1, np.nan, np.inf])
def test_invalid_temperature(temperature):
    with pytest.raises(ValueError, match="finite and positive"):
        apply_temperature(student_v2(3), temperature)


@pytest.mark.parametrize("tensor_dtype", ["float32", "int8"])
def test_dynamic_tflite_batches_and_outputs(tmp_path, tensor_dtype):
    # Both outputs have width four to ensure the mapping is semantic, not shape-based.
    set_random_seed(17)
    model = student_v2(4, 48, aux_box=True)
    rng = np.random.default_rng(17)
    calibration = rng.integers(0, 256, (48, 48, 48, 3), dtype=np.uint8)
    images = calibration[12:16].astype(np.float32)
    output = tmp_path / "student.tflite"
    metadata = export_student_tflite(
        model, output, tensor_dtype=tensor_dtype,
        representative_images=(lambda: iter(calibration)) if tensor_dtype == "int8" else None,
    )
    interpreter = tf.lite.Interpreter(model_path=str(output), num_threads=1)
    inp, = interpreter.get_input_details()
    assert inp["shape_signature"].tolist() == [-1, 48, 48, 3]
    assert inp["dtype"] == np.dtype(tensor_dtype)
    assert metadata["integer_only_verified"] == (tensor_dtype == "int8")
    ops = {op["op_name"] for op in interpreter._get_ops_details()}
    assert {"CONV_2D", "FULLY_CONNECTED", "AVERAGE_POOL_2D", "MAX_POOL_2D"} <= ops
    assert not {"ADD", "MUL", "DEQUANTIZE"} & ops

    def invoke(batch):
        interpreter.resize_tensor_input(inp["index"], batch.shape, strict=True)
        interpreter.allocate_tensors()
        scale, zero = inp["quantization"]
        if scale:
            batch = np.clip(np.rint(batch / scale + zero), -128, 127).astype(np.int8)
        interpreter.set_tensor(inp["index"], batch)
        interpreter.invoke()
        result = []
        for name in ("classifier", "box_deltas"):
            info = metadata["outputs"][name]
            scale, zero = info["quantization"]
            value = interpreter.get_tensor(info["index"])
            result.append((value.astype(np.float32) - zero) * scale if scale else value)
        return result

    singles = [invoke(image[None]) for image in images]
    batched = invoke(images)
    reference = model(images, training=False)
    for i, name in enumerate(("classifier", "box_deltas")):
        assert metadata["outputs"][name]["shape_signature"] == [-1, 4]
        np.testing.assert_allclose(
            batched[i], np.concatenate([single[i] for single in singles]), atol=1e-6, rtol=0,
        )
        tolerance = 1e-5 if tensor_dtype == "float32" else 0.045
        np.testing.assert_allclose(batched[i], reference[i], rtol=0, atol=tolerance)
