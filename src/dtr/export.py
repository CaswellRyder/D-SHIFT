"""Full-integer export with representative training data and artifact contracts."""

from pathlib import Path

import numpy as np
import tensorflow as tf

from .data import SPLITS, load_rgb, sha256, validate, write_json


def export_int8(model, manifest, config, output, provenance, validation_splits=SPLITS):
    output = Path(output)
    if "train" not in validation_splits:
        raise ValueError("Calibration requires validated training data")
    doc = validate(manifest, config, splits=validation_splits)
    rows = [row for row in doc["samples"] if row["split"] == "train"]
    # Randomize deterministically rather than taking the first class in a sorted manifest.
    rng = np.random.default_rng(config["seed"])
    rng.shuffle(rows)
    rows = rows[: config["calibration_samples"]]
    size = config["student_size"]
    root = Path(manifest).resolve().parent

    def representative():
        for row in rows:
            yield [load_rgb(root / row["path"], size)[None]]

    # Pin TF and freeze resource variables before conversion. Direct SavedModel conversion
    # in TF 2.18/Keras 3 can leave READ_VARIABLE nodes that fail during calibration.
    from tensorflow.python.framework.convert_to_constants import convert_variables_to_constants_v2

    @tf.function(input_signature=[tf.TensorSpec([1, size, size, 3], tf.float32)])
    def serve(x):
        return model(x, training=False)

    frozen = convert_variables_to_constants_v2(serve.get_concrete_function())
    converter = tf.lite.TFLiteConverter.from_concrete_functions([frozen])
    converter.optimizations = [tf.lite.Optimize.DEFAULT]
    converter.representative_dataset = representative
    converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
    converter.inference_input_type = tf.int8
    converter.inference_output_type = tf.int8
    binary = converter.convert()
    interpreter = tf.lite.Interpreter(model_content=binary)
    interpreter.allocate_tensors()
    floats = [
        x["name"]
        for x in interpreter.get_tensor_details()
        if np.issubdtype(x["dtype"], np.floating)
    ]
    if floats:
        raise ValueError(f"Float tensors remain: {floats}")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(binary)
    inp, out = interpreter.get_input_details()[0], interpreter.get_output_details()[0]
    metadata = {
        "task": config["task"],
        "classes": config["classes"],
        "size": size,
        "layout": "NHWC",
        "color": "RGB",
        "pixel_range": [0, 255],
        "resize": "Pillow bilinear stretch",
        "normalization": "embedded 1/255",
        "output": "logits; dequantize then softmax",
        "threshold": config["threshold"],
        "threshold_status": "provisional; tune on validation recordings",
        "input_quantization": list(inp["quantization"]),
        "output_quantization": list(out["quantization"]),
        "sha256": sha256(output),
        "bytes": len(binary),
        "calibration_samples": len(rows),
        "calibration_split": "train",
        "integer_only_verified": True,
        "synthetic_training": doc["synthetic"],
        "deployment_approved": False,
        "pi_zero_verified": False,
        "training": provenance,
    }
    write_json(output.with_suffix(".json"), metadata)
    return metadata


def export_student_tflite(
    model, output, *, tensor_dtype="float32", dynamic_batch=True, representative_images=None,
):
    """Fold and export v2 inference with real dynamic batches and named output metadata.

    For INT8, supply a callable yielding individual preprocessed HWC training RGB
    images in [0, 255]. The caller owns the dataset and split checks.
    """
    from tensorflow.python.framework.convert_to_constants import convert_variables_to_constants_v2

    from .models import fuse_student_v2

    if tensor_dtype not in ("float32", "int8"):
        raise ValueError("Expected float32 or int8 tensor dtype")
    integer = tensor_dtype == "int8"
    if integer != (representative_images is not None):
        raise ValueError("Representative images are required for INT8 and unused for float32")
    if integer and not callable(representative_images):
        raise ValueError("Representative images must be supplied by a callable")

    folded = fuse_student_v2(model)
    dimensions = tuple(folded.input_shape[1:])

    @tf.function(input_signature=[tf.TensorSpec((None if dynamic_batch else 1, *dimensions),
                                                tf.float32)])
    def serve(rgb):
        return folded(rgb, training=False)

    frozen = convert_variables_to_constants_v2(serve.get_concrete_function())
    converter = tf.lite.TFLiteConverter.from_concrete_functions([frozen])
    if integer:
        def representative():
            count = 0
            for image in representative_images():
                rgb = np.asarray(image, dtype=np.float32)
                if (rgb.shape != dimensions or not np.isfinite(rgb).all()
                        or rgb.min() < 0 or rgb.max() > 255):
                    raise ValueError("Expected resized HWC representative RGB values in [0, 255]")
                yield [rgb[None]]
                count += 1
            if not count:
                raise ValueError("At least one representative image is required")

        converter.optimizations = [tf.lite.Optimize.DEFAULT]
        converter.representative_dataset = representative
        converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
        converter.inference_input_type = tf.int8
        converter.inference_output_type = tf.int8
    else:
        converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS]

    binary = converter.convert()
    interpreter = tf.lite.Interpreter(model_content=binary, num_threads=1)
    interpreter.allocate_tensors()
    if integer and any(np.issubdtype(t["dtype"], np.floating)
                       for t in interpreter.get_tensor_details()):
        raise ValueError("Float tensors remain in the INT8 student")

    def describe(tensor):
        return dict(index=int(tensor["index"]), dtype=np.dtype(tensor["dtype"]).name,
                    shape_signature=tensor["shape_signature"].tolist(),
                    quantization=list(tensor["quantization"]))

    inp, = interpreter.get_input_details()
    outputs = {name: describe(tensor) for name, tensor in
               zip(folded.output_names, interpreter.get_output_details(), strict=True)}
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(binary)
    return dict(bytes=len(binary), sha256=sha256(output), tensor_dtype=tensor_dtype,
                dynamic_batch=dynamic_batch, size=dimensions[0], layout="NHWC", color="RGB",
                pixel_range=[0, 255], normalization="1/255 absorbed into stem weights",
                input=describe(inp), outputs=outputs, integer_only_verified=integer,
                deployment_approved=False)
