import hashlib
import json

import numpy as np
import pytest

from dtr import localizer
from dtr.localizer import (
    GROUPS,
    STRIDE,
    LocalizerPredictor,
    build_localizer,
    decode_localizer_outputs,
    export_localizer_tflite,
    localizer_macs,
    padded_crop_box,
    resize_localizer_input,
)


def blank_grid():
    result = np.zeros((30, 40, 8), np.float32)
    result[..., :4] = -20.0
    return result


def set_peak(grid, row, col, logit, group=0, box=(0.5, 0.5, 0.15, 0.15)):
    grid[row, col, group] = logit
    grid[row, col, 4:] = box


@pytest.mark.parametrize("height,width", [(120, 160), (160, 224), (168, 224), (240, 320)])
def test_grid_shape_and_dynamic_keras_batch(height, width):
    model = build_localizer((height, width))
    assert model.output_shape == (None, height // 4, width // 4, 8)
    values = model(np.full((2, height, width, 3), 127, np.float32), training=False).numpy()
    assert values.shape == (2, height // 4, width // 4, 8)
    assert np.all(np.isfinite(values))
    assert np.all((values[..., 4:] > 0) & (values[..., 4:] < 1))


def test_model_size_and_exact_macs():
    model = build_localizer()
    assert model.count_params() == 34_000
    assert localizer_macs(model) == 8_510_560
    with pytest.raises(ValueError, match="multiples of eight"):
        build_localizer((119, 160))


def test_decode_maps_offsets_and_normalized_size_to_rectangular_frame():
    grid = blank_grid()
    set_peak(grid, 10, 20, 2.0, 2, (0.25, 0.75, 0.125, 0.125))
    proposal, = decode_localizer_outputs(grid[None], (240, 320))
    assert proposal["box"] == pytest.approx([142, 71, 182, 101])
    assert proposal["crop_box"] == [138, 67, 186, 105]
    assert proposal["area"] == pytest.approx(1200)
    assert proposal["group"] == "orange_goal"
    assert proposal["color_group"] == 0
    assert proposal["proposal_source"] == "fcn_localizer"
    assert proposal["proposal_score"] == pytest.approx(1 / (1 + np.exp(-2)))
    original, = decode_localizer_outputs(grid, (640, 640))
    assert original["box"] == pytest.approx([284, 189.333333, 364, 269.333333])


def test_peaks_nms_class_groups_and_budget():
    grid = blank_grid()
    sizes = (0.5, 0.5, 0.4, 0.4)
    set_peak(grid, 12, 12, 6, 0, sizes)
    set_peak(grid, 12, 13, 5, 0, sizes)
    set_peak(grid, 12, 14, 5.5, 0, sizes)
    set_peak(grid, 12, 14, 3, 1, sizes)
    set_peak(grid, 20, 30, 2, 3)
    set_peak(grid, 28, 1, -4, 2)
    got = decode_localizer_outputs(grid, (240, 320))
    assert [p["group"] for p in got] == [GROUPS[0], GROUPS[1], GROUPS[3]]
    assert decode_localizer_outputs(grid, (240, 320), limit=2) == got[:2]
    assert decode_localizer_outputs(grid, (240, 320), groups=GROUPS[2:], limit=1) == got[2:]
    assert len(decode_localizer_outputs(grid, (240, 320), nms_iou=0.99)) == 4


def test_border_clipping_and_invalid_or_empty_input():
    grid = blank_grid()
    set_peak(grid, 0, 0, 5, box=(0, 0, 0.2, 0.2))
    set_peak(grid, 29, 39, 6, box=(1, 1, 0.2, 0.2))
    set_peak(grid, 13, 13, 10, box=(0, 0, np.nan, 1))
    set_peak(grid, 20, 20, 11, box=(0.5, 0.5, 0, 1))
    got = decode_localizer_outputs(grid, (240, 320))
    assert len(got) == 2
    assert got[0]["box"] == pytest.approx([288, 216, 320, 240])
    assert got[1]["box"] == pytest.approx([0, 0, 32, 24])
    assert got[0]["crop_box"][2:] == [320, 240]
    assert got[1]["crop_box"][:2] == [0, 0]
    assert padded_crop_box([11.4, 21.3, 111.4, 51.3], (60, 118)) == [0, 9, 118, 60]
    assert not decode_localizer_outputs(grid, (240, 320), limit=0)
    assert not decode_localizer_outputs(blank_grid(), (240, 320))
    with pytest.raises(ValueError, match="localizer output"):
        decode_localizer_outputs(np.stack([grid, grid]), (240, 320))
    with pytest.raises(ValueError, match="RGB uint8"):
        resize_localizer_input(np.ones((240, 320, 3), np.float32))


def test_infinite_heatmap_logits_saturate_and_nan_is_ignored():
    grid = blank_grid()
    set_peak(grid, 5, 3, np.inf)
    set_peak(grid, 5, 4, 5)
    set_peak(grid, 5, 2, np.nan)
    set_peak(grid, 25, 32, -np.inf)
    (proposal,) = decode_localizer_outputs(grid, (240, 320))
    assert proposal["proposal_score"] == 1.0
    assert proposal["box"] == pytest.approx([4, 26, 52, 62])
    logits = grid[..., :4]
    logits[logits == -20] = -np.inf
    assert decode_localizer_outputs(grid, (240, 320), threshold=1e-37) == [proposal]


def localizer_metadata(path, *, hw=(24, 32), **overrides):
    return {
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "task": "localizer",
        "groups": list(GROUPS),
        "stride": STRIDE,
        "input_hw": list(hw),
        "deployment_approved": True,
        **overrides,
    }


@pytest.mark.parametrize("updates, allow_unvalidated, problem", [
    ({"deployment_approved": False}, False, "Unvalidated localizer"),
    ({"deployment_approved": "true"}, False, "Unvalidated localizer"),
    ({"sha256": "bad"}, False, "checksum"),
    ({"sha256": "bad"}, True, "checksum"),
    ({"task": "goal"}, False, "task, groups and stride"),
    ({"groups": list(reversed(GROUPS))}, True, "task, groups and stride"),
    ({"stride": 8}, False, "task, groups and stride"),
    ({"input_hw": [24, 0]}, False, "input_hw"),
])
def test_rejects_invalid_sidecar_before_loading(tmp_path, monkeypatch, updates, allow_unvalidated,
                                                problem):
    path = tmp_path / "candidate.tflite"
    path.write_bytes(b"Interpreter must never see these bytes")
    path.with_suffix(".json").write_text(json.dumps(localizer_metadata(path, **updates)))
    monkeypatch.setattr(localizer, "_load_interpreter", lambda: pytest.fail("loaded interpreter"))
    with pytest.raises(ValueError, match=problem):
        LocalizerPredictor(path, allow_unvalidated=allow_unvalidated)


@pytest.mark.parametrize("integer,dynamic", [(False, False), (False, True), (True, False)])
def test_tflite_export_and_predictor(tmp_path, monkeypatch, integer, dynamic):
    import tensorflow as tf

    monkeypatch.delenv("DTR_TFLITE_LIBRARY", raising=False)
    tf.keras.utils.set_random_seed(42)
    hw = (24, 32)
    rng = np.random.default_rng(42)
    samples = rng.integers(0, 256, size=(12, *hw, 3), dtype=np.uint8)
    model = build_localizer(hw)
    stem_bn = model.get_layer("stem_bn")
    stem_bn.moving_mean.assign(rng.uniform(-0.2, 0.2, stem_bn.moving_mean.shape))
    stem_bn.moving_variance.assign(rng.uniform(0.7, 1.3, stem_bn.moving_variance.shape))
    expected = model(samples[:2], training=False).numpy()
    binary = export_localizer_tflite(
        model, representative_images=(lambda: iter(samples)) if integer else None,
        batch_size=None if dynamic else 1,
    )
    path = tmp_path / "candidate.tflite"
    path.write_bytes(binary)
    sidecar = path.with_suffix(".json")
    if integer:
        with pytest.raises(ValueError, match="Localizer metadata is required"):
            LocalizerPredictor(path, num_threads=1)
        predictor = LocalizerPredictor(path, num_threads=1, allow_unvalidated=True)
    elif dynamic:
        sidecar.write_text(json.dumps(localizer_metadata(path, deployment_approved=False)))
        predictor = LocalizerPredictor(path, num_threads=1, allow_unvalidated=True)
    else:
        sidecar.write_text(json.dumps(localizer_metadata(path, hw=(24, 40))))
        with pytest.raises(ValueError, match="input shape does not match metadata"):
            LocalizerPredictor(path, num_threads=1)
        sidecar.write_text(json.dumps(localizer_metadata(path)))
        predictor = LocalizerPredictor(path, num_threads=1)
    assert predictor.input_hw == hw
    interpreter = predictor.interpreter
    ops = {entry["op_name"] for entry in interpreter._get_ops_details()}
    assert not (ops & {"MUL", "FlexConv2D", "CUSTOM"})
    if integer:
        assert predictor.input["dtype"] == np.int8
        assert not any(np.issubdtype(t["dtype"], np.floating)
                       for t in interpreter.get_tensor_details())
    got = [predictor.predict_grid(image) for image in samples[:2]]
    np.testing.assert_allclose(got, expected, atol=0.06 if integer else 1e-5)
    if dynamic:
        index = predictor.input["index"]
        interpreter.resize_tensor_input(index, (2, *hw, 3), strict=True)
        interpreter.allocate_tensors()
        interpreter.set_tensor(index, samples[:2].astype(np.float32))
        interpreter.invoke()
        raw = interpreter.get_tensor(predictor.output["index"])
        assert raw.shape == (2, *expected.shape[1:])
        np.testing.assert_allclose(raw[..., :4], expected[..., :4], atol=1e-5)
