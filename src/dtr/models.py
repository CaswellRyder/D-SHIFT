"""Native Keras implementation of MobileNetV4-Conv-Small, width 1.0.

Block topology follows Google Model Garden and timm 1.0.15 (Apache-2.0).
Symmetric padding and BN epsilon match the selected timm checkpoint exactly.
All models consume NHWC RGB float32 values in [0, 255]; normalization is embedded.
"""

import keras
import numpy as np
from keras import layers as L

CHECKPOINT = "mobilenetv4_conv_small.e2400_r224_in1k"
MEAN = (0.485, 0.456, 0.406)
STD = (0.229, 0.224, 0.225)


def lname(name):
    return name.replace(".", "__")


def conv(x, channels, kernel, stride, name, depthwise=False):
    if kernel > 1:
        x = L.ZeroPadding2D(kernel // 2, name=lname(name + ".pad"))(x)
    opts = dict(
        kernel_size=kernel, strides=stride, padding="valid", use_bias=False, name=lname(name)
    )
    if depthwise:
        return L.DepthwiseConv2D(**opts)(x)
    return L.Conv2D(channels, **opts)(x)


def bn(x, name, activation=True):
    x = L.BatchNormalization(epsilon=1e-5, momentum=0.9, name=lname(name))(x)
    return L.ReLU(name=lname(name + ".act"))(x) if activation else x


def cna(x, channels, kernel, stride, name, depthwise=False, activation=True):
    x = conv(x, channels, kernel, stride, name + ".conv", depthwise)
    return bn(x, name + ".bn", activation)


def uib(x, channels, start, middle, stride, expansion, name):
    shortcut = x
    incoming = int(x.shape[-1])
    if start:
        x = cna(
            x,
            incoming,
            start,
            stride if not middle else 1,
            name + ".dw_start",
            depthwise=True,
            activation=False,
        )
    expanded = int(incoming * expansion + 4) // 8 * 8
    x = cna(x, expanded, 1, 1, name + ".pw_exp")
    if middle:
        x = cna(x, expanded, middle, stride, name + ".dw_mid", depthwise=True)
    x = cna(x, channels, 1, 1, name + ".pw_proj", activation=False)
    if stride == 1 and incoming == channels:
        x = L.Add(name=lname(name + ".residual"))([shortcut, x])
    return x


def teacher(num_classes=1000, size=96):
    if size < 32 or num_classes < 2:
        raise ValueError("Teacher requires size >= 32 and at least two classes")
    inputs = keras.Input((size, size, 3), name="rgb_0_255")
    x = L.Rescaling(
        scale=[1 / (255 * s) for s in STD],
        offset=[-m / s for m, s in zip(MEAN, STD)],
        name="imagenet_normalization",
    )(inputs)
    x = bn(conv(x, 32, 3, 2, "conv_stem"), "bn1")
    for stage, specs in enumerate([[(32, 3, 2), (32, 1, 1)], [(96, 3, 2), (64, 1, 1)]]):
        for block, (ch, k, stride) in enumerate(specs):
            p = f"blocks.{stage}.{block}"
            x = bn(conv(x, ch, k, stride, p + ".conv"), p + ".bn1")
    for stage, specs in [
        (2, [(96, 5, 5, 2, 3)] + [(96, 0, 3, 1, 2)] * 4 + [(96, 3, 0, 1, 4)]),
        (
            3,
            [
                (128, 3, 3, 2, 6),
                (128, 5, 5, 1, 4),
                (128, 0, 5, 1, 4),
                (128, 0, 5, 1, 3),
                (128, 0, 3, 1, 4),
                (128, 0, 3, 1, 4),
            ],
        ),
    ]:
        for block, args in enumerate(specs):
            x = uib(x, *args, name=f"blocks.{stage}.{block}")
    x = bn(conv(x, 960, 1, 1, "blocks.4.0.conv"), "blocks.4.0.bn1")
    x = L.GlobalAveragePooling2D(keepdims=True, name="global_pool")(x)
    x = bn(conv(x, 1280, 1, 1, "conv_head"), "norm_head")
    x = L.Flatten(name="flatten")(x)
    logits = L.Dense(num_classes, name="classifier")(x)
    return keras.Model(inputs, logits, name="mobilenetv4_conv_small")


def student(num_classes, size=64):
    inputs = keras.Input((size, size, 3), name="rgb_0_255")
    x = L.Rescaling(1 / 255.0, name="normalize")(inputs)
    for channels in (8, 16, 32):
        x = L.Conv2D(
            channels, 3, strides=2, padding="same", activation="relu", name=f"conv_{channels}"
        )(x)
    x = L.GlobalAveragePooling2D(name="pool")(x)
    return keras.Model(inputs, L.Dense(num_classes, name="classifier")(x), name="tiny_student")


def research_student(num_classes, size=64, variant="tiny"):
    """Controlled crop ablations; not a new MobileNet or a deployment default.

    spatial: preserve a 2x2 layout rather than average all locations together.
    context: also add a 3x3 convolution at stride eight (RF 15 -> 31 pixels).
    separable_context: same spatial extent with depthwise + pointwise filtering.
    All retain the original input contract and inexpensive three-layer stem.
    """
    if variant not in ("tiny", "spatial", "context", "separable_context"):
        raise ValueError("Unknown research student variant")
    if size < 32 or size % 16 or num_classes < 2:
        raise ValueError("Require size >=32 divisible by 16 and at least two classes")
    if variant == "tiny":
        return student(num_classes, size)
    inputs = keras.Input((size, size, 3), name="rgb_0_255")
    x = L.Rescaling(1 / 255.0, name="normalize")(inputs)
    for channels in (8, 16, 32):
        x = L.Conv2D(channels, 3, strides=2, padding="same", activation="relu",
                     name=f"conv_{channels}")(x)
    if variant == "context":
        x = L.Conv2D(32, 3, padding="same", activation="relu", name="context")(x)
    elif variant == "separable_context":
        x = L.SeparableConv2D(32, 3, padding="same", activation="relu",
                              name="separable_context")(x)
    x = L.AveragePooling2D(pool_size=size // 16, name="spatial_pool")(x)
    x = L.Flatten(name="spatial_features")(x)
    return keras.Model(inputs, L.Dense(num_classes, name="classifier")(x),
                       name=f"{variant}_student")


def student_v2(num_classes, size=64, *, head="dual_pool", repvgg_train=True, aux_box=False):
    """Build a crop student or its folded inference topology for RGB in [0, 255].

    With ``aux_box``, the outputs are [class logits, box deltas]. Build the
    inference topology via :func:`fuse_student_v2` to transfer trained weights.
    """
    if head not in ("avg", "dual_pool"):
        raise ValueError("Unknown student v2 head")
    if size < 32 or size % 16 or num_classes < 2:
        raise ValueError("Require size >=32 divisible by 16 and at least two classes")
    inputs = keras.Input((size, size, 3), name="rgb_0_255")
    x = L.Rescaling(1 / 255.0, name="normalize")(inputs) if repvgg_train else inputs
    for channels in (8, 16, 32):
        name = f"conv_{channels}"
        x = L.Conv2D(channels, 3, strides=2, padding="same", use_bias=not repvgg_train,
                     name=name)(x)
        if repvgg_train:
            x = L.BatchNormalization(name=f"{name}_bn")(x)
        x = L.ReLU(name=f"{name}_relu")(x)

    context = L.Conv2D(32, 3, padding="same", use_bias=not repvgg_train, name="context")(x)
    if repvgg_train:
        context = L.BatchNormalization(name="context_bn")(context)
        pointwise = L.Conv2D(32, 1, use_bias=False, name="context_1x1")(x)
        pointwise = L.BatchNormalization(name="context_1x1_bn")(pointwise)
        identity = L.BatchNormalization(name="context_identity_bn")(x)
        context = L.Add(name="context_add")([context, pointwise, identity])
    x = L.ReLU(name="context_relu")(context)
    pool_size = size // 16
    spatial = L.AveragePooling2D(pool_size, name="spatial_pool")(x)
    if head == "dual_pool":
        maximum = L.MaxPooling2D(pool_size, name="spatial_max_pool")(x)
        spatial = L.Concatenate(name="spatial_pools")([spatial, maximum])
    features = L.Flatten(name="spatial_features")(spatial)
    logits = L.Dense(num_classes, name="classifier")(features)
    outputs = [logits, L.Dense(4, name="box_deltas")(features)] if aux_box else logits
    name = "student_v2_train" if repvgg_train else "student_v2_fused"
    return keras.Model(inputs, outputs, name=name)


def _fold_student_bn(kernel, bias, layer):
    gamma, beta, mean, variance = layer.get_weights()
    scale = gamma / np.sqrt(variance + layer.epsilon)
    return kernel * scale, beta + (bias - mean) * scale


def fuse_student_v2(model):
    """Copy trained v2 inference weights, absorbing BN, branches and input scale."""
    if model.name == "student_v2_fused":
        folded = keras.models.clone_model(model)
        folded.set_weights(model.get_weights())
        return folded
    if model.name != "student_v2_train":
        raise ValueError("Expected the student_v2 training or folded topology")
    names = {layer.name for layer in model.layers}
    classifier = model.get_layer("classifier")
    folded = student_v2(
        classifier.units, model.input_shape[1],
        head="dual_pool" if "spatial_max_pool" in names else "avg",
        repvgg_train=False, aux_box="box_deltas" in names,
    )
    for name in ("conv_8", "conv_16", "conv_32", "context"):
        kernel, = model.get_layer(name).get_weights()
        bias = np.zeros(kernel.shape[-1], dtype=kernel.dtype)
        kernel, bias = _fold_student_bn(kernel, bias, model.get_layer(f"{name}_bn"))
        if name == "conv_8":
            kernel *= model.get_layer("normalize").scale
        if name == "context":
            pointwise, = model.get_layer("context_1x1").get_weights()
            identity = np.eye(kernel.shape[-1], dtype=kernel.dtype)[None, None]
            zero = np.zeros_like(bias)
            pointwise, point_bias = _fold_student_bn(
                pointwise, zero, model.get_layer("context_1x1_bn"),
            )
            identity, skip_bias = _fold_student_bn(
                identity, zero, model.get_layer("context_identity_bn"),
            )
            kernel[1:2, 1:2] += pointwise + identity
            bias += point_bias + skip_bias
        folded.get_layer(name).set_weights([kernel, bias])
    for name in ("classifier", "box_deltas"):
        if name in names:
            folded.get_layer(name).set_weights(model.get_layer(name).get_weights())
    return folded


def apply_temperature(model, temperature):
    """Copy a model and scale its linear classifier weights and bias by 1/T."""
    temperature = float(temperature)
    if not np.isfinite(temperature) or temperature <= 0:
        raise ValueError("Temperature must be finite and positive")
    classifier = model.get_layer("classifier")
    if not isinstance(classifier, L.Dense) or classifier.activation != keras.activations.linear:
        raise ValueError("Temperature scaling requires a linear Dense classifier")
    calibrated = keras.models.clone_model(model)
    calibrated.set_weights(model.get_weights())
    weights = [weight / temperature for weight in classifier.get_weights()]
    if not all(np.isfinite(weight).all() for weight in weights):
        raise ValueError("Temperature scaling overflowed the classifier weights")
    calibrated.get_layer("classifier").set_weights(weights)
    return calibrated


def initialize_separable_context(source, target):
    """Rank-one per-input-channel approximation, followed by separately scored fine-tuning.

    Copy the trained stem/head exactly. SVD is a weight approximation, not a claim
    of equivalent activations or preserved accuracy. Never mutates the source.
    """
    if source.input_shape != target.input_shape or source.output_shape != target.output_shape:
        raise ValueError("Warm-start input/output contract mismatch")
    kernel, bias = source.get_layer("context").get_weights()
    layer = target.get_layer("separable_context")
    depthwise, pointwise, target_bias = layer.get_weights()
    if (kernel.shape != (3, 3, 32, 32) or depthwise.shape != (3, 3, 32, 1)
            or pointwise.shape != (1, 1, 32, 32) or target_bias.shape != bias.shape):
        raise ValueError("Require the matched 32-channel context architectures")
    approximation = np.empty_like(kernel)
    for channel in range(32):
        u, values, vh = np.linalg.svd(kernel[:, :, channel, :].reshape(9, 32), full_matrices=False)
        a, b = u[:, 0]*np.sqrt(values[0]), vh[0]*np.sqrt(values[0])
        depthwise[:, :, channel, 0] = a.reshape(3, 3)
        pointwise[0, 0, channel, :] = b
        approximation[:, :, channel, :] = np.outer(a, b).reshape(3, 3, 32)
    for name in ("conv_8", "conv_16", "conv_32", "classifier"):
        target.get_layer(name).set_weights(source.get_layer(name).get_weights())
    layer.set_weights([depthwise, pointwise, bias])
    return dict(method="per_input_channel_rank_one_svd", copied_layers=["conv_8", "conv_16", "conv_32", "classifier"],
                relative_kernel_error=float(np.linalg.norm(kernel-approximation) / max(np.linalg.norm(kernel), 1e-12)))


def load_backbone(model, pretrained):
    """Copy only identically named/shaped layers; never import ImageNet classifier."""
    for layer in model.layers:
        if layer.weights and layer.name != "classifier":
            layer.set_weights(pretrained.get_layer(layer.name).get_weights())


def freeze_backbone(model, frozen):
    for layer in model.layers:
        # Preserve pretrained running statistics on a small DTR dataset.
        layer.trainable = layer.name == "classifier" or (
            not frozen and not isinstance(layer, L.BatchNormalization)
        )
