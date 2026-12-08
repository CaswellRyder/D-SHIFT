# D-SHIFT model registry

Two frozen TensorFlow Lite model releases are tracked in this repository. Never edit
a tagged release in place; new weights ship under a new version directory.

## Current flight-deployed release: `v1.1.0`

Matches the exact model pair deployed on the Raspberry Pi Zero 2 W (`arm64`) for
December 2026 bench and flight integration (`1.62 ms/crop` goal, `1.63 ms/crop`
balloon on 1 thread). Like `v1.0.0`, every manifest and metadata sidecar keeps
`deployment_approved: false` so callers must opt in explicitly (`--allow-unvalidated`)
and verify detections under venue lighting:

| Task | Model | Validation crop acc. | Files |
| --- | --- | ---: | --- |
| Green and purple balloon classification | Context-16K, FP32 (`66,000 B`, `15,667` params; also INT8 `21,888 B`), trained with EngDes2 red/blue drone hard negatives | 99.59% (1,478 crops) | [v1.1.0/balloon/](v1.1.0/balloon/) |
| Goal classification (orange/yellow circle, square, triangle) | Context-16K, FP32 (`68,064 B`, `16,183` params; byte-identical to `v1.0.0`) | 98.31% (1,773 crops) | [v1.1.0/goal/](v1.1.0/goal/) |

See [v1.1.0/manifest.json](v1.1.0/manifest.json) and [v1.1.0/lineage.json](v1.1.0/lineage.json).

## Initial frozen release: `v1.0.0` (untouched from tag `v1.0.0`)

Preserved byte-for-byte for historical reproducibility:

| Task | Model | Validation crop acc. | Files |
| --- | --- | ---: | --- |
| Goal classification | Context-16K, FP32, `16,183` parameters | 98.31% (1,773 crops) | [v1.0.0/goal/](v1.0.0/goal/) |
| Green and purple balloon classification | Tiny-6K, INT8, `6,131` parameters | 99.41% (1,178 crops) | [v1.0.0/balloon/](v1.0.0/balloon/) |

The [v1.0.0 manifest](v1.0.0/manifest.json) records file sizes and hashes, including
the source files at release. The [v1.0.0 lineage](v1.0.0/lineage.json) records parent
artifacts and dataset manifest hashes. Larger MobileNetV4-Conv-Small Keras teacher checkpoints (`~10.6 MB` each) and
cross-compiled ARMv6/ARM64 TensorFlow Lite C libraries are hosted on Hugging Face Hub
([CaswellRyder/d-shift-models](https://huggingface.co/CaswellRyder/d-shift-models))
and [GitHub Releases](https://github.com/CaswellRyder/d-shift/releases). The cleaned,
deduplicated, filename/time-block grouped dataset (CC BY 4.0; recording-session
independence unverified) is hosted at
[CaswellRyder/d-shift-dtr-vision](https://huggingface.co/datasets/CaswellRyder/d-shift-dtr-vision).
Keep raw dataset images and flight recordings outside Git.

## Verify locally

From the repository root, check every committed artifact byte across `v1.0.0` and
`v1.1.0`, and run generated-input Keras-vs-TFLite parity probes:

```sh
python3 scripts/verify_current_models.py
uv run --locked python scripts/verify_current_models.py --smoke
```

Use `scripts/verify_release.py` in a separate `v1.0.0` tag checkout to check the
original `v1.0.0` source hashes as well.
