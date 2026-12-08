# D-SHIFT model registry

The frozen v1.0.0 release includes two TensorFlow Lite crop classifiers.

| Task | Model | Files |
| --- | --- | --- |
| Goal classification | Context-16K, FP32, 16,183 parameters | [Goal weights and metadata](v1.0.0/goal/) |
| Green and purple balloon classification | Tiny-6K, INT8, 6,131 parameters | [Balloon weights and metadata](v1.0.0/balloon/) |

Read each export's adjacent JSON for class order and preprocessing. The v1
balloon weights cover green and purple. The repository's red/blue evaluation
configuration uses a separate dataset split.

The [manifest](v1.0.0/manifest.json) records file sizes and hashes, including
the source files at release. The [lineage](v1.0.0/lineage.json) records parent
artifacts and dataset manifest hashes. The
[v1.0.0 release](https://github.com/CaswellRyder/d-shift/releases/tag/v1.0.0)
contains the teacher checkpoints and original ARMv6 runtime. Keep dataset
images and recordings outside the repository.

From the repository root, check the included artifact bytes and run a
generated-input smoke test with the locked desktop environment.

```sh
python3 scripts/verify_current_models.py
uv run --locked python scripts/verify_current_models.py --smoke
```

Use `scripts/verify_release.py` in a separate `v1.0.0` tag checkout to check the
original source hashes as well. Preserve the frozen weights and metadata when
adding later versions.
