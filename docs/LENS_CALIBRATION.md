# Provisional lens calibration

The offline tool writes a candidate JSON; it does not activate a lens model,
connect to a camera, or change flight control. The original single-folder command
continues to work. The default remains the full four-coefficient OpenCV fisheye
model. `--distortion-terms 1` fixes k2–k4 to zero; `2` fixes k3–k4 to zero.
The tool never retries with fewer terms or discards detected boards after a fit
failure. `--seed-focal` sets initial fx=fy, with the initial principal point at
((width−1)/2, (height−1)/2); omitting it retains OpenCV's unseeded behavior.

## Reproduce the November 9 candidate

Run from the repository root with the pinned OpenCV 4.11 environment. Create a
**new** ignored output directory; choose another suffix if this one exists.
The candidate path must not already exist. The captures and previous candidate
and validation reports remain untouched.

```sh
mkdir artifacts/lens-calibration-repro-20261109
.venv/bin/python scripts/calibrate_lens.py \
  data/lens-calibration/calibration-20261109T041027 \
  data/lens-calibration/calibration-lower-20261109T041508 \
  --cols 7 --rows 4 --square-size 0.03075 --size 320x240 \
  --input-flipped --distortion-terms 2 --seed-focal 160 \
  --output artifacts/lens-calibration-repro-20261109/candidate.json
```

`--input-flipped` means these runtime-coordinate frames already have the
180-degree rotation. No additional rotation or mirrored observations are added.
Classic checkerboard detection and subpixel refinement find 174 of 179 images
in the first folder and all 60 in the second: all 234 detected boards enter the
fit. The reproduced result has RMS 0.1386618346 pixels, fx 144.6007473,
fy 144.7211552, cx 155.8190923, cy 119.9356596, and
D = [0.2294077107, 0.2053061793, 0, 0]. The full four-free-coefficient fit on
these captures previously failed OpenCV InitExtrinsics; this command explicitly
chooses the smaller model instead of silently falling back.

The JSON records board geometry in meters, exact resolved input paths and SHA256
hashes, detection outcomes, image dimensions, flip state, flags, OpenCV version,
fixed coefficients, seed, and numerical validation bounds. Before writing, the
tool requires finite positive focal lengths and finite RMS/coefficients, successful
inversion of all 76,800 pixel centers, a maximum pixel roundtrip error of at most
1e-5, and a strictly positive radial derivative over the full-image angular
range. Derivative extrema are checked through polynomial roots rather than a
coarse angular sample. Observed corner pixel bounds and maximum ray angle are
also recorded. A validation failure writes no candidate. Existing output paths
are rejected, including on a successful fit.

## Evidence limits

These are 320x240 JPEG quality 85 captures, not lossless sensor frames. The square
size was inferred from a reference bar assuming uniform print scaling. The
second folder is a separate capture with largely repeated central poses; its
historical train-only/holdout result (174 fit views, 60 holdout views, 0.18742105
pixel holdout RMS) is correlated evidence. The reproduction command fits **both**
folders and does not independently re-establish that holdout metric.

Numerical full-image invertibility is a model property, not independent physical
validation of the lower half or lower corners. Radial symmetry remains an
assumption. The fit is provisional and is not flight qualification. The new
candidate is not activated by this command.

## Offline checks

```sh
.venv/bin/python -m pytest -q tests/test_calibrate_lens.py
.venv/bin/ruff check scripts/calibrate_lens.py tests/test_calibrate_lens.py
```

Tests use generated arrays/images and mocked fitting results; they do not access
a camera, network, capture dataset, or actuators.
