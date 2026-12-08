# Target taxonomy

The flight loop and the frozen v1.0.0 weights use:

- Balloons: green and purple (`green_balloon`, `purple_balloon` in
  `src/dtr/flight.py` and `models/v1.0.0/balloon/`).
- Goals: orange and yellow, each with circle, square, and triangle shapes.
  The console selects one goal color per run, Yellow or Orange.

A 2026-10-07 target note specified red and blue balloons instead of green and
purple. That correction did not replace the v1 balloon student and did not
change the flight-loop label set. Do not rename green or purple logits to red
or blue, and do not point the flight service at a red/blue checkpoint without
a new model version.

`configs/balloon-red-blue.json` is the training config for that later balloon
task. Historical `configs/balloon.json`, the v1 metadata, and the green/purple
runtime profile stay as they were so old runs remain reproducible.

## EngDes2 development family

In the EngDes2 red/blue export, every file whose name starts with `IMG_`,
including every augmentation and every upstream split, is reserved for
development evaluation. The reservation is
`configs/engdes2-development-family.json`:

- `reserved_family`: `IMG_` prefix, all augmentation variants, all upstream splits.
- `use`: development evaluation only. Not training, calibration, hard-negative
  mining, or final qualification.
- The separate reserved test set stays untouched.

HSV proposal bands suggest regions. They do not prove a balloon identity.
Orange goals and other warm objects still need the classifier to reject them.

The historical public-photo red/blue bootstrap (archived locally outside Git under
`research/balloon-red-blue-20261008/`) was a separate research branch. It is not
`models/v1.0.0/` or `models/v1.1.0/`. Generated foil scenes that contain green and
purple balloons keep those labels. They are not red/blue positive evidence.
