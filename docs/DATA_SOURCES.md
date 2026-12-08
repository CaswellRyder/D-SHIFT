# Public sources

The flight stack and `models/v1.0.0/` use green and purple balloons and
orange and yellow goals. The V10/V11 export below is that same label set.
A later red/blue public-photo bootstrap (kept in the local research archive under
`research/balloon-red-blue-20261008/`, outside Git) explored an alternative
red/blue balloon taxonomy. It does not replace the `v1.0.0` or `v1.1.0` balloon
students. Never rename green or purple logits to red or blue. See
[target taxonomy](TARGET_TAXONOMY.md).

Update 2026-10-03: authorized export access allowed the COCO download of
V10 and V11 from Cheese/Cats-and-Dogs, keeping the license files and archive checksums.
Both have all eight target classes. V10 was deduplicated and re-split into both task
datasets. That resolved the labeled-data access blocker for the green/purple and
orange/yellow teachers. It did not replace `models/v1.0.0/`.

The EngDes2 red/blue export is a separate source. Every `IMG_` filename, including
all augmentations and all upstream splits, stays out of training, calibration, and
hard-negative mining. It is reserved for development evaluation in
`configs/engdes2-development-family.json`. The project's other reserved test set
stays untouched.

The sources were first inspected on 2026-09-28. Public metadata and model demos do NOT
show that weights or bulk data can be downloaded without authentication. No credentials
are stored in this project.

## Preferred colored-balloon source

https://universe.roboflow.com/cheese-geozd/cats-and-dogs-bmity

Published as Cats-and-Dogs by Cheese, although the labels are balloons and goals. The
project metadata lists 6,180 images under CC BY 4.0, with green/purple balloons and
orange/yellow circle, square and triangle goals, plus an ambiguous generic Balloons
class. The listed model `cats-and-dogs-bmity/8` is a YOLOv8s segmentation model whose
version metadata says 2,602 images. Project image count, model-version image count and
distinct recording count are different things and shouldn't be equated.

An export attempt to `https://api.roboflow.com/cheese-geozd/cats-and-dogs-bmity/8/coco`
returned HTTP 401 (API key required).

The authorized V10/V11 COCO exports now live locally at `data/raw/roboflow-dtr-v{10,11}/`.
Both export READMEs and the COCO license entries state CC BY 4.0. Credit Cheese /
Cats-and-Dogs, Roboflow Universe. Our derived data modifies crops and splits and removes
duplicates and conflicts; we added no recolored source images or generated imagery.
Both versions have 6,180 images and the same 6,054 original filename stems. V10 is
640x640 and V11 is 180x180. Only V10 feeds this training run. The pipeline needs the
annotations, not necessarily the hosted detector's weights.

## Alternative source

https://universe.roboflow.com/dtr-z6mpv/dtr-thwjt

Public DTR project metadata: 592 images, CC BY 4.0, a YOLO11 detector listed. Classes
are Ball, orange/yellow circle/square/triangle goals, and unexplained labels 2 and 88.
It's a reasonable lead for goal data, but generic Ball can't be used as a green/purple
class without review. For neither project have we verified official competition
affiliation or whether the camera domain is suitable.

## Pretrained general vision backbone (downloaded by `dtr pretrained`)

https://huggingface.co/timm/mobilenetv4_conv_small.e2400_r224_in1k

ImageNet-1k checkpoint by Ross Wightman / timm, Apache-2.0 model-card license. It is
not a DTR teacher until it has been specialized on real labeled crops. We only handle
the safetensors/public model download through timm, and the converted Keras artifact
has a checksum and a numerical parity receipt. Do not load arbitrary untrusted pickle
checkpoints.

## Data hygiene

Human-reviewed labels are authoritative. Labels proposed by a detector are pseudo-labels,
not human truth and not an automatic substitute for distillation. Keep recording sessions
apart, deduplicate images, keep attribution, review background crops, and test on
separate Pi-camera recordings. CC BY requires attribution; check model-weight terms
separately before reuse.

The generic real-balloon bootstrap artifacts are separate historical experiments. Don't
mix their validation/test sets into DTR training or treat either source as Pi-camera
evidence.
