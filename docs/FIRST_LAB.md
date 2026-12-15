# First lab · Will the blimp rise or sink?

Start with a blimp at rest, 1.5 metres above the floor. Its fans are off.
If the buoyant force is 2% greater than the weight, how far will it move in
one second? Run the experiment on a laptop, then explain what the result
can tell you about a real blimp.

## 1. Get the semester code

Use Python 3.11, Git and [uv](https://docs.astral.sh/uv/). These commands
use a macOS or Linux terminal. For a fixed copy of the December software, run

```sh
git clone --branch v2.1.0 https://github.com/CaswellRyder/D-SHIFT.git
cd D-SHIFT
```

You can also download the [semester source](https://github.com/CaswellRyder/D-SHIFT/archive/refs/tags/v2.1.0.zip)
and open a terminal in the extracted folder. If you already followed the
[README quick start](../README.md#quick-start), skip to step 3.

## 2. Check your setup

First, verify the model files with Python alone.

```sh
python3 scripts/verify_current_models.py
```

Look for `"files_verified": 47` across `v1.0.0` and `v1.1.0`. If a file is
missing or a hash differs, check that you have a complete, unmodified copy
before continuing. You do not need to download a dataset or retrain anything.

Now install the locked desktop environment and run the checks. The first
install downloads TensorFlow and other packages.

```sh
uv sync --locked --extra dev
uv run --locked --extra dev python scripts/verify_current_models.py --smoke
uv run --locked --extra dev pytest -q scripts/test_sim_blimp_plant.py
```

Expect seven entries under `generated_probe_checks` and 19 passing tests.
The probes compare model outputs on generated inputs. They tell you whether
the models run here. Recognition accuracy on game footage and inference
time on a Raspberry Pi require separate measurements. The verifier leaves
`deployment_approved` set to `false` by design.

## 3. Predict the three heights

Each run starts from the same height and velocity. A buoyancy ratio of 1
means the upward force balances the weight. Before running the code, predict
which rows will end above, at or below 1.5 metres.

```sh
uv run --locked --extra dev python - <<'PY'
from scripts.sim_blimp_plant import BlimpPlant, PlantParameters

for ratio in (0.98, 1.00, 1.02):
    craft = BlimpPlant(PlantParameters(buoyancy_ratio=ratio))
    state = craft.step((0, 0, 0, 0), 1.0)
    print(f"{ratio:.2f}  {state['position_m'][2]:.3f} m")
PY
```

The four zeros keep all fans idle. The last argument advances the simulation
by one second. The third coordinate, `position_m[2]`, is height in metres.

```text
0.98  1.421 m
1.00  1.500 m
1.02  1.579 m
```

The lighter-than-air case rises 7.9 cm. The same imbalance in the opposite
direction produces an equal drop in this model. Change the duration from
`1.0` to `2.0` and predict whether the displacement will double. Compare
your prediction with the result. How do acceleration and drag affect it?

## 4. Trace the result

- In [the simulator](../scripts/sim_blimp_plant.py), find `self._buoyancy`
  and follow the forces into the velocity and position updates.
- In [the tests](../scripts/test_sim_blimp_plant.py), find
  `test_balanced_idle_and_signed_buoyancy`. Which properties does it check
  even if the drag parameters change?
- Record the code version, your prediction and the two measured simulation
  outputs. Name one parameter you would need to measure on a real airframe.

The simulator assumes values for mass, drag and buoyancy. It has no contact
model for a floor or ceiling. See the [system guide](../DOCUMENTATION.md) for
the camera and control software, or the [model registry](../models/README.md)
to explore the vision subsystem.
