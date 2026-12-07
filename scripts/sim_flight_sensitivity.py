"""Replay a recorded, manually flown simulation under alternate physical assumptions."""

import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path

import numpy as np

from scripts.sim_blimp_plant import BlimpPlant, LEFT_AUX_SWAP, PlantParameters


def hypotheses(p):
    def scaled(values, factor):
        return tuple(x * factor for x in values)

    yield 'Nominal', {}
    for kg in (0.4, 0.9):
        yield f'Mass {kg} kg', dict(mass_kg=kg)
    for ratio in (0.98, 1.02):
        yield f'Buoyancy {ratio:.2f} × weight', dict(buoyancy_ratio=ratio)
    for factor in (0.5, 1.5):
        yield f'Thrust × {factor}', dict(max_thrust_n=scaled(p.max_thrust_n, factor))
    for factor in (0.5, 2):
        yield f'Translation drag × {factor}', dict(
            linear_drag_n_s_m=scaled(p.linear_drag_n_s_m, factor),
            quadratic_drag_n_s2_m2=scaled(p.quadratic_drag_n_s2_m2, factor))
    for tau in (0.08, 0.45):
        yield f'Actuator lag {tau} s', dict(actuator_tau_s=tau)
    first, second, fourth = ('lift', 'tail', 'capture') if p.motor_positions_m is not None else ('left', 'right', 'aux')
    yield f'Exchange {first} and {second}', dict(channel_to_motor=(1, 0, 2, 3))
    yield f'Exchange {first} and {fourth}', dict(channel_to_motor=LEFT_AUX_SWAP)
    yield 'Reverse forward thrust', dict(thrust_directions=(
        *p.thrust_directions[:2], scaled(p.thrust_directions[2], -1), p.thrust_directions[3]))
    yield 'Yaw inertia × 2', dict(inertia_kg_m2=(*p.inertia_kg_m2[:2], 2*p.inertia_kg_m2[2]))
    yield 'Quadratic command-to-thrust law', dict(thrust_exponent=2.)
    if p.motor_positions_m is None:
        yield 'Side shafts on centerline', dict(lift_half_span_m=0.)
    else:
        lift, tail, forward, capture = p.motor_positions_m
        yield 'Tail arm × 0.5', dict(motor_positions_m=(lift, (tail[0]/2, *tail[1:]), forward, capture))
    yield 'Crossdraft 0.3 m/s left', dict(wind_m_s=(0., 0.3, 0.))


def run(trace_dir):
    trace_path = trace_dir / 'frames.jsonl'
    rows = [json.loads(line) for line in trace_path.read_text().splitlines()]
    if rows[0]['dt'] != 0 or rows[-1]['outputs'] != [0, 0, 0, 0]:
        raise ValueError('Expected a trace from rest through zero outputs at E-stop')
    p = PlantParameters(**json.loads((trace_dir / 'inputs.json').read_text())['plant'])
    results = []
    for label, changes in hypotheses(p):
        plant = BlimpPlant(replace(p, **changes))
        path = []
        for row in rows:
            sample = plant.step(row['outputs'], row['dt'])
            if not changes:
                for key in ('position_m', 'velocity_m_s', 'quaternion_wxyz', 'actuator_fraction'):
                    np.testing.assert_allclose(sample[key], row['plant'][key], atol=1e-9, rtol=0)
            path.append(sample['position_m'])
        at_stop = plant.snapshot()
        for _ in range(30):
            path.append(plant.step([0]*4, 0.1)['position_m'])
        delta = np.asarray(at_stop['position_m']) - path[0]
        coast = np.asarray(path[len(rows)-1:])[:, :2]
        hit_floor = any(point[2] <= 0 for point in path)
        results.append(dict(case=label, changes=changes, stop_position_m=at_stop['position_m'],
                            stop_displacement_xy_m=float(np.linalg.norm(delta[:2])),
                            stop_heading_deg=at_stop['heading_deg'],
                            stop_speed_m_s=float(np.linalg.norm(at_stop['velocity_m_s'])),
                            coast_horizontal_path_m=float(np.linalg.norm(np.diff(coast, axis=0), axis=1).sum()),
                            final_height_m=path[-1][2], crossed_floor=hit_floor, path_m=path))
    return dict(trace_sha256=hashlib.sha256(trace_path.read_bytes()).hexdigest(),
                trace_frames=len(rows), duration_through_stop_s=rows[-1]['plant']['time_s'],
                coast_s=3., baseline_check='matched every recorded pose, velocity and actuator fraction',
                scope='Open-loop replay of recorded sketch outputs, followed by zero command. '
                      'Each case changes only the listed parameters. No collision response.',
                nominal=json.loads((trace_dir / 'inputs.json').read_text())['plant'], cases=results)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.write_text(json.dumps(run(args.trace), indent=2, allow_nan=False) + '\n')
