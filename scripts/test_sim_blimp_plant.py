from dataclasses import asdict, replace
import json

import numpy as np
import pytest
from PIL import ImageChops

from dtr.lens import LensModel
from dtr.target_geometry import CameraMount
from scripts.sim_blimp_plant import (
    GRAVITY_M_S2,
    LEFT_AUX_SWAP,
    PHOTO_THRUST_DIRECTIONS,
    Balloon,
    BlimpPlant,
    Goal,
    PlantParameters,
    centerline_parameters,
    departure_balloons,
    nominal_square_goal,
    nominal_yellow_triangle,
)

IDLE = (0, 0, 0, 0)


def test_balanced_idle_and_signed_buoyancy():
    plant = BlimpPlant()
    equilibrium = plant.snapshot()
    assert plant.step(IDLE, 3.) == {**equilibrium, "time_s": 3.}

    params = PlantParameters()
    below = BlimpPlant(replace(params, buoyancy_ratio=0.98)).step(IDLE, 1.)
    above = BlimpPlant(replace(params, buoyancy_ratio=1.02)).step(IDLE, 1.)
    assert below["position_m"][2] < 1.5 < above["position_m"][2]
    assert below["velocity_m_s"][2] == pytest.approx(-above["velocity_m_s"][2])


def test_uniform_wind_is_world_relative():
    wind = (0., 0.25, 0.)
    params = PlantParameters(wind_m_s=wind)
    from_rest = BlimpPlant(params, heading_deg=90.).step(IDLE, 2.)
    assert from_rest["position_m"][1] > 0.15
    assert from_rest["position_m"][0] == pytest.approx(0.)
    drifting = BlimpPlant(params, heading_deg=90., velocity_m_s=wind).step(IDLE, 2.)
    assert drifting["velocity_m_s"] == pytest.approx(wind)


def test_turning_deck_rotates_camera_and_funnel_world_reference():
    # Facing right puts a forward deck offset along negative world Y.
    deck = BlimpPlant(position_m=(0.2, 0.1, 1.2), heading_deg=90)
    funnel = BlimpPlant(position_m=(0.2, -0.175, 1.292), heading_deg=90)
    datum = (0.275, 0., 0.092)
    mount = CameraMount(translation_m=(-0.0865, -0.016, -0.1125))
    goal = replace(nominal_yellow_triangle(), position_m=(0.5, -2.4, 1.65))
    scene = dict(mount=mount, balloons=(), goals=(goal,))
    assert np.array_equal(deck.render(mount_datum_m=datum, **scene), funnel.render(**scene))
    truth = deck.fixture_truth(goal, steering_datum_m=datum)
    assert truth["body_m"] == pytest.approx((2.225, -0.3, 1.65 + goal.height_m / 6 - 1.292))


def test_nominal_thrust_layout_and_direction_alternative():
    symmetric_side = BlimpPlant().step((800, 800, 0, 0), 1.)
    assert symmetric_side["heading_deg"] == pytest.approx(0.)
    assert symmetric_side["position_m"][0] > 0.5
    assert symmetric_side["position_m"][2] == pytest.approx(1.5)

    aux_lift = BlimpPlant().step((0, 0, 0, 1000), 1.)
    assert aux_lift["position_m"][2] > 1.5
    directions = PHOTO_THRUST_DIRECTIONS[:3] + ((0., 0., -1.),)
    aux_down = BlimpPlant(PlantParameters(thrust_directions=directions)).step((0, 0, 0, 1000), 1.)
    assert aux_down["position_m"][2] < 1.5
    assert aux_down["position_m"][2] + aux_lift["position_m"][2] == pytest.approx(3.)


def test_centerline_signed_channels_and_manifest_round_trip():
    params = replace(centerline_parameters(), thrust_exponent=1.5)
    recorded = json.loads(json.dumps(asdict(params)))
    assert PlantParameters(**recorded) == params

    for channel, axis, positive_direction in ((0, 2, 1), (1, 1, 1), (2, 0, 1), (3, 0, -1)):
        outputs = [0] * 4
        outputs[channel] = 600
        positive = BlimpPlant(params).step(outputs, 1.)
        negative = BlimpPlant(params).step([-value for value in outputs], 1.)
        assert positive["actuator_fraction"][channel] > 0. > negative["actuator_fraction"][channel]
        assert positive["thrust_n"][channel] == pytest.approx(-negative["thrust_n"][channel])
        assert positive["velocity_m_s"][axis] * positive_direction > 0.
        assert negative["velocity_m_s"][axis] * positive_direction < 0.
        if channel == 1:
            assert positive["heading_deg"] > 3.
            assert negative["heading_deg"] == pytest.approx(-positive["heading_deg"])

    plant = BlimpPlant(params)
    with pytest.raises(ValueError, match="between -1000 and 1000"):
        plant.step((0, -1001, 0, 0), 1.)
    assert plant.snapshot()["actuator_fraction"] == [0.] * 4


def test_swapped_channel_map_includes_vertical_axis_in_equal_side_command():
    plant = BlimpPlant(PlantParameters(channel_to_motor=LEFT_AUX_SWAP))
    up = plant.step((800, 800, 0, 0), 1.)
    assert up["position_m"][2] > 1.5
    assert up["heading_deg"] < -10.
    assert up["thrust_n"][0] < up["thrust_n"][1]
    with pytest.raises(ValueError, match="permutation"):
        PlantParameters(channel_to_motor=(0, 1, 2, 2))


def test_opposite_turns_and_reversed_side_mapping():
    right = BlimpPlant().step((800, 0, 0, 0), 1.)
    left = BlimpPlant().step((0, 800, 0, 0), 1.)
    assert right["heading_deg"] > 10.
    assert right["heading_deg"] == pytest.approx(-left["heading_deg"])
    np.testing.assert_allclose(right["position_m"], np.array(left["position_m"]) * (1, -1, 1))

    # Reversing the assumed horizontal shaft direction reverses its lever-arm torque.
    axes = tuple(-value for value in PHOTO_THRUST_DIRECTIONS[0]), *PHOTO_THRUST_DIRECTIONS[1:]
    reversed_side = BlimpPlant(PlantParameters(thrust_directions=axes)).step((800, 0, 0, 0), 1.)
    assert reversed_side["heading_deg"] == pytest.approx(left["heading_deg"])


def test_unpowered_mechanical_energy_decreases():
    params = PlantParameters()
    plant = BlimpPlant(params, velocity_m_s=(1., 0.4, -0.2), angular_velocity_rad_s=(1., -0.3, 0.5))

    def energy(state):
        w, x, y, z = state["quaternion_wxyz"]
        linear = 0.5 * params.mass_kg * np.dot(state["velocity_m_s"], state["velocity_m_s"])
        rotational = 0.5 * np.dot(params.inertia_kg_m2, np.square(state["angular_velocity_rad_s"]))
        # Center of buoyancy is on the body Z axis in the nominal hypothesis.
        potential = params.mass_kg * GRAVITY_M_S2 * params.buoyancy_center_m[2] * (2*(x*x + y*y))
        return linear + rotational + potential

    energies = [energy(plant.snapshot())] + [energy(plant.step(IDLE, 0.1)) for _ in range(60)]
    assert np.all(np.diff(energies) <= 1e-8)
    assert energies[-1] < energies[0] * 0.03


def test_step_subdivision_and_finite_orientation():
    outputs = (700, 140, 1000, 500)
    coarse = BlimpPlant()
    fine = BlimpPlant()
    coarse_state = coarse.step(outputs, 1.013)
    for _ in range(100):
        fine.step(outputs, 0.01013)
    fine_state = fine.snapshot()
    for field in ("position_m", "velocity_m_s", "quaternion_wxyz", "angular_velocity_rad_s"):
        np.testing.assert_allclose(coarse_state[field], fine_state[field], atol=4e-5)
    np.testing.assert_allclose(coarse_state["actuator_fraction"], fine_state["actuator_fraction"])

    for outputs in ((1000, 0, 1000, 1000), (0, 1000, 1000, 0), IDLE):
        state = coarse.step(outputs, 10.)
        assert all(np.isfinite(value).all() for value in state.values())
        assert np.linalg.norm(state["quaternion_wxyz"]) == pytest.approx(1.)


def test_zero_outputs_leave_residual_thrust_and_motion():
    plant = BlimpPlant()
    powered = plant.step((0, 0, 1000, 0), 1.)
    coasting = plant.step(IDLE, 0.1)
    rested = plant.step(IDLE, 8.)
    assert 0. < coasting["thrust_n"][2] < powered["thrust_n"][2]
    assert coasting["position_m"][0] > powered["position_m"][0]
    assert rested["thrust_n"][2] < 1e-12
    assert 0. < rested["velocity_m_s"][0] < coasting["velocity_m_s"][0] * 0.02


@pytest.mark.parametrize("outputs, dt_s", [((0, 0, 0), 0.1), ((0, 0, -1, 0), 0.1),
                                          ((0, 0, 0, 1001), 0.1), (IDLE, float("nan"))])
def test_rejected_step_preserves_state(outputs, dt_s):
    plant = BlimpPlant()
    initial = plant.snapshot()
    with pytest.raises(ValueError):
        plant.step(outputs, dt_s)
    assert plant.snapshot() == initial


def _balloon_bounds(plant, lens, balloon, **options):
    image = plant.render(lens=lens, balloons=(balloon,), **options)
    room = plant.render(lens=lens, balloons=(), **options)
    assert image.mode == "RGB" and image.size == (320, 240)
    return ImageChops.difference(image, room).getbbox()


def test_onboard_rgb_matches_fisheye_bearing_and_camera_motion():
    lens = LensModel([[156., 0., 154.], [0., 155., 116.], [0., 0., 1.]],
                     [0.15, 0.05, 0., 0.], (320, 240), calibrated=True)
    green = Balloon((1.5, -0.25, 1.58), (22, 174, 46), width_m=0.12, height_m=0.14)
    plant = BlimpPlant()
    initial = _balloon_bounds(plant, lens, green)
    assert initial is not None and initial[0] > 154 and initial[3] < 116
    u, v = np.mean(np.asarray(initial).reshape(2, 2), axis=0) - 0.5
    ray = lens.rays([[u, v]])[0]
    np.testing.assert_allclose(ray[:2] / ray[2], [0.25 / 1.5, -0.08 / 1.5], atol=0.008)

    # Turning the mount right moves a static target left in the image.
    right_mount = _balloon_bounds(plant, lens, green, mount=CameraMount(yaw_deg=10.))
    assert right_mount is not None and right_mount[2] < initial[0]
    plant.step((800, 0, 0, 0), 3.)
    assert _balloon_bounds(plant, lens, green) is None


def test_optional_visible_goal_is_hollow_and_uses_scene_depth():
    plant = BlimpPlant()
    assert plant.render().tobytes() == plant.render(goals=()).tobytes()
    room = np.asarray(plant.render(balloons=()))
    yellow = nominal_square_goal("yellow")
    with_goal = np.asarray(plant.render(balloons=(), goals=(yellow,)))
    on_frame = np.all(with_goal == yellow.color, axis=2)
    assert np.sum(on_frame) > 500
    assert not on_frame[120, 160]
    np.testing.assert_array_equal(with_goal[120, 160], room[120, 160])
    assert on_frame[120].sum() > 0

    # The near frame shows through the far frame's opening and occludes
    # overlapping pixels regardless of the input order.
    orange = replace(nominal_square_goal("orange"), position_m=(3.4, 0.2, 1.55))
    first = plant.render(balloons=(), goals=(yellow, orange))
    second = plant.render(balloons=(), goals=(orange, yellow))
    assert first.tobytes() == second.tobytes()
    assert np.any(np.all(np.asarray(first) == orange.color, axis=2))
    hidden = replace(yellow, position_m=(12., 0., 1.55))
    np.testing.assert_array_equal(plant.render(balloons=(), goals=(hidden,)), room)
    turned = BlimpPlant(heading_deg=120.).render(balloons=(), goals=(yellow,))
    assert not np.any(np.all(np.asarray(turned) == yellow.color, axis=2))
    with pytest.raises(ValueError, match="positive opening"):
        Goal((2.8, 0., 1.55), yellow.color, size_m=1., border_m=0.5)


@pytest.mark.parametrize("point_down", [True, False])
def test_triangle_apex_opening_and_occlusion(point_down):
    plant = BlimpPlant()
    goal = nominal_yellow_triangle(point_down=point_down)
    room = np.asarray(plant.render(balloons=()))
    triangle = np.asarray(plant.render(balloons=(), goals=(goal,)))
    border = np.all(triangle == goal.color, axis=2)
    top, bottom = np.flatnonzero(border.any(axis=1))[[0, -1]]
    apex_row, base_row = (bottom, top + 4) if point_down else (top, bottom - 4)
    apex, base = np.flatnonzero(border[apex_row]), np.flatnonzero(border[base_row])
    assert len(apex) < 5 and abs(apex.mean() - 160) < 2
    assert base[-1] - base[0] > 80 and len(base) > 80
    np.testing.assert_array_equal(triangle[120, 160], room[120, 160])

    # A farther balloon remains visible in the opening and is hidden behind the frame.
    balloon = Balloon((4., 0., 1.5), (23, 174, 43), width_m=1.8, height_m=1.15)
    behind = np.asarray(plant.render(balloons=(balloon,)))
    both = np.asarray(plant.render(balloons=(balloon,), goals=(goal,)))
    overlap = border & np.any(behind != room, axis=2)
    assert overlap.any()
    assert np.any(behind[120, 160] != room[120, 160])
    np.testing.assert_array_equal(both[120, 160], behind[120, 160])
    np.testing.assert_array_equal(both[overlap], triangle[overlap])


def test_departure_fixture_is_clear_of_sampled_vehicle_center():
    plant = BlimpPlant()
    positions = [plant.snapshot()["position_m"]]
    positions.extend(plant.step((600, 0, 450, 0), 0.02)["position_m"] for _ in range(300))
    points = np.asarray(positions)
    for balloon in departure_balloons():
        radii = np.array([balloon.width_m, balloon.width_m, balloon.height_m]) / 2
        normalized_distance = np.linalg.norm((points - balloon.position_m) / radii, axis=1)
        assert normalized_distance.min() > 4.
