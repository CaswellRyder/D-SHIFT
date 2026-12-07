"""Offline indoor sports-blimp dynamics and synthetic onboard RGB frames.

World +X is the initial forward direction, +Y is left and +Z is up. The body
axes are forward/left/up for the right-handed equations. Reported heading,
like the firmware's manual yaw, is positive to the right. The camera follows
DTR's forward/right/up mount and right/down/forward optical conventions.

The coupled camera run uses the sketch's centerline channel order (lift, yaw,
forward, capture) and signed milli-throttle. The default plant retains the
legacy unsigned layout (left, right, forward, aux) for existing replays.
Maximum thrust is an assumed force at the configured PWM cap. Added-air
inertia and direction-dependent thrust magnitudes are omitted. The conversion
to thrust, mass, inertia, drag, buoyancy, centers and torque directions below
are assumptions.
A constant world-frame wind is optional. The plant has no contact model or
feedback controller.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from functools import lru_cache
from math import ceil
from typing import Sequence

import numpy as np
from PIL import Image

from dtr.lens import LensModel
from dtr.target_geometry import CameraMount, load_target_sizes

GRAVITY_M_S2 = 9.80665
MAX_SUBSTEP_S = 0.01
LEVEL = (1.0, 0.0, 0.0, 0.0)
CAMERA_TO_DTR_BODY = np.array([[0., 0., 1.], [1., 0., 0.], [0., -1., 0.]])
DTR_TO_PLANT_BODY = np.array([1., -1., 1.])
ROOM_MIN = np.array([-3., -5., 0.])
ROOM_MAX = np.array([10., 5., 5.])
SIDE_X, SIDE_Y = np.cos(np.radians(15.)), np.sin(np.radians(15.))
PHOTO_THRUST_DIRECTIONS = (
    (SIDE_X, SIDE_Y, 0.), (SIDE_X, -SIDE_Y, 0.), (1., 0., 0.), (0., 0., 1.),
)
LEFT_AUX_SWAP = (3, 1, 2, 0)


def _vector(values, size, name):
    vector = np.asarray(values, dtype=float)
    if vector.shape != (size,) or not np.isfinite(vector).all():
        raise ValueError(f"{name} must contain {size} finite values")
    return vector


@dataclass(frozen=True)
class PlantParameters:
    """Illustrative SI parameters. Buoyancy ratio is lift divided by weight.

    The legacy defaults place left/right/forward thrust horizontally and aux
    thrust vertically. Explicit motor_positions_m override the legacy lever
    arms. Positions, thrust directions and limits are indexed by physical
    motor slot. channel_to_motor maps each sketch output to those slots.
    lift_yaw_nm_per_n adds opposing yaw moments to the first two slots.
    """

    mass_kg: float = 0.65
    inertia_kg_m2: tuple[float, float, float] = (0.05, 0.07, 0.08)
    buoyancy_ratio: float = 1.0
    buoyancy_center_m: tuple[float, float, float] = (0., 0., 0.20)
    wind_m_s: tuple[float, float, float] = (0., 0., 0.)
    linear_drag_n_s_m: tuple[float, float, float] = (0.34, 0.48, 0.42)
    quadratic_drag_n_s2_m2: tuple[float, float, float] = (0.38, 0.56, 0.49)
    angular_drag_nm_s: tuple[float, float, float] = (0.09, 0.10, 0.046)
    quadratic_angular_drag_nm_s2: float = 0.030
    max_thrust_n: tuple[float, float, float, float] = (0.85, 0.85, 0.80, 0.14)
    thrust_directions: tuple[tuple[float, float, float], ...] = PHOTO_THRUST_DIRECTIONS
    channel_to_motor: tuple[int, int, int, int] = (0, 1, 2, 3)
    actuator_tau_s: float = 0.18
    thrust_exponent: float = 1.0
    lift_half_span_m: float = 0.12
    forward_height_m: float = -0.035
    lift_yaw_nm_per_n: float = 0.
    motor_positions_m: tuple[tuple[float, float, float], ...] | None = None
    signed_outputs: bool = False

    def __post_init__(self):
        for name in (
            "inertia_kg_m2", "buoyancy_center_m", "wind_m_s", "linear_drag_n_s_m",
            "quadratic_drag_n_s2_m2", "angular_drag_nm_s", "max_thrust_n",
        ):
            size = 4 if name == "max_thrust_n" else 3
            values = _vector(getattr(self, name), size, name)
            if name not in ("buoyancy_center_m", "wind_m_s") and np.any(values < 0):
                raise ValueError(f"{name} must be nonnegative")
            object.__setattr__(self, name, tuple(values))
        if min(self.inertia_kg_m2) <= 0:
            raise ValueError("inertia_kg_m2 must be positive")
        positive = (self.mass_kg, self.actuator_tau_s, self.thrust_exponent)
        nonnegative = (
            self.buoyancy_ratio, self.lift_half_span_m, self.quadratic_angular_drag_nm_s2,
        )
        signed = (self.forward_height_m, self.lift_yaw_nm_per_n)
        if not np.isfinite(positive + nonnegative + signed).all():
            raise ValueError("plant coefficients must be finite")
        if min(positive) <= 0 or min(nonnegative) < 0:
            raise ValueError("invalid negative or zero plant coefficient")
        directions = tuple(tuple(_vector(axis, 3, "thrust direction"))
                           for axis in self.thrust_directions)
        if len(directions) != 4 or not np.allclose(np.linalg.norm(directions, axis=1), 1.):
            raise ValueError("thrust_directions must contain four unit vectors")
        object.__setattr__(self, "thrust_directions", directions)
        motor_order = tuple(self.channel_to_motor)
        if any(isinstance(slot, bool) or not isinstance(slot, (int, np.integer))
               for slot in motor_order) or sorted(motor_order) != [0, 1, 2, 3]:
            raise ValueError("channel_to_motor must be a permutation of slots 0 through 3")
        object.__setattr__(self, "channel_to_motor", tuple(map(int, motor_order)))
        if self.motor_positions_m is not None:
            positions = tuple(tuple(_vector(point, 3, "motor position"))
                              for point in self.motor_positions_m)
            if len(positions) != 4:
                raise ValueError("motor_positions_m must contain four positions")
            object.__setattr__(self, "motor_positions_m", positions)
        if type(self.signed_outputs) is not bool:
            raise ValueError("signed_outputs must be a boolean")


FUNNEL_FROM_DECK_M = (0.275, 0., 0.092)


def centerline_parameters(*, signed_outputs=True):
    """Use photo-estimated fan centers, with the assumed body origin at the deck lift axis."""
    return PlantParameters(
        max_thrust_n=(0.14, 0.40, 0.80, 0.16),
        thrust_directions=((0., 0., 1.), (0., 1., 0.), (1., 0., 0.), (-1., 0., 0.)),
        # Positive tail thrust acts left at the rear, turning the nose right.
        # Positive capture suction draws the vehicle backward along the centerline.
        motor_positions_m=((0., 0., 0.), (-0.295, 0., 0.092),
                           (-0.075, 0., 0.092), (0.265, 0., 0.092)),
        signed_outputs=signed_outputs,
    )


@dataclass(frozen=True)
class Balloon:
    """Static ellipsoid with a world center, RGB color, width, and height."""

    position_m: tuple[float, float, float]
    color: tuple[int, int, int]
    width_m: float = 0.406
    height_m: float = 0.457

    def __post_init__(self):
        center = _vector(self.position_m, 3, "balloon center")
        color = _vector(self.color, 3, "balloon color")
        dims = _vector((self.width_m, self.height_m), 2, "balloon dimensions")
        if np.any((color < 0) | (color > 255) | (color % 1 != 0)) or np.any(dims <= 0):
            raise ValueError("invalid balloon color or dimensions")
        object.__setattr__(self, "position_m", tuple(center))
        object.__setattr__(self, "color", tuple(map(int, color)))


@dataclass(frozen=True)
class Goal:
    """Static two-sided square frame, upright with a horizontal plane normal."""

    position_m: tuple[float, float, float]
    color: tuple[int, int, int]
    size_m: float = 1.168
    border_m: float = 0.08
    heading_deg: float = 0.

    def __post_init__(self):
        center = _vector(self.position_m, 3, "goal center")
        color = _vector(self.color, 3, "goal color")
        _vector((self.size_m, self.border_m, self.heading_deg), 3, "goal geometry")
        if np.any((color < 0) | (color > 255) | (color % 1 != 0)):
            raise ValueError("goal color must contain three integer RGB values")
        if not 0. < self.border_m < self.size_m / 2:
            raise ValueError("goal border must leave a positive opening")
        object.__setattr__(self, "position_m", tuple(center))
        object.__setattr__(self, "color", tuple(map(int, color)))

    def _border_mask(self, across, height):
        outer_half = self.size_m / 2
        offset = np.maximum(np.abs(across), np.abs(height))
        return (offset <= outer_half) & (offset >= outer_half - self.border_m)


@dataclass(frozen=True)
class TriangleGoal(Goal):
    """Triangular frame with base width size_m and an upright or inverted apex."""

    size_m: float = 1.613
    height_m: float = 1.397
    point_down: bool = True

    def __post_init__(self):
        super().__post_init__()
        if not np.isfinite(self.height_m) or self.height_m <= 0.:
            raise ValueError("triangle height must be finite and positive")
        if type(self.point_down) is not bool:
            raise ValueError("point_down must be a boolean")
        half_width = self.size_m / 2
        inradius = self.height_m * half_width / (half_width + np.hypot(half_width, self.height_m))
        if self.border_m >= inradius:
            raise ValueError("goal border must leave a positive opening")

    def _border_mask(self, across, height):
        if self.point_down:
            height = -height
        half_height = self.height_m / 2
        slope = self.height_m / (self.size_m / 2)
        base_distance = height + half_height
        side_distance = (half_height - height - slope * np.abs(across)) / np.hypot(1., slope)
        edge_distance = np.minimum(base_distance, side_distance)
        return (edge_distance >= 0.) & (edge_distance <= self.border_m)


@lru_cache(maxsize=2)
def nominal_square_goal(color="yellow"):
    """A scene fixture sized from the DTR target config."""
    styles = {"yellow": ((237, 246, 38), 0.145), "orange": ((238, 103, 21), 0.08)}
    if color not in styles:
        raise ValueError("square goal color must be yellow or orange")
    rgb, border_m = styles[color]
    size = load_target_sizes()[f"{color}_square"]["width_m"]
    return Goal((2.8, 0., 1.55), rgb, size_m=size, border_m=border_m)


@lru_cache(maxsize=2)
def nominal_yellow_triangle(*, point_down=True):
    """A yellow triangle scene fixture sized from the DTR target config."""
    square = nominal_square_goal("yellow")
    dims = load_target_sizes()["yellow_triangle"]
    return TriangleGoal(square.position_m, square.color, size_m=dims["width_m"],
                        height_m=dims["height_m"], border_m=square.border_m, point_down=point_down)


@lru_cache(maxsize=1)
def default_balloons():
    sizes = load_target_sizes()
    green = sizes["green_balloon"]
    purple = sizes["purple_balloon"]
    return (
        Balloon((1.40, 0.08, 1.54), (23, 174, 43), green["width_m"], green["height_m"]),
        Balloon((3.1, -1.7, 1.90), (130, 45, 167), purple["width_m"], purple["height_m"]),
    )


def departure_balloons():
    """Two static balloons to the left of the prescribed manual turn."""
    near, far = default_balloons()
    return (
        replace(near, position_m=(1.65, 0.85, 1.54)),
        replace(far, position_m=(3.4, 2.45, 1.90)),
    )


def _rotation(q):
    """Body-to-world matrix for a unit scalar-first quaternion."""
    w, x, y, z = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
        [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ])


def _rotate(q, angular_step):
    """Advance by a body-axis rotation vector, without a small-angle division."""
    half_angle = np.linalg.norm(angular_step) * 0.5
    axis_x, axis_y, axis_z = 0.5 * np.sinc(half_angle / np.pi) * angular_step
    scalar = np.cos(half_angle)
    w, x, y, z = q
    result = np.array([
        w*scalar - x*axis_x - y*axis_y - z*axis_z,
        w*axis_x + x*scalar + y*axis_z - z*axis_y,
        w*axis_y - x*axis_z + y*scalar + z*axis_x,
        w*axis_z + x*axis_y - y*axis_x + z*scalar,
    ])
    return result / np.linalg.norm(result)


def _cross(left, right):
    ax, ay, az = left
    bx, by, bz = right
    return np.array([ay*bz - az*by, az*bx - ax*bz, ax*by - ay*bx])


class BlimpPlant:
    """Integrate held dry-run outputs. Every step returns a JSON-ready snapshot."""

    def __init__(self, params: PlantParameters | None = None, *,
                 position_m=(0., 0., 1.5), heading_deg=0.,
                 velocity_m_s=(0., 0., 0.), angular_velocity_rad_s=(0., 0., 0.)):
        self.params = params or PlantParameters()
        self._position = _vector(position_m, 3, "position_m").copy()
        self._velocity = _vector(velocity_m_s, 3, "velocity_m_s").copy()
        self._omega = _vector(angular_velocity_rad_s, 3, "angular_velocity_rad_s").copy()
        if not np.isfinite(heading_deg):
            raise ValueError("heading_deg must be finite")
        self._q = _rotate(LEVEL, np.array([0., 0., -np.radians(heading_deg % 360)]))
        self._actuators = np.zeros(4)
        self._time = 0.
        p = self.params
        motor_order = list(p.channel_to_motor)
        self._max_thrust = np.array(p.max_thrust_n)[motor_order]
        directions = np.array(p.thrust_directions)
        motor_positions = p.motor_positions_m
        if motor_positions is None:
            motor_positions = (
                (0., p.lift_half_span_m, 0.), (0., -p.lift_half_span_m, 0.),
                (0., 0., p.forward_height_m), (0., 0., 0.),
            )
        moments = np.cross(motor_positions, directions)
        moments[0, 2] -= p.lift_yaw_nm_per_n
        moments[1, 2] += p.lift_yaw_nm_per_n
        self._thrust_directions = directions[motor_order]
        self._thrust_moments = moments[motor_order]
        self._inertia = np.array(self.params.inertia_kg_m2)
        self._wind = np.array(p.wind_m_s)
        self._linear_drag = np.array(self.params.linear_drag_n_s_m)
        self._quadratic_drag = np.array(self.params.quadratic_drag_n_s2_m2)
        self._angular_drag = np.array(self.params.angular_drag_nm_s)
        weight = self.params.mass_kg * GRAVITY_M_S2
        self._buoyancy = np.array([0., 0., weight * self.params.buoyancy_ratio])
        self._net_lift = np.array([0., 0., self._buoyancy[2] - weight])

    def _thrust(self, actuators):
        magnitude = self._max_thrust * np.abs(actuators)**self.params.thrust_exponent
        return np.copysign(magnitude, actuators)

    def _accelerations(self, velocity, omega, q, actuators):
        p = self.params
        attitude = _rotation(q)
        thrust = self._thrust(actuators)
        air_velocity = attitude.T @ (velocity - self._wind)
        force = thrust @ self._thrust_directions
        force -= (self._linear_drag + self._quadratic_drag * np.abs(air_velocity)) * air_velocity
        acceleration = (attitude @ force + self._net_lift) / p.mass_kg

        moment = thrust @ self._thrust_moments
        moment += _cross(p.buoyancy_center_m, attitude.T @ self._buoyancy)
        moment -= (self._angular_drag + p.quadratic_angular_drag_nm_s2 * np.abs(omega)) * omega
        angular_acceleration = (moment - _cross(omega, self._inertia * omega)) / self._inertia
        return acceleration, angular_acceleration

    def step(self, outputs: Sequence[float], dt_s: float) -> dict:
        """Hold four sketch channel values for 0..60 simulation seconds."""
        command = _vector(outputs, 4, "dry-run outputs") / 1000.
        minimum = -1000 if self.params.signed_outputs else 0
        if np.any((command < minimum / 1000.) | (command > 1.)):
            raise ValueError(f"dry-run outputs must be between {minimum} and 1000")
        if not np.isfinite(dt_s) or not 0. <= dt_s <= 60.:
            raise ValueError("dt_s must be between 0 and 60 seconds")
        if dt_s == 0.:
            return self.snapshot()
        count = ceil(dt_s / MAX_SUBSTEP_S)
        h = dt_s / count
        decay = -h / self.params.actuator_tau_s
        lag_half, lag_full = -np.expm1(decay / 2), -np.expm1(decay)
        position, velocity, omega, q = self._position, self._velocity, self._omega, self._q
        actuators = self._actuators
        # Explicit midpoint for the rigid body and exact held-command first-order motor lag.
        with np.errstate(over="raise", invalid="raise", divide="raise"):
            for _ in range(count):
                a, alpha = self._accelerations(velocity, omega, q, actuators)
                v_mid, omega_mid = velocity + (h/2)*a, omega + (h/2)*alpha
                q_mid = _rotate(q, (h/2)*omega)
                a, alpha = self._accelerations(
                    v_mid, omega_mid, q_mid, actuators + lag_half * (command - actuators),
                )
                position = position + h*v_mid
                velocity = velocity + h*a
                q = _rotate(q, h*omega_mid)
                omega = omega + h*alpha
                actuators = actuators + lag_full * (command - actuators)
        self._position, self._velocity, self._omega, self._q = position, velocity, omega, q
        self._actuators = actuators
        self._time += dt_s
        return self.snapshot()

    def snapshot(self) -> dict:
        """Pose and motor state. Heading is wrapped to ±180 degrees."""
        attitude = _rotation(self._q)
        forward = attitude[:, 0]
        return dict(
            time_s=self._time,
            position_m=self._position.tolist(),
            velocity_m_s=self._velocity.tolist(),
            quaternion_wxyz=self._q.tolist(),
            angular_velocity_rad_s=self._omega.tolist(),
            heading_deg=float(-np.degrees(np.arctan2(forward[1], forward[0]))),
            pitch_deg=float(np.degrees(np.arctan2(forward[2], np.hypot(*forward[:2])))),
            roll_deg=float(np.degrees(np.arctan2(attitude[2, 1], attitude[2, 2]))),
            actuator_fraction=self._actuators.tolist(),
            thrust_n=self._thrust(self._actuators).tolist(),
        )

    def render(self, width=320, height=240, *, lens=None, mount=None,
               balloons=None, goals=(), mount_datum_m=(0., 0., 0.)) -> Image.Image:
        """Render with mount translation relative to mount_datum_m (DTR forward/right/up)."""
        if (not isinstance(width, int) or not isinstance(height, int)
                or min(width, height) < 1):
            raise ValueError("image dimensions must be positive integers")
        lens = lens or LensModel.ideal_equidistant(width, height)
        if (lens.width, lens.height) != (width, height):
            lens = lens.scaled(width, height)
        mount = mount or CameraMount()
        balloons = default_balloons() if balloons is None else balloons
        attitude = _rotation(self._q)
        # Mount translation is in the DTR body frame (+Y right); plant uses +Y left.
        optical_center = _vector(mount_datum_m, 3, "mount_datum_m") + mount.translation
        origin = self._position + attitude @ (optical_center * DTR_TO_PLANT_BODY)
        mount_rotation = DTR_TO_PLANT_BODY[:, None] * mount.rotation
        attitude = attitude @ mount_rotation @ CAMERA_TO_DTR_BODY
        rays = _pixel_rays(width, height, tuple(lens.K.ravel()), tuple(lens.D.ravel())) @ attitude.T
        pixels, depth = _room_rgb(origin, rays)
        for goal in goals:
            _draw_goal(pixels, depth, origin, rays, goal)
        for balloon in balloons:
            _draw_balloon(pixels, depth, origin, rays, balloon)
        image = np.clip(pixels, 0, 255).astype(np.uint8).reshape(height, width, 3)
        return Image.fromarray(image)

    def fixture_truth(self, fixture, *, steering_datum_m=(0., 0., 0.)):
        """Scoring oracle only. Express the world fixture relative to the steering datum."""
        aim = np.array(fixture.position_m, dtype=float)
        if isinstance(fixture, TriangleGoal):
            # Centroid of the three physical vertices, above the box middle for apex-down.
            aim[2] += (1 if fixture.point_down else -1) * fixture.height_m / 6
        body = (_rotation(self._q).T @ (aim - self._position)) * DTR_TO_PLANT_BODY
        forward, right, up = body - _vector(steering_datum_m, 3, "steering_datum_m")
        return dict(world_m=aim.tolist(), body_m=[forward, right, up],
                    yaw_deg=float(np.degrees(np.arctan2(right, forward))),
                    elev_m=float(up), travel_m=float(np.hypot(forward, right)))


@lru_cache(maxsize=3)
def _pixel_rays(width, height, intrinsic, distortion):
    lens = LensModel(np.asarray(intrinsic).reshape(3, 3), distortion, (width, height))
    y, x = np.indices((height, width))
    return lens.rays(np.column_stack((x.ravel(), y.ravel())))


def _room_rgb(origin, rays):
    """Ray intersections with a simple, static indoor court. No dynamics boundaries."""
    safe_rays = np.where(np.abs(rays) > 1e-10, rays, np.nan)
    near = (ROOM_MIN - origin) / safe_rays
    far = (ROOM_MAX - origin) / safe_rays
    enter = np.fmax.reduce(np.fmin(near, far), axis=1)
    leave = np.fmin.reduce(np.fmax(near, far), axis=1)
    distance = np.where(enter > 0, enter, leave)
    parallel_outside = ((origin < ROOM_MIN) | (origin > ROOM_MAX)) & np.isnan(safe_rays)
    hit = (leave >= enter) & (distance > 0) & ~np.any(parallel_outside, axis=1)
    points = origin + np.where(hit, distance, 0.)[:, None] * rays
    x, y, z = points.T
    depth = np.where(hit, distance, np.inf)
    pixels = np.broadcast_to([105., 108., 114.], (len(rays), 3)).copy()
    wall = hit & (z > 0.001) & (z < 4.999)
    stripe = (z < 0.52) | ((z > 2.5) & (z < 2.65))
    panel = np.sin(11*x + 11*y) * 2.5 + 4*np.sin(z)
    pixels[wall] = np.where(stripe[wall, None], [69, 83, 96], [166, 171, 168]) + panel[wall, None]
    floor, ceiling = hit & (z <= 0.001), hit & (z >= 4.999)
    grain = 3*np.sin(20*y) + 2*np.cos(6*x + 22*y)
    pixels[floor] = [155, 126, 96] + grain[floor, None]
    markings = (np.abs(np.abs(y) - 2.5) < 0.035) | (np.abs(x - 4.) < 0.035)
    pixels[floor & markings] = [222, 221, 210]
    lights = ((x % 2.75) < 0.35) & ((np.abs(y) % 2.) < 0.7)
    pixels[ceiling] = np.where(lights[ceiling, None], [240, 240, 233], [128, 139, 143])
    return pixels, depth


def _draw_balloon(pixels, depth, origin, rays, balloon):
    radii = np.array([balloon.width_m, balloon.width_m, balloon.height_m]) / 2
    center = np.array(balloon.position_m)
    offset = (origin - center) / radii
    local_rays = rays / radii
    a = np.sum(local_rays**2, axis=1)
    b = local_rays @ offset
    c = offset @ offset - 1.
    discriminant = b*b - a*c
    half_chord = np.sqrt(np.maximum(0., discriminant))
    distance = np.where(c < 0., -b + half_chord, -b - half_chord) / a
    hit = (discriminant >= 0.) & (distance > 0.) & (distance < depth)
    normal = (offset + distance[hit, None] * local_rays[hit]) / radii
    normal /= np.linalg.norm(normal, axis=1, keepdims=True)
    light = np.array([-0.48, 0.20, 0.85])
    diffuse = np.maximum(normal @ light, 0.)
    specular = np.maximum(np.sum(normal * (light - rays[hit]), axis=1) * 0.5, 0.)**24
    pixels[hit] = (0.60 + 0.39*diffuse[:, None]) * balloon.color + 72*specular[:, None]
    depth[hit] = distance[hit]


def _draw_goal(pixels, depth, origin, rays, goal):
    angle = np.radians(goal.heading_deg % 360)
    cosine, sine = np.cos(angle), np.sin(angle)
    normal = np.array([cosine, -sine, 0.])
    across = np.array([sine, cosine, 0.])
    center = np.array(goal.position_m)
    denominator = rays @ normal
    distance = np.divide((center - origin) @ normal, denominator,
                         out=np.full(len(rays), np.inf), where=np.abs(denominator) > 1e-10)
    candidates = np.flatnonzero((distance > 0.) & (distance < depth))
    relative = (origin - center) + rays[candidates] * distance[candidates, None]
    border = candidates[goal._border_mask(relative @ across, relative[:, 2])]
    pixels[border] = goal.color
    depth[border] = distance[border]
