"""Aft avionics and top battery trim for layouts D and E, in millimetres.

Installed coordinates are deck X, negative deck Y, and deck Z. The source
datums are sim3d/layout_model.py and airframe_3d_primitives.json. Board fit
geometry uses Seeed's XIAO ESP32S3 v2 drawing and Adafruit's #4646 Rev D
Eagle drawing. Connector mating and cable bends are nominal gauges.
"""
from functools import lru_cache
from itertools import combinations
from math import atan2, cos, dist, hypot, pi, sin

import cadquery as cq


FLOOR_Z = -44.45
TOP_DECK_Z = 6.0
GUARD_RADIUS = 53.0
GUARD_ALLOWANCE = 2.5
XIAO_DATUM = (-72.0, -32.0, -9.0)
IMU_DATUM = (-72.0, 24.0, -8.0)
IMU_FACE_Z = -8.8
IMU_BACK_Z = -7.2
PCB_X, PCB_Y = 25.4, 20.32
IMU_HOLES = ((-82.16, 16.38), (-61.84, 16.38), (-82.16, 31.62), (-61.84, 31.62))
IMU_KEY = (-65.65, 31.62)
QT_FACE_X = -59.746
QT_Y = 24.0
QT_EXTENT = 4.06
QT_SERVICE_STROKE = 4.0
USB_FACE_Y = -44.004
USB_STROKE = 8.0
BATTERY_X = -131.5
TRIM_X = (-141.5, -136.5, BATTERY_X, -126.5, -120.0)
RAIL_Y = 20.0
RAIL_X = (-149.7, -109.3)
SLED_Z = 7.91
PACK_Z = 11.35
LOCK_Y = 42.0
CABLE_RADIUS = 0.8

# Physical pin positions from the top, with USB outboard. The XIAO firmware
# drives the QT device over Wire1 using D2 as SDA and D10 as SCL.
XIAO_PINS = {
    "D2": (-64.38, -34.54, -22.0),
    "D10": (-79.62, -32.0, -22.0),
    "3V3": (-79.62, -34.54, -22.0),
    "GND": (-79.62, -37.08, -22.0),
}


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY", origin=(x0, y0, z0)).box(
        x1 - x0, y1 - y0, z1 - z0, centered=(False, False, False)
    )


def _pin(x, y, z, radius, height):
    return cq.Workplane("XY", origin=(x, y, z)).circle(radius).extrude(height)


def _yz(points, x, length):
    return cq.Workplane("YZ", origin=(x, 0, 0)).polyline(points).close().extrude(length)


def _xz(points, y, width):
    return cq.Workplane("XZ", origin=(0, y, 0)).polyline(points).close().extrude(width)


def _xy(points, z, height):
    return cq.Workplane("XY", origin=(0, 0, z)).polyline(points).close().extrude(height)


def _union(shapes):
    built, *remaining = shapes
    for shape in remaining:
        built = built.union(shape)
    return built


def _compound(shapes):
    return cq.Workplane(obj=cq.Compound.makeCompound([wp.val() for wp in shapes]))


def _bedzero(part, invert=False):
    if invert:
        part = part.rotate((0, 0, 0), (1, 0, 0), 180)
    bounds = part.val().BoundingBox()
    return part.translate((-bounds.xmin, -bounds.ymin, -bounds.zmin))


def _round_seat(x, y, z, board_back, hole):
    tip = (cq.Workplane("XY", origin=(x, y, z)).circle(0.91)
           .workplane(offset=0.33).circle(1.171).loft(ruled=True))
    pin = _pin(x, y, z + 0.33, 1.171, board_back - z - 0.30).union(tip)
    if hole == "diamond":
        # Relieve along X to absorb pitch tolerance while establishing Y.
        pin = pin.intersect(_box(x - 0.75, x + 0.75, y - 2, y + 2, z - 0.1, board_back + 0.1))
    return pin


def _xiao_mount(released=False):
    x, y, face = XIAO_DATUM
    back = face + 1.6
    parts = [
        _box(x - 10.8, x - 7.6, y - 11.7, y + 11.8, -1.6, 0),
        _box(x + 7.6, x + 10.8, y - 11.7, y + 11.8, -1.6, 0),
        _box(x - 10.8, x + 10.8, y + 8.8, y + 11.8, -1.6, 0),
    ]
    for side in (-1, 1):
        for by in (y - 7.36, y + 7.16):
            # Seats contact the PCB corners beyond the GPIO row. The deeper
            # snap faces project from outside the solder and connector fields.
            seat_x = x + side * 8.8
            parts.append(_box(seat_x - 0.85, seat_x + 0.85, by - 0.73, by + 0.73, back, -1.45))
        ledge = [(8.99, -0.8), (10.30, -0.8), (10.30, face - 1.35),
                 (9.32, face - 1.35), (8.23, face - 0.26), (8.23, face - 0.14),
                 (8.99, face - 0.14)]
        claw_y = y + side * 9.69
        profile = [(x + side * (u + (0.95 * min(1, (-z - 0.8) / 8) if released else 0)), z)
                   for u, z in ledge]
        parts.append(_xz(profile, claw_y + 0.76, 1.52))
    # End stops use the two PCB shoulders above the overmold. The USB-end
    # stop sits outside the gauge's +/- 8 mm width.
    parts += [
        _box(x - 9.7, x - 8.13, y - 11.7, y - 10.64, face + 0.1, -1.45),
        _box(x + 8.13, x + 9.7, y - 11.7, y - 10.64, face + 0.1, -1.45),
        _box(x - 9.7, x - 7.7, y + 10.64, y + 11.8, face + 0.1, -1.45),
        _box(x + 7.7, x + 9.7, y + 10.64, y + 11.8, face + 0.1, -1.45),
    ]
    return _union(parts)


_GLYPHS = {
    "+": ("35", "17"), "X": ("08", "26"), "F": ("602", "35"),
    "W": ("06482",), "D": ("0675210",), "B": ("206875430", "34"),
    "N": ("6082",), "O": ("026840",), "0": ("026840",),
    "5": ("2035876",),
}


def _legend(text, x, y):
    # Molded strokes, readable from below, with their baseline inboard.
    shapes = []
    for char in text:
        for path in _GLYPHS.get(char, ()):
            for a, b in zip(path, path[1:]):
                p, q = [(x + int(n) % 3 * 0.87, y + int(n) // 3 * 1.05) for n in (a, b)]
                dx, dy = q[0] - p[0], q[1] - p[1]
                stroke = _box(-0.34, hypot(dx, dy) + 0.34, -0.34, 0.34, -2.1, -1.49)
                shapes.append(stroke.rotate((0, 0, 0), (0, 0, 1), atan2(dy, dx) * 180 / pi)
                              .translate((*p, 0)))
        x += 1.45 if char == " " else 2.96
    return shapes


def _imu_mount(released=False):
    parts = [
        _box(-86, -58, 10.3, 16.1, -1.6, 0),
        _box(-86, -58, 31.5, 37.7, -1.6, 0),
        _box(-85.2, -82.5, 15.5, 32, -1.6, 0),
        _box(-61.5, -58.8, 15.5, 32, -1.6, 0),
    ]
    for index, (x, y) in enumerate(IMU_HOLES[:3]):
        parts.append(_pin(x, y, IMU_BACK_Z, 2.2, 5.68))
        if index < 2:
            parts.append(_round_seat(x, y, -8.45, IMU_BACK_Z, ("round", "diamond")[index]))
    # This loose index pin enters an outer JP3 hole present only on the six-
    # pin edge, so the symmetric mounting-hole pattern cannot reverse the PCB.
    kx, ky = IMU_KEY
    parts.append(_pin(kx, ky, -6.7, 1.5, 5.25))
    parts.append(_pin(kx, ky, -8.15, 0.40, 1.51))
    for x, side in ((-77.5, -1), (-66.5, 1)):
        section = [(10.45, -1.50), (11.92, -1.50), (11.92, -10.35),
                   (10.82, -10.35), (9.33, -8.96), (9.33, -8.92),
                   (10.45, -8.92)]
        profile = [(24 + side * (u + (1.1 * min(1, (-z - 1.5) / 7) if released else 0)), z)
                   for u, z in section]
        parts.append(_yz(profile, x - 1.1, 2.2))
    # Print the deck faces against the bed and grow both legends below it.
    parts += _legend("+X FWD", -81.4, 11.7)
    parts += _legend("BNO055", -81.4, 35.1)
    return _union(parts)


def _rail_profile(y):
    offsets = [(-1.35, 7.39), (1.35, 7.39), (1.35, 7.9), (2.5, 9.05),
               (1.34, 10.21), (-1.34, 10.21), (-2.5, 9.05), (-1.35, 7.9)]
    return [(y + dy, z) for dy, z in offsets]


def _rail(left):
    y = RAIL_Y if left else -RAIL_Y
    x0, x1 = RAIL_X
    sole = _box(x0, x1, y - 4, y + 4, TOP_DECK_Z, 7.4)
    rail = _yz(_rail_profile(y), x0, x1 - x0)
    part = sole.union(rail)
    if left:
        # Open-sided index detents are directly printable. The spring tooth
        # bears on their two X walls at each trim position.
        rack = _box(-145, -116.1, LOCK_Y - 2.3, LOCK_Y, 6, 10.38)
        for x in TRIM_X:
            rack = rack.cut(_box(x - 1.42, x + 1.42, LOCK_Y - 1.65, LOCK_Y + 0.1, 7.58, 10.5))
        for x in (-141, -120):
            part = part.union(_box(x - 2, x + 2, y + 3.8, LOCK_Y - 1.9, 6, 7.4))
        part = part.union(rack)
    return part


def _lock_leaf(released):
    # From the pack's left end, squeeze the paddle toward the outer rail
    # edge to pull the tooth clear. At rest, loads are borne in shear.
    x = BATTERY_X
    shift = 1.65 if released else 0.0
    xy = [(x + 13.0, 43.6), (x + 2.15, 42.55 + shift), (x + 1.25, 42.55 + shift),
          (x + 1.25, 40.8 + shift), (x - 1.25, 40.8 + shift), (x - 1.25, 43.55 + shift),
          (x - 5.15, 43.55 + shift), (x - 5.85, 44.25 + shift), (x - 5.85, 47.45 + shift),
          (x - 4.8, 48.50 + shift), (x + 5.3, 48.50 + shift), (x + 6.2, 47.60 + shift),
          (x + 6.2, 44.42 + shift), (x + 13.0, 45.05)]
    return _xy(xy, SLED_Z, 2.40)


def _battery_sled(released=False):
    x = BATTERY_X
    parts = [_box(x - 8.0, x + 8.0, -34.5, 35.7, SLED_Z, PACK_Z)]
    for edge in (-34.0, 34.0):
        parts.append(_box(x - 13.5, x + 13.5, edge - 0.8, edge + 0.8, SLED_Z, PACK_Z))
    for y in (-RAIL_Y, RAIL_Y):
        shoe = _box(x - 7.0, x + 7.0, y - 4.3, y + 4.3, SLED_Z, PACK_Z)
        parts.append(shoe)
    for y in (-9.0, 9.0):
        # The soft straps run in X through these Z slots and back below the
        # sled. The two glue rails leave the underside of each strap clear.
        branch = _box(x - 21.65, x + 21.65, y - 5.5, y + 5.5, SLED_Z, PACK_Z)
        for edge in (-19.75, 19.75):
            branch = branch.cut(_box(x + edge - 0.85, x + edge + 0.85, y - 4.15, y + 4.15,
                                    SLED_Z - 0.1, PACK_Z + 0.1))
        parts.append(branch)
        for edge in (-18.30, 18.30):
            parts.append(_box(x + edge - 0.55, x + edge + 0.55, y - 3.25, y + 3.25,
                              PACK_Z - 0.1, PACK_Z + 2.10))
    # Leave the right (negative CAD Y) battery lead window free.
    for edge in (-13, 13):
        for sign in (-1, 1):
            y0, y1 = sorted((sign * 12.8, sign * 38.0))
            parts.append(_box(x + edge - 1.25, x + edge + 1.25, y0, y1, SLED_Z, PACK_Z))
            y0, y1 = sorted((sign * 36.25, sign * 38.0))
            parts.append(_box(x + edge - 1.25, x + edge + 1.25, y0, y1, PACK_Z - 0.1, PACK_Z + 2.1))
    # The arm reaches around the forward end of the rack even at the
    # rearmost index. Its entire outline starts on the print bed.
    arm = [(11.75, 36.8), (13.8, 36.8), (27.4, 37.0), (27.4, 45.10),
           (12.1, 45.1), (12.4, 43.5), (25.7, 43.5), (25.7, 38.5),
           (11.75, 38.5)]
    parts.append(_xy([(x + dx, y) for dx, y in arm], SLED_Z, PACK_Z - SLED_Z))
    parts.append(_lock_leaf(released))
    sled = _union(parts)
    for y in (-RAIL_Y, RAIL_Y):
        socket = [(-1.70, SLED_Z - 0.1), (1.70, SLED_Z - 0.1), (1.70, 7.97),
                  (2.91, 9.14), (1.23, 10.82), (-1.23, 10.82), (-2.91, 9.14), (-1.70, 7.97)]
        sled = sled.cut(_yz([(y + dy, z) for dy, z in socket], x - 15.0, 30.0))
    return sled


def _battery(x):
    return _box(x - 17.5, x + 17.5, -36, 36, PACK_Z, PACK_Z + 18.5)


def _power_leads(x):
    return _box(x - 10, x + 10, -50, -36, PACK_Z + 3.25, PACK_Z + 15.25)


def _xiao_refs():
    x, y, face = XIAO_DATUM
    pcb = _box(x - 8.9, x + 8.9, y - 10.5, y + 10.5, face, face + 1.6)
    board = {
        "xiao-pcb": pcb,
        "xiao-usbc-receptacle": _box(x - 4.462, x + 4.478, USB_FACE_Y, y - 4.704, -8.39, -4.19),
        "xiao-rf-shield": _box(x - 6.3, x + 6.3, y - 3.767, y + 6.833, -7.4, -5.4),
        "xiao-ufl": _box(x + 3.177, x + 6.277, y + 7.26, y + 10.26, -7.4, -6.15),
        "xiao-boot-switch": _box(x - 6.724, x - 5.124, y - 10.19, y - 7.59, -7.4, -6.67),
        "xiao-reset-switch": _box(x + 5.134, x + 6.734, y - 10.21, y - 7.61, -7.4, -6.67),
    }
    for side, label in ((-1, "aft"), (1, "forward")):
        pin_x = x + side * 7.62
        pins = [_box(pin_x - 0.32, pin_x + 0.32, yy - 0.32, yy + 0.32, -14.9, -9.0)
                for yy in (y - 7.62 + 2.54 * i for i in range(7))]
        board[f"xiao-pins-{label}"] = _compound(pins)
        board[f"xiao-housing-{label}"] = _box(pin_x - 1.20, pin_x + 1.20, y - 8.82,
                                             y + 8.82, -22.0, -9.01)
    # The nominal 16x25x12 body seats at the receptacle mouth and translates
    # straight toward the right over a continuous 8 mm stroke.
    gauge = _box(x - 8, x + 8, USB_FACE_Y - 25, USB_FACE_Y, -12.30, -0.30)
    board["xiao-usbc-service-gauge"] = gauge
    board["xiao-usbc-service-sweep"] = _box(x - 8, x + 8, USB_FACE_Y - 25 - USB_STROKE,
                                          USB_FACE_Y, -12.30, -0.30)
    return board


def _imu_refs():
    x, y, _ = IMU_DATUM
    pcb = _box(x - PCB_X / 2, x + PCB_X / 2, y - PCB_Y / 2, y + PCB_Y / 2, IMU_FACE_Z, IMU_BACK_Z)
    pcb = pcb.edges("|Z").fillet(2.54)
    holes = [(tx, ty, 1.25) for tx, ty in IMU_HOLES]
    holes += [(x + form, y + offset, 0.5) for offset, offsets in (
        (-7.62, (-3.81, -1.27, 1.27, 3.81)),
        (7.62, (-6.35, -3.81, -1.27, 1.27, 3.81, 6.35)),
    ) for form in offsets]
    for tx, ty, radius in holes:
        pcb = pcb.cut(_pin(tx, ty, IMU_FACE_Z - 0.1, radius, 1.8))
    refs = {
        "imu-bno055-pcb": pcb,
        "imu-bno055-chip": _box(x - 0.762 - 1.9, x - 0.762 + 1.9,
                                y + 1.27 - 2.6, y + 1.27 + 2.6, -9.94, IMU_FACE_Z),
    }
    for label, sign in (("aft", -1), ("forward", 1)):
        face = x + sign * (QT_FACE_X - x)
        x0, x1 = sorted((face, face - sign * 4.30))
        refs[f"imu-qt-receptacle-{label}"] = _box(x0, x1, y - 3.1, y + 3.1, -11.70, IMU_FACE_Z)
        x0, x1 = sorted((face, face + sign * QT_EXTENT))
        if label == "forward":
            refs["imu-qt-plug"] = _box(x0, x1, y - 3.05, y + 3.05, -11.51, -8.8)
        x0, x1 = sorted((face, face + sign * 12))
        refs[f"imu-qt-relief-{label}"] = _box(x0, x1, y - 3.3, y + 3.3, -11.9, -8.58)
        x0, x1 = sorted((face, face + sign * (QT_EXTENT + QT_SERVICE_STROKE)))
        refs[f"imu-qt-mating-sweep-{label}"] = _box(x0, x1, y - 3.3, y + 3.3, -11.9, -8.58)
    return refs


def _cable_points():
    exit_x, z = QT_FACE_X + QT_EXTENT, -10.15
    bend = 2.45
    # The plug leaves in +X and makes a compact U-turn before coming inboard
    # across the gutter. The bend radius is a nominal routing assumption.
    arc = [(exit_x + bend * sin(t * pi / 8), QT_Y - bend + bend * cos(t * pi / 8), z)
           for t in range(9)]
    next_x = -65.5
    arc += [(next_x + 3 - 3 * sin(t * pi / 8), QT_Y - 2 * bend - 3 + 3 * cos(t * pi / 8), z)
            for t in range(5)]
    return arc + [(next_x, 7.0, -11.4), (next_x, -7.5, -16.3), (-71.5, -18.0, -24.0)]


def _fanout():
    # Approach the terminals from below, with bends below the connector
    # housings and with the center gutter separate from the power leads.
    start = _cable_points()[-1]
    return {pin: [start, (x, -22, -25), (x, y, -24), (x, y, z)]
            for pin, (x, y, z) in XIAO_PINS.items()}


def _cable(points, radius):
    segments = []
    for start, end in zip(points, points[1:]):
        axis = cq.Vector(*end).sub(cq.Vector(*start))
        segments.append(cq.Solid.makeCylinder(radius, axis.Length, cq.Vector(*start), axis))
    for x, y, z in points[1:-1]:
        segments.append(cq.Solid.makeSphere(radius, cq.Vector(x, y, z), angleDegrees1=-90))
    return cq.Workplane(obj=cq.Compound.makeCompound(segments))


def _choices(mode):
    if mode not in ("D", "E"):
        raise ValueError(f"Unknown split-deck layout {mode!r}")


@lru_cache(maxsize=2)
def parts(mode):
    """Return each solid as installed and translated from its best print face."""
    _choices(mode)
    built = {
        "xiao-aft-cradle": (_xiao_mount(), True),
        "bno055-qt-cradle": (_imu_mount(), True),
        "battery-trim-left-rail": (_rail(True), False),
        "battery-trim-right-rail": (_rail(False), False),
        "battery-trim-sled": (_battery_sled(), False),
    }
    return {name: (shape, _bedzero(shape, invert)) for name, (shape, invert) in built.items()}


@lru_cache(maxsize=2)
def refs(mode):
    """Fit proxies. Names containing sweep, gauge, or relief denote service space."""
    _choices(mode)
    r = {**_xiao_refs(), **_imu_refs()}
    r["imu-qt-gutter-lead"] = _cable(_cable_points(), CABLE_RADIUS)
    for pin, points in _fanout().items():
        r[f"imu-qt-to-xiao-{pin.lower()}"] = _cable(points, 0.43)
    r["imu-prewire-12mm-relief-gauge"] = r["imu-qt-relief-forward"].translate((0, 11, -7))
    r["battery-62g-transverse"] = _battery(BATTERY_X)
    r["battery-power-leads-right"] = _power_leads(BATTERY_X)
    r["battery-pack-trim-sweep"] = _box(TRIM_X[0] - 17.5, TRIM_X[-1] + 17.5,
                                       -36, 36, PACK_Z, PACK_Z + 18.5)
    r["battery-power-leads-trim-sweep"] = _box(TRIM_X[0] - 10, TRIM_X[-1] + 10,
                                              -50, -36, PACK_Z + 3.25, PACK_Z + 15.25)
    return r


def _overlap(first, second):
    a, b = first.val(), second.val()
    ab, bb = a.BoundingBox(), b.BoundingBox()
    ranges = ((ab.xmin, ab.xmax, bb.xmin, bb.xmax),
              (ab.ymin, ab.ymax, bb.ymin, bb.ymax),
              (ab.zmin, ab.zmax, bb.zmin, bb.zmax))
    if any(min(a1, b1) - max(a0, b0) <= 1e-6 for a0, a1, b0, b1 in ranges):
        return 0.0
    return a.intersect(b).Volume()


def _distance(first, second):
    return first.val().distance(second.val())


def _airframe():
    return {
        "aft deck": _box(-150, -52, -50.5, 50.5, 0, 6),
        "left side rail": _box(-150, 160, 50.5, 57.15, 0, 8),
        "right side rail": _box(-150, 160, -57.15, -50.5, 0, 8),
        "left aft leg": _box(-148, -138, 46.5, 53.5, FLOOR_Z, 0),
        "right aft leg": _box(-148, -138, -53.5, -46.5, FLOOR_Z, 0),
        "aft crossbar": _box(-154, -144, -108, 108, -13.5, -2.5),
        "left arch leg": _box(-84, -66, 15.4, 23.4, 6, 42.3),
        "right arch leg": _box(-84, -66, -23.4, -15.4, 6, 42.3),
        "arch bridge": _box(-84, -66, -23.4, 23.4, 34, 42.3),
    }


def _contacts(objects, targets):
    contacts = {}
    for first, a in objects.items():
        for second, b in targets.items():
            volume = _overlap(a, b)
            if volume > 0.001:
                contacts[f"{first} / {second}"] = round(volume, 4)
    return contacts


def _sample_contacts(objects, obstacles, path):
    results = {}
    for delta in path:
        shifted = {name: part.translate(delta) for name, part in objects.items()}
        hits = _contacts(shifted, obstacles)
        if hits:
            results[str(delta)] = hits
    return results


def _bearing_overlap(first, second, shift):
    """Measure two-way lost motion to the lock, without moving the fixed rails."""
    lo, hi = 0.0, 0.35
    for _ in range(10):
        mid = (lo + hi) / 2
        if _overlap(first.translate((shift * mid, 0, 0)), second) > 1e-5:
            hi = mid
        else:
            lo = mid
    return hi


def _check_trim(mounted, r, airframe):
    left, right, sled = [mounted[name] for name in (
        "battery-trim-left-rail", "battery-trim-right-rail", "battery-trim-sled")]
    moving = _battery_sled(released=True)
    lock = _lock_leaf(False)
    range_mm = TRIM_X[-1] - TRIM_X[0]
    # Check the released carriage at quarter-millimetre X intervals.
    # Guard/airframe checks use conservative pack and power-lead boxes.
    battery_contacts = _contacts(
        {n: shape for n, shape in r.items() if n.startswith("battery") and "sweep" in n}, airframe
    )
    sample_x = [TRIM_X[0] + 0.25 * i for i in range(int(range_mm / 0.25) + 1)]
    sled_max = max(_overlap(moving.translate((x - BATTERY_X, 0, 0)), rail)
                   for x in sample_x for rail in (left, right))
    lock_at_x = {}
    for x in TRIM_X:
        delta = (x - BATTERY_X, 0, 0)
        locked = lock.translate(delta)
        lock_at_x[str(x)] = {
            "engaged_fore_aft": all(_overlap(locked.translate((sign * 0.35, 0, 0)), left) > 0.3
                                    for sign in (-1, 1)),
            "total_fore_aft_play_mm": round(sum(_bearing_overlap(locked, left, sign)
                                                for sign in (-1, 1)), 3),
            "locked_sled_collision_mm3": round(_overlap(sled.translate(delta), left), 4),
        }
    # The rails occupy Y = +/-16..24. Both straps can be threaded after
    # glue-up through the open underside at Y = +/-4.85..13.15.
    strap_headroom = _distance(
        _box(BATTERY_X - 20.6, BATTERY_X + 20.6, 4.85, 13.15, SLED_Z, PACK_Z),
        airframe["aft deck"],
    )
    return {
        "pack_dimensions_mm": [35.0, 72.0, 18.5],
        "pack_mass_g": 62,
        "pack_bottom_z_mm": PACK_Z,
        "pack_raise_from_study_mm": round(PACK_Z - TOP_DECK_Z, 2),
        "trim_index_deck_x_mm": list(TRIM_X),
        "continuous_travel_mm": range_mm,
        "travel_interval_sample_mm": 0.25,
        "released_sled_max_rail_intersection_mm3": round(sled_max, 5),
        "locked_positions": lock_at_x,
        "minimum_engaged_rail_length_mm": round(min(
            min(x + 8, RAIL_X[1]) - max(x - 8, RAIL_X[0]) for x in TRIM_X), 3),
        "rear_pack_overhang_mm": round(-150 - (TRIM_X[0] - 17.5), 2),
        "rail_max_bonded_y_mm": LOCK_Y,
        "rail_bonded_x_range_mm": list(RAIL_X),
        "strap_slots_mm": [1.7, 8.3],
        "strap_under_sled_headroom_mm": round(strap_headroom, 3),
        "strap_installation": "Thread two soft 8 mm straps through the vertical slots and return below the sled. The glued rails sit at Y = +/-20 mm, outside both strap lanes.",
        "bonding": "Bond both rails to Z=6 at the stated pad bounds, with the rack at positive CAD Y. Use the sled to align and verify free travel before the adhesive sets.",
        "pack_and_lead_airframe_collisions_mm3": battery_contacts,
        "imu_pcb_distance_mm_at_forward_trim": round(
            _distance(r["imu-bno055-pcb"], _battery(TRIM_X[-1])), 2),
        "imu_chip_distance_mm_at_forward_trim": round(
            _distance(r["imu-bno055-chip"], _battery(TRIM_X[-1])), 2),
    }


@lru_cache(maxsize=2)
def checks(mode):
    """Return CAD fit measurements and explicit bench dependencies."""
    mounted = {name: poses[0] for name, poses in parts(mode).items()}
    r = refs(mode)
    airframe = _airframe()
    guard = _pin(0, 0, -60, GUARD_RADIUS + GUARD_ALLOWANCE, 160)
    installed = {**mounted, **{name: wp for name, wp in r.items()
                               if not any(term in name for term in ("sweep", "gauge", "relief"))}}
    min_guard = min((_distance(shape, guard), name) for name, shape in installed.items())
    min_z = min((shape.val().BoundingBox().zmin, name) for name, shape in installed.items())
    usb = r["xiao-usbc-service-sweep"]
    usb_targets = {**airframe, **mounted, **{k: v for k, v in installed.items()
                                            if k.startswith(("imu-", "xiao-"))}}
    plug = r["imu-qt-plug"]
    imu = r["imu-bno055-pcb"]
    imu_clear_pose = (0, 11.0, -7.0)
    imu_bench_pull = r["imu-prewire-12mm-relief-gauge"]
    service_bodies = {name: r[name] for name in (
        "imu-bno055-pcb", "imu-bno055-chip", "imu-qt-receptacle-aft",
        "imu-qt-receptacle-forward", "imu-qt-plug"
    )}
    service_obstacles = {**airframe, "released IMU cradle": _imu_mount(released=True),
                         "xiao-aft-cradle": mounted["xiao-aft-cradle"], "guard": guard}
    service_path = [(0, 0, -i * 0.5) for i in range(15)]
    service_path += [(0, i * 0.5, -7) for i in range(1, 23)]
    service_contacts = _sample_contacts(service_bodies, service_obstacles, service_path)
    xiao_service_bodies = {name: part for name, part in installed.items()
                           if name.startswith("xiao-") and name not in mounted}
    xiao_service_obstacles = {**airframe, "released XIAO cradle": _xiao_mount(released=True),
                              "BNO055 cradle": mounted["bno055-qt-cradle"], "guard": guard}
    xiao_drop_contacts = _sample_contacts(xiao_service_bodies, xiao_service_obstacles,
                                          [(0, 0, -0.5 * i) for i in range(9)])
    line = _cable_points()
    trunk_length = sum(dist(a, b) for a, b in zip(line, line[1:]))
    lengths = {name: round(trunk_length + sum(dist(a, b) for a, b in zip(tail, tail[1:])), 2)
               for name, tail in _fanout().items()}
    exit_point = line[0]
    collisions = _contacts(mounted, {name: wp for name, wp in installed.items() if name not in mounted})
    cross_contacts = _contacts(mounted, airframe)
    for a, b in combinations(mounted, 2):
        volume = _overlap(mounted[a], mounted[b])
        if volume > 0.001:
            collisions[f"{a} / {b}"] = round(volume, 4)
    return {
        "mode": mode,
        "contacts_with_print_parts_mm3": collisions,
        "print_airframe_collisions_mm3": cross_contacts,
        "installed_min_guard_gap_beyond_r55_5_mm": round(min_guard[0], 3),
        "installed_guard_nearest": min_guard[1],
        "installed_min_floor_gap_mm": round(min_z[0] - FLOOR_Z, 3),
        "installed_floor_nearest": min_z[1],
        "xiao": {
            "datum_cad_xyz_mm": list(XIAO_DATUM),
            "usb_direction_deck": "+Y right",
            "usb_gauge_mm": [16, 25, 12],
            "usb_pull_mm": USB_STROKE,
            "usb_deck_gap_mm": round(-usb.val().BoundingBox().zmax, 3),
            "usb_guard_gap_beyond_r55_5_mm": round(_distance(usb, guard), 3),
            "usb_sweep_contacts_mm3": _contacts({"USB-C gauge sweep": usb}, usb_targets),
            "cradle_removal_drop_mm": 4.0,
            "cradle_removal_sample_step_mm": 0.5,
            "cradle_removal_contacts_mm3": xiao_drop_contacts,
            "cradle_release": "Unplug USB and the wire harnesses; flex diagonally opposed catches outward and lower the board.",
        },
        "bno055": {
            "datum_cad_xyz_mm": list(IMU_DATUM),
            "physical_revision": "Adafruit 4646 Rev D STEMMA QT, bare PCB",
            "eagle_position_transform": "CAD (X,Y)=(-84.7+EagleX,34.16-EagleY) in mm.",
            "eagle_orientation_key": "JP3 outer pad at Eagle (19.05, 2.54), CAD (-65.65, 31.62).",
            "eagle_forward_socket": "CONN3 at Eagle (22.86, 10.16), normal +CAD X.",
            "eagle_bno055_package": "U$2 at Eagle (11.938, 8.89), R270 on its component face.",
            "placement": "Component face down. Plug in +X socket.",
            "chip_axes": "Bench-verify with known rotations after installing; chassis mark +X FWD.",
            "rigid_z_contact_count": 3,
            "in_plane_constraints": "Round pilot plus X-relieved diamond pilot. JP3 orientation key.",
            "nominal_play_mm": [0.158, 0.158, 0.12],
            "mount_only_relief_each_end_mm": 12,
            "relief_vs_carrier_mm3": {
                end: round(_overlap(r[f"imu-qt-relief-{end}"], mounted["bno055-qt-cradle"]), 4)
                for end in ("forward", "aft")
            },
            "in_place_12mm_forward_gauge_guard_intersection_mm3":
                round(_overlap(r["imu-qt-relief-forward"], guard), 4),
            "nominal_4mm_forward_mating_guard_gap_mm":
                round(_distance(r["imu-qt-mating-sweep-forward"], guard), 3),
            "prewire_service_cad_delta_mm": list(imu_clear_pose),
            "prewire_service_step_mm": 0.5,
            "prewire_service_path_contacts_mm3": service_contacts,
            "prewire_service": "Release both catches; lower 7 mm, translate 11 mm toward +CAD Y, plug, reverse to seat.",
            "prewire_12mm_service_contacts_mm3": _contacts(
                {"shifted QT pull": imu_bench_pull}, {**airframe, **mounted, "guard": guard}
            ),
            "prewire_board_guard_gap_mm": round(_distance(imu.translate(imu_clear_pose), guard), 3),
            "prewire_plug_guard_gap_mm": round(_distance(plug.translate(imu_clear_pose), guard), 3),
            "wire_exit_cad_xyz_mm": list(exit_point),
            "direct_pin_distances_mm": {name: round(dist(exit_point, xyz), 2)
                                        for name, xyz in XIAO_PINS.items()},
            "route_pin_lengths_mm": lengths,
            "wire_working_slack_mm": 15,
            "minimum_wire_free_length_mm": round(max(lengths.values()) + 15, 1),
            "56mm_wire_reaches_all_pins": max(lengths.values()) <= 56,
            "gutter_deck_crossing_center_mm": [-65.5, 0],
            "compact_qt_u_bend_radius_mm": 2.45,
            "bench_checks": "Verify bend flexibility, snap force, strain relief, usable wire length and axis sign.",
        },
        "battery": _check_trim(mounted, r, airframe),
    }
