"""Split-deck Frank-S01 mounts and CSI routes, in CAD millimetres.

CAD axes are deck X, reflected deck Y, and deck Z. The origin is the lift
axis at the deck underside. A positive index rotates the lens down.
"""

from functools import lru_cache
from math import acos, copysign, cos, degrees, hypot, pi, radians, sin

import cadquery as cq


HEAD = {"D": (184.0, 16.0, -20.5), "E": (277.5, 0.0, -16.0)}
CSI_X, CSI_Z = 151.5, -15.5
RADIUS = 5.25
WIDTH, THICKNESS = 12.5, 0.20
STIFF = 5.0
LONG_RUN_Z = -27.5
KEEPER_STATIONS = (193.5, 217.5)
CROSSBAR_X = (158.0, 168.0)
CROSSBAR_BOTTOM = -13.5
FLOOR = -44.45
D_GLUE_FACE = (147.0, 157.4, 34.0, 44.4, 0.0)
E_GLUE_FACES = ((269.5, 275.4, -17.2, -11.6, 5.0),
                (269.5, 275.4, 11.6, 17.2, 5.0))


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY", origin=(x0, y0, z0)).box(
        x1 - x0, y1 - y0, z1 - z0, centered=(False, False, False)
    )


def _xy(outline, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(outline).close().extrude(z1 - z0)


def _xz(outline, y0, y1):
    return cq.Workplane("XZ", origin=(0, y1, 0)).polyline(outline).close().extrude(y1 - y0)


def _yz(outline, x0, x1):
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(outline).close().extrude(x1 - x0)


def _pose(mode, angle):
    if mode not in HEAD or angle not in ((0, 15) if mode == "D" else (0,)):
        raise ValueError(f"Unsupported split camera datum: {mode}, {angle}")
    return HEAD[mode]


def _head_shape(shape, mode, angle):
    center = _pose(mode, angle)
    return shape.rotate((0, 0, 0), (0, 1, 0), angle).translate(center)


def _head_point(x, z, mode, angle):
    hx, y, hz = _pose(mode, angle)
    q = radians(angle)
    return hx + x * cos(q) + z * sin(q), y, hz - x * sin(q) + z * cos(q)


def _to_bed(shape, axis=(0, 0, 1), angle=0):
    posed = shape.rotate((0, 0, 0), axis, angle) if angle else shape
    return posed.translate((0, 0, -posed.val().BoundingBox().zmin))


def _d_receiver():
    # This cantilever grows from the diagonal floor up to its deck bond.
    # Its vertical root stays outside the cassette and behind the crossbar.
    floor = _xy(
        [(149.5, 36), (154, 34), (170, 33), (173, 27), (172, 20), (172, 7.2),
         (185, 7.2), (185, 24.5), (179, 26), (175, 42.75), (149.5, 43)],
        -30.6, -28.3,
    )
    web = _xz(
        [(149.5, -29), (173.4, -29), (173.4, -25.7), (157.2, -21.2),
         (157.2, -3.8), (149.5, -3.8)],
        36.6, 42.4,
    )
    foot = _box(*D_GLUE_FACE[:4], -2.5, 0)
    foot_flare = (
        cq.Workplane("XY", origin=(153.0, 39.5, -5.4))
        .rect(6.5, 5.5).workplane(offset=3.4).center(-.8, -.3).rect(10.4, 10.4).loft(combine=True)
    )
    socket = _box(172.45, 184.25, 7.2, 24.5, -28.7, -25.9)
    # A lateral dovetail and an integral end wall locate each wedge.
    groove = [
        (174.45, -28.2), (183.35, -28.2), (183.35, -27.8), (181.0, -25.35),
        (181.0, -25.15), (176.8, -25.15), (176.8, -25.35), (174.45, -27.8),
    ]
    socket = floor.union(socket).cut(_xz(groove, 9.05, 43.1).translate((0, 0, -.5)))
    # The external pocket accepts the spring tip at the insertion stop.
    socket = socket.cut(_box(173.90, 175.23, 20.80, 22.82, -28.68, -27.78))
    # Reach the detent from aft with a thin spudger before sliding left.
    socket = socket.cut(_box(172.20, 174.03, 21.08, 22.60, -28.68, -25.80))
    return socket.union(web).union(foot_flare).union(foot)


def _shoe():
    # Removable tape bears on the rear of the rigid head. The low ledge sets
    # height and the two outside cheeks locate it without touching the neck.
    shoe = _box(-2.04, -0.25, -5.15, 5.15, -5.15, 3.75)
    shoe = shoe.union(_box(-2.04, 2.7, -5.15, 5.15, -5.15, -4.25))
    for side in (-1, 1):
        clip = [
            (-1.9, 3.30), (-5.55, 3.30), (-5.72, 4.02), (-5.05, 4.91),
            (-4.65, 4.91), (-4.65, 4.45), (-1.9, 4.45),
        ]
        limits = sorted((side * 4.25, side * 5.15))
        shoe = shoe.union(_box(-0.38, 0.45, *limits, -5.15, 2.8))
        shoe = shoe.union(_xy([(x, side * y) for x, y in clip], -5.15, -1.1))
    return shoe


def _shoe_socket(shape, mode, angle):
    for side in (-1, 1):
        y0, y1 = sorted((side * 2.85, side * 4.60))
        bay_y0, bay_y1 = sorted((side * 2.85, side * 5.03))
        slot = _box(-5.9, -1.9, y0, y1, -5.30, -0.95)
        latch = _box(-5.90, -4.58, bay_y0, bay_y1, -5.30, -0.95)
        access_y0, access_y1 = sorted((side * 4.65, side * 6.18))
        access = _box(-6.3, -4.68, access_y0, access_y1, -5.32, -1.45)
        shape = shape.cut(_head_shape(slot.union(latch).union(access), mode, angle))
    return shape


def _d_wedge(angle):
    male = _xz(
        [(174.82, -28.50), (182.98, -28.50), (182.98, -28.40),
         (180.76, -26.09), (180.66, -24.90), (177.05, -24.90),
         (177.05, -26.09), (174.82, -28.40)],
        9.6, 22.90,
    )
    # The narrow dovetail flank is a spring finger. Its detent is present
    # on the bed layer and pulls out with the outboard flange.
    flex_gap = _xz(
        [(175.95, -29), (177.25, -29), (177.25, -28.4),
         (179.48, -26.09), (179.48, -24.65), (178.18, -24.65),
         (178.18, -26.09), (175.95, -28.4)],
        9.25, 19.0,
    )
    detent = _xy(
        [(174.04, 9.85), (174.85, 9.85), (175.20, 11.28), (174.73, 11.28),
         (174.04, 10.4)],
        -28.50, -28.12,
    )
    block = _head_shape(_box(-5.9, -2.05, -5.9, 5.9, -5.7, 2.0), "D", angle)
    # Sloped areas below the shoe build outward from the dovetail without
    # adding a shelf at the top of the taper.
    nose_bevel = _xz(
        [(180.60, -25.85), (185.0, -25.85), (185.0, -24.35), (181.99, -24.35)],
        9, 23,
    )
    block = block.cut(_box(170, 188, 8, 24, -29, -25.85)).cut(nose_bevel)
    bridge = _xz([(177.1, -25.4), (180.35, -25.4), (180.35, -22.2), (177.1, -22.2)], 12, 21)
    flex_clearance = _xz(
        [(173.8, -26.4), (179.62, -26.4), (179.62, -24.73), (175.82, -20.93),
         (173.8, -20.93)], 9.2, 19.05,
    )
    body = block.union(bridge).cut(flex_clearance)
    body = body.union(male.cut(flex_gap)).union(detent)
    body = _shoe_socket(body, "D", angle)
    return body.mirror("XZ", (0, 16, 0))


def _d_guide():
    # Feed the free Pi end through the rounded eye before seating the ZIF.
    # The top is a full glue land against the crossbar underside.
    outer = _box(159.0, 164.4, 5.1, 26.9, -19.3, CROSSBAR_BOTTOM)
    tunnel = _box(158.5, 165.0, 8.65, 23.35, -17.35, -14.15)
    tunnel = tunnel.edges("|X").fillet(0.68)
    guide = outer.cut(tunnel)
    entrance_edges = [
        e for e in guide.edges().vals()
        if abs(e.Center().x - 159.0) < 1e-6 or abs(e.Center().x - 164.4) < 1e-6
        if 8.6 <= e.Center().y <= 23.4 and -17.4 <= e.Center().z <= -14.1
    ]
    return guide.newObject(entrance_edges).fillet(0.45)


def _e_chin_mount():
    # Two columns touch the nose pad at Z=5, outside the rail edges. The
    # lower bridge leaves the middle of the terminal tangent route open.
    profile = [
        (-17.2, 5), (-11.6, 5), (-11.6, 2.6), (-13.0, 1),
        (-13.0, -19.65), (-8.4, -21.8), (8.4, -21.8), (13, -19.65),
        (13, 1), (11.6, 2.6), (11.6, 5), (17.2, 5), (17.2, 2.6),
        (16.0, 1), (15.0, -1), (15.0, -18.65), (16.0, -20.6),
        (9.3, -24.0), (-9.3, -24.0),
        (-16.0, -20.6), (-15.0, -18.65), (-15.0, -1), (-16.0, 1), (-17.2, 2.6),
    ]
    brace = _yz(profile, 269.5, 275.4)
    shoe_receiver = _box(271.6, 275.4, -5.9, 5.9, -22.4, -14.0)
    return _shoe_socket(brace.union(shoe_receiver), "E", 0)


def _e_guide(x):
    # The C jaws flex out at the ramps, then catch above the rail tops.
    # A separate cap closes the ribbon channel after the rail snaps seat.
    profile = [
        (-10.9, 0), (-6.5, 0), (-6.5, -2.5), (-8.02, -3.7),
        (-8.02, -24.7), (-7.5, -26.1), (-7.5, -28.65),
        (7.5, -28.65), (7.5, -26.1), (8.02, -24.7), (8.02, -3.7),
        (6.5, -2.5), (6.5, 0), (10.9, 0), (10.9, -2.5),
        (10.1, -3.6), (9.44, -5.6), (9.44, -22.8), (10.1, -25.0),
        (10.55, -25.0), (10.55, -29.8), (-10.55, -29.8), (-10.55, -25.0),
        (-10.1, -25.0), (-9.44, -22.8), (-9.44, -5.6), (-10.1, -3.6),
        (-10.9, -2.5),
    ]
    guide = _yz(profile, x - 2.65, x + 2.65)
    for side in (-1, 1):
        edge = sorted((side * 9.88, side * 10.7))
        guide = guide.cut(_box(x - 1.85, x - .18, *edge, -27.85, -25.75))
    for center in (-7.0, 7.0):
        saddle = _box(x - 2.65, x + 2.65, center - 4.35, center + 4.35, -2.4, 0)
        guide = guide.union(saddle)
        for side in (-1, 1):
            jaw = [
                (3.5, -2.35), (5.65, -2.35), (5.65, 6.7), (4.60, 8),
                (4.28, 8), (3.45, 6.8), (3.45, 6.15), (4.23, 6.15),
                (4.23, 0), (3.5, 0),
            ]
            guide = guide.union(_yz(
                [(center + side * y, z) for y, z in jaw], x - 2.65, x + 2.65
            ))
    bearing = [
        edge for edge in guide.edges("|Y").vals()
        if abs(edge.Center().z + 28.65) < 1e-6 and abs(edge.Center().y) < 1e-6
    ]
    return guide.newObject(bearing).fillet(1.0)


def _e_cap(x):
    # The bridge lies just forward of the hanger so it can slide over the
    # cable. Its side fingers deflect outward and snap into blind pockets.
    cap = _box(x + 2.95, x + 10.05, -12.10, 12.10, -26.4, -23.45)
    cap = cap.edges("|Y and <Z").fillet(1.0)
    for side in (-1, 1):
        profile = [
            (x + 5.35, 12.10), (x - 1.60, 12.10), (x - 1.60, 10.60),
            (x - 1.22, 10.10), (x - .76, 10.10), (x - .56, 10.79),
            (x + 2.95, 10.79), (x + 3.28, 10.38), (x + 5.35, 10.38),
        ]
        claw = _xy([(px, side * y) for px, y in profile], -27.62, -23.45)
        flare = sorted((side * 9.85, side * 10.68))
        bevel = _yz([(flare[0], -25.98), (flare[1], -25.98), (flare[1], -22.8),
                     (flare[0], -22.8)], x - 2.3, x + 2.94)
        cap = cap.union(claw.cut(bevel))
    return cap


def _bisect(function, low, high, target):
    if not function(low) <= target <= function(high):
        raise ValueError("Stock cable length lies outside the tangent route")
    for _ in range(48):
        mid = (low + high) / 2
        if function(mid) < target:
            low = mid
        else:
            high = mid
    return (low + high) / 2


def _tangent_segments(mode, angle):
    """Exact tangent path using the fit study's Pi and rigid-neck datums."""
    end_x, _, end_z = _head_point(0.8, 5.5, mode, angle)
    q = pi / 2 + radians(angle)

    def rise_geometry(beta, terminal, slope):
        advance = RADIUS * (2 * sin(beta) + sin(q)) + slope * cos(beta) + terminal * cos(q)
        length = RADIUS * (2 * beta + q) + slope + terminal
        return end_x - advance, length

    if mode == "D":
        def stock_rise(terminal):
            beta = acos(
                (1 + cos(q) - (end_z - CSI_Z + terminal * sin(q)) / RADIUS) / 2
            )
            start, length = rise_geometry(beta, terminal, 0)
            return start, length, beta

        def stock_length(terminal):
            start, length, _ = stock_rise(terminal)
            return start - CSI_X + length

        terminal = _bisect(stock_length, 0, 5, 45)
        rise_x, _, beta = stock_rise(terminal)
        return (("line", STIFF), ("line", rise_x - CSI_X - STIFF),
                ("arc", beta), ("arc", -beta - q), ("line", terminal))

    dip = radians(70)
    descent = (CSI_Z - LONG_RUN_Z - 2 * RADIUS * (1 - cos(dip))) / sin(dip)
    dip_end_x = CSI_X + STIFF + 2 * RADIUS * sin(dip) + descent * cos(dip)
    dip_length = STIFF + 2 * RADIUS * dip + descent
    terminal = 1.0

    def long_rise(beta):
        dz = RADIUS * (1 - 2 * cos(beta) + cos(q)) - terminal * sin(q)
        slope = (end_z - LONG_RUN_Z - dz) / sin(beta)
        start, length = rise_geometry(beta, terminal, slope)
        return start, length, slope

    def long_length(beta):
        start, length, _ = long_rise(beta)
        return dip_length + start - dip_end_x + length

    beta = _bisect(long_length, radians(17), radians(72), 150)
    rise_x, _, slope = long_rise(beta)
    return (("line", STIFF), ("arc", -dip), ("line", descent), ("arc", dip),
            ("line", rise_x - dip_end_x), ("arc", beta), ("line", slope),
            ("arc", -beta - q), ("line", terminal))


def _offset(x, z, heading, offset):
    return x - offset * sin(heading), z + offset * cos(heading)


@lru_cache(maxsize=None)
def _ribbon(mode, angle):
    _, y, _ = _pose(mode, angle)
    x, z, heading = CSI_X, CSI_Z, 0.0
    edges = {side: [] for side in (-1, 1)}
    length = 0.0
    rises = []
    for kind, value in _tangent_segments(mode, angle):
        if kind == "line":
            if value < 0:
                raise ValueError("Tangent path doubles back at a straight segment")
            x1, z1, h1 = x + value * cos(heading), z + value * sin(heading), heading
            xm, zm, hm = (x + x1) / 2, (z + z1) / 2, heading
            length += value
        else:
            radius = copysign(RADIUS, value)
            h1, hm = heading + value, heading + value / 2
            x1 = x + radius * (sin(h1) - sin(heading))
            z1 = z + radius * (cos(heading) - cos(h1))
            xm = x + radius * (sin(hm) - sin(heading))
            zm = z + radius * (cos(heading) - cos(hm))
            length += RADIUS * abs(value)
        for side in edges:
            offset = side * THICKNESS / 2
            start = _offset(x, z, heading, offset)
            mid = _offset(xm, zm, hm, offset)
            end = _offset(x1, z1, h1, offset)
            edges[side].append((kind, start, mid, end))
        if kind == "arc" and value > 0:
            rises.append(x)
        x, z, heading = x1, z1, h1
    end_x, _, end_z = _head_point(0.8, 5.5, mode, angle)
    if hypot(x - end_x, z - end_z) > 1e-7:
        raise AssertionError("CSI tangent route missed its rigid-neck datum")

    outline = cq.Workplane("XZ", origin=(0, y + WIDTH / 2, 0))
    outline = outline.moveTo(*edges[1][0][1])
    for kind, _, mid, end in edges[1]:
        outline = outline.threePointArc(mid, end) if kind == "arc" else outline.lineTo(*end)
    outline = outline.lineTo(*edges[-1][-1][-1])
    for kind, start, mid, _ in reversed(edges[-1]):
        outline = outline.threePointArc(mid, start) if kind == "arc" else outline.lineTo(*start)
    solid = outline.close().extrude(WIDTH)
    return solid, length, rises[-1], heading


def refs(mode, angle=0):
    """Return exact installed ribbon and nominal camera hardware solids."""
    _pose(mode, angle)
    body = _head_shape(_box(0, 2.3, -4.25, 4.25, -4.25, 4.25), mode, angle)
    neck = _head_shape(_box(0.7, 0.9, -4.25, 4.25, 4.25, 5.5), mode, angle)
    barrel = cq.Workplane("YZ", origin=(2.27, 0, 0)).circle(2.8).extrude(2.23)
    return {
        "camera-rigid-head": body.union(neck),
        "camera-lens-barrel": _head_shape(barrel, mode, angle),
        "camera-csi-ribbon": _ribbon(mode, angle)[0],
    }


def parts(mode, angle=0):
    """Return slug -> (installed solid, support-free bed-oriented solid)."""
    _pose(mode, angle)
    shoe = _shoe()
    result = {
        "camera-head-shoe": (_head_shape(shoe, mode, angle), _to_bed(shoe)),
    }
    if mode == "D":
        receiver, wedge, guide = _d_receiver(), _d_wedge(angle), _d_guide()
        result.update({
            "camera-deck-cantilever": (receiver, _to_bed(receiver)),
            f"camera-wedge-{angle}": (wedge, _to_bed(wedge)),
            "camera-crossbar-guide": (guide, _to_bed(guide, (0, 1, 0), -90)),
        })
    else:
        mount = _e_chin_mount()
        result["camera-nose-pad-mount"] = (mount, _to_bed(mount, (0, 1, 0), 90))
        for index, x in enumerate(KEEPER_STATIONS, 1):
            guide, cap = _e_guide(x), _e_cap(x)
            result[f"camera-rail-guide-{index}"] = (guide, _to_bed(guide, (0, 1, 0), -90))
            result[f"camera-snap-keeper-{index}"] = (cap, _to_bed(cap, (1, 0, 0), 180))
    return result


def _overlap(first, second):
    return sum(solid.Volume() for solid in first.intersect(second).solids().vals())


def _distance(first, second):
    return first.val().distance(second.val())


def _bed_area(shape):
    return sum(face.Area() for face in shape.faces("<Z").vals()
               if face.BoundingBox().zmax < 1e-5)


def checks(mode, angle=0):
    """Audit the exact fuselage interfaces and installed flex on each index."""
    fitted = parts(mode, angle)
    hardware = refs(mode, angle)
    ribbon, length, last_rise, heading = _ribbon(mode, angle)
    crossbar = _box(*CROSSBAR_X, -108, 108, CROSSBAR_BOTTOM, -2.5)
    panel = _box(52, 160, -50.5, 50.5, 0, 6)
    rail_left = _box(160, 278, 3, 11, 0, 6)
    rail_right = _box(160, 278, -11, -3, 0, 6)
    nose_pad = _box(250, 280, -26, 26, 5, 8)
    airframe = {
        "front_crossbar": crossbar,
        "deck_panel": panel,
        "nose_left_rail": rail_left,
        "nose_right_rail": rail_right,
        "nose_pad": nose_pad,
    }
    def fmt(value):
        return round(value, 6)

    lens_x, lens_y, lens_z = _head_point(4.5, 0, mode, angle)
    return {
        "lens_cad_mm": (lens_x, lens_y, lens_z),
        "lens_deck_mm": (lens_x, -lens_y, lens_z),
        "pitch_down_deg": angle,
        "ribbon": {
            "pi_exit_cad_mm": (CSI_X, HEAD[mode][1], CSI_Z),
            "neck_cad_mm": _head_point(0.8, 5.5, mode, angle),
            "nominal_mm": 45 if mode == "D" else 150,
            "arc_length_mm": fmt(length),
            "centerline_radius_mm": RADIUS,
            "width_mm": WIDTH,
            "thickness_mm": THICKNESS,
            "last_rise_x_mm": fmt(last_rise),
            "terminal_tangent_deg": fmt(degrees(heading)),
            "stiff_straight_mm": STIFF,
            "crossbar_clearance_mm": fmt(_distance(ribbon, crossbar)),
            "component_clearance_mm": {
                slug: fmt(_distance(ribbon, shape)) for slug, (shape, _) in fitted.items()
            },
        },
        "glue_contacts_cad_mm": [D_GLUE_FACE] if mode == "D" else list(E_GLUE_FACES),
        "wedge_release_cad_direction": "+Y" if mode == "D" else None,
        "rail_snap_stations_x_mm": list(KEEPER_STATIONS) if mode == "E" else [],
        "print_bed_face_mm2": {slug: fmt(_bed_area(printable)) for slug, (_, printable) in fitted.items()},
        "floor_clearance_mm": fmt(
            min(shape.val().BoundingBox().zmin for shape, _ in fitted.values()) - FLOOR
        ),
        "ribbon_airframe_intersection_mm3": {
            name: fmt(_overlap(ribbon, solid)) for name, solid in airframe.items()
        },
        "ribbon_hardware_intersection_mm3": {
            name: fmt(_overlap(ribbon, solid)) for name, solid in hardware.items()
            if name != "camera-csi-ribbon"
        },
        "part_ribbon_intersection_mm3": {
            slug: fmt(_overlap(shape, ribbon)) for slug, (shape, _) in fitted.items()
        },
        "part_airframe_intersection_mm3": {
            slug: {name: fmt(_overlap(shape, solid)) for name, solid in airframe.items()}
            for slug, (shape, _) in fitted.items()
        },
        "part_hardware_intersection_mm3": {
            slug: {name: fmt(_overlap(shape, solid)) for name, solid in hardware.items()
                   if name != "camera-csi-ribbon"}
            for slug, (shape, _) in fitted.items()
        },
        "part_pair_intersection_mm3": {
            f"{a}/{b}": fmt(_overlap(fitted[a][0], fitted[b][0]))
            for i, a in enumerate(fitted) for b in tuple(fitted)[i + 1:]
        },
    }
