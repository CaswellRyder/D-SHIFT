"""Two-index Frank-S01 camera boom, in millimetres.

Installed geometry uses (deck X, -deck Y, deck Z). The hardware and ribbon
dimensions are nominal until confirmed on the installed camera and CSI lead.
"""

from math import cos, degrees, hypot, pi, radians, sin, tan

import cadquery as cq


ANGLE_STOPS = (0, 15)
HEAD_SEAT = (24.0, 24.0, -20.5)
CSI_EXIT = (-10.0, 24.0, -8.2)
HEAD_SIDE = 8.5
LENS_OFFSET = 4.5
LENS_DIAMETER = 5.6
FFC_WIDTH = 12.5
FFC_THICKNESS = 0.2
FFC_FREE = 45.0
FFC_RADIUS = 5.0
FFC_STIFF_LENGTH = 5.0
GUIDE_INNER = FFC_WIDTH + 2.0
GUIDE_EDGE_RADIUS = 1.0
GUIDE_X = (16.65, 19.25)
GUIDE_SIDE_Y = (13.85, 34.15)
CHEEK_CENTERS = (15.0, 33.0)
HALF_CONE = 65.0


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY", origin=(x0, y0, z0)).box(
        x1 - x0, y1 - y0, z1 - z0, centered=(False, False, False)
    )


def _xz(profile, low_y, high_y):
    return (
        cq.Workplane("XZ", origin=(0, high_y, 0))
        .polyline(profile)
        .close()
        .extrude(high_y - low_y)
    )


def _yz(profile, low_x, high_x):
    return (
        cq.Workplane("YZ", origin=(low_x, 0, 0))
        .polyline(profile)
        .close()
        .extrude(high_x - low_x)
    )


def _xy(profile, low_z, high_z):
    return (
        cq.Workplane("XY", origin=(0, 0, low_z))
        .polyline(profile)
        .close()
        .extrude(high_z - low_z)
    )


def _print(shape, axis, angle):
    shape = shape.rotate((0, 0, 0), axis, angle)
    return shape.translate((0, 0, -shape.val().BoundingBox().zmin))


def _at_head(shape, angle):
    return shape.rotate((0, 0, 0), (0, 1, 0), angle).translate(HEAD_SEAT)


def _check_angle(angle):
    if angle not in ANGLE_STOPS:
        raise ValueError(f"camera index must be one of {ANGLE_STOPS} degrees")


def pads():
    """Glue rectangles in deck coordinates, forming a two-window foot."""
    return [
        (-11.0, -11.85, 22.0, 3.7),
        (-11.0, -18.30, 22.0, 4.0),
        (-11.0, -29.70, 22.0, 4.0),
        (-11.0, -36.15, 22.0, 3.7),
        (-21.0, -24.0, 2.0, 7.4),
        (-10.0, -24.0, 2.0, 7.4),
        (-1.0, -24.0, 2.0, 7.4),
    ]


def _foot():
    foot = _box(-22, 0, 10, 38, -1.6, 0)
    for x0, x1 in ((-20.0, -11.0), (-9.0, -2.0)):
        foot = foot.cut(_box(x0, x1, 20.3, 27.7, -2, 1))
    for y in CHEEK_CENTERS:
        # The aft cheek root nests in the foot, above the Pi cassette sweep.
        foot = foot.cut(_box(-21.0, -7.7, y - 1.15, y + 1.15, -2, 1))
        for x in (-17.0, -5.0):
            foot = foot.cut(_box(x - 2.50, x + 2.50, y - 1.30, y + 1.30, -2, 1))
            # Upper relief accepts a flush barb without protruding into the deck.
            foot = foot.cut(_xz(
                [(x + 2.4, -0.78), (x + 3.0, -0.18), (x + 3.0, 0.1), (x + 2.4, 0.1)],
                y - 1.30, y + 1.30,
            ))
    return foot


def _cheek(y):
    outline = [
        (-20.8, -0.10), (-8.1, -0.10), (-7.8, -1.6), (-1.7, -1.6),
        (10.7, -12.0), (11.6, -16.5), (11.6, -20.0), (8.8, -20.0),
        (-8.4, -3.5), (-8.55, -1.88), (-20.8, -1.88),
    ]
    web = _xz(outline, y - 1.0, y + 1.0)
    window = _xz([(-5.9, -3.9), (-1.9, -3.9), (8.5, -13.2), (9.2, -17.1)], y - 1.1, y + 1.1)
    web = web.cut(window)
    for x in (-17.0, -5.0):
        key = [
            (x - 2.25, -1.75), (x + 2.25, -1.75), (x + 2.25, -0.48),
            (x + 2.76, -0.30), (x + 2.25, -0.06), (x - 1.85, -0.06),
            (x - 2.25, -0.46),
        ]
        web = web.union(_xz(key, y - 1.0, y + 1.0))
    # This tab passes behind the dovetail head throughout wedge withdrawal.
    socket_tab = [
        (10.55, -19.9), (11.60, -19.9), (11.60, -16.38),
        (11.79, -16.36), (11.56, -16.05), (10.60, -16.05),
    ]
    return web.union(_xz(socket_tab, y - 1.0, y + 1.0))


def _receiver():
    holder = _box(10.0, 23.6, 13.8, 34.2, -20.0, -16.35)
    # 45-degree lateral channel, with 0.25 mm normal clearance at the flanks.
    channel = [
        (13.75, -20.5), (19.85, -20.5), (22.10, -18.25), (22.10, -17.95),
        (11.50, -17.95), (11.50, -18.25),
    ]
    holder = holder.cut(_xz(channel, 13, 35))
    lead = [
        (13.25, -20.5), (20.35, -20.5), (22.60, -18.25), (22.60, -17.45),
        (11.00, -17.45), (11.00, -18.25),
    ]
    inside = [(x, 33.7, z) for x, z in channel]
    outside = [(x, 34.2, z) for x, z in lead]
    rings = [inside[::-1], outside]
    for index in range(len(channel)):
        end = (index + 1) % len(channel)
        rings.append([inside[index], inside[end], outside[end], outside[index]])
    faces = [cq.Face.makeFromWires(cq.Wire.makePolygon(ring, close=True)) for ring in rings]
    mouth = cq.Solid.makeSolid(cq.Shell.makeShell(faces))
    holder = holder.cut(cq.Workplane(obj=mouth))
    for y in CHEEK_CENTERS:
        holder = holder.cut(_box(9.9, 11.92, y - 1.22, y + 1.22, -20.1, -16.3))
    # The keyed receiver sits against the cheeks; the wedge registers to this stop.
    stop = _xz([(11.9, -19.7), (12.8, -19.7), (15.7, -20.1), (15.7, -21.55), (12.3, -21.55)], 16.7, 18.0)
    # Back the toe from the channel roof while leaving the Y=18.0 datum exact.
    stop_web = _box(12.3, 15.7, 16.2, 17.6, -20.5, -17.8)
    holder = holder.union(stop).union(stop_web)
    holder = holder.cut(_box(9.95, 11.86, 18.50, 21.30, -20.05, -19.05))
    for y in (16.0, 32.0):
        holder = holder.cut(_box(17.00, 18.90, y - 0.95, y + 0.95, -17.08, -16.3))
    return holder


def _dovetail_key():
    rail = [
        (15.45, -22.0), (18.15, -22.0), (19.80, -20.2), (21.80, -18.2),
        (11.80, -18.2), (13.80, -20.2),
    ]
    return _xz(rail, 18.0, 30.0)


def _side_latch():
    thumb = [
        (10.40, 18.7), (13.45, 18.7), (13.45, 30.0),
        (15.55, 30.0), (15.55, 30.55), (13.7, 33.35), (13.7, 35.4),
        (11.7, 35.4), (11.7, 32.9), (12.05, 30.3), (12.05, 21.1), (10.40, 21.1),
    ]
    anchor = _box(10.40, 11.71, 18.7, 21.1, -21.7, -19.16)
    return _xy(thumb, -23.02, -21.60).union(anchor)


def _saddle_keys():
    # Asymmetric keys preserve image-up when the saddle transfers between wedges.
    return ((-3.85, -2.05, -3.40, -1.75), (1.85, 3.85, -3.90, -2.15))


def _wedge(angle):
    adapter = _at_head(_box(-6.20, -1.8, -6.0, 6.0, -4.45, -0.45), angle)
    adapter = adapter.intersect(_box(12.0, 26.0, 17.8, 30.2, -28.0, -20.20))
    body = _dovetail_key().union(adapter)
    for y0, y1, u0, u1 in _saddle_keys():
        pocket = _box(-4.70, -1.78, y0 - 0.12, y1 + 0.12, u0 - 0.17, u1 + 0.17)
        pocket = pocket.union(_box(-4.70, -3.68, y0 - 0.3, y1 + 0.3, u0 - 0.17, u1 + 0.17))
        body = body.cut(_at_head(pocket, angle))
    # Raised markings follow the printable side of each index.
    flat_label = (
        cq.Workplane("XY")
        .text("0" if angle == 0 else "15 D", 1.4, 0.43, font="Arial", combine=False)
    )
    for glyph in flat_label.solids().vals():
        mark = cq.Workplane(obj=glyph).rotate((0, 0, 0), (1, 0, 0), 90)
        # Recessed on the visible left side, behind the saddle.
        mark = mark.translate((20.0, 30.10, -22.70))
        body = body.cut(mark)
    return body


def _saddle(angle):
    rear = _box(-1.8, -0.30, -5.7, 5.7, -5.95, -0.55)
    lower = _box(-0.32, 0.58, -5.7, 5.7, -5.95, -4.55)
    rear = rear.union(lower)
    for y0, y1 in ((-5.7, -4.55), (4.55, 5.7)):
        rear = rear.union(_box(-0.32, 0.58, y0, y1, -5.95, -1.25))
    for y0, y1, u0, u1 in _saddle_keys():
        hook = [
            (-1.77, y0), (-3.79, y0), (-3.79, y0 - 0.23), (-4.55, y0),
            (-4.55, y1), (-1.77, y1),
        ]
        rear = rear.union(_xy(hook, u0, u1))
    # Flat 45-degree relief anchors the diagonal build orientation without
    # changing the tape land or the hard lower and lateral camera datums.
    bed_relief = _xz(
        [(-0.22, -6.0), (1.1, -4.68), (1.1, -6.2), (-0.22, -6.2)], -5.8, 5.8,
    )
    rear = rear.cut(bed_relief)
    return _at_head(rear, angle)


def _ffc_guide():
    # Allow for the two inside fillets while keeping a full-width bearing land.
    half_opening = GUIDE_INNER / 2 + GUIDE_EDGE_RADIUS
    low_y, high_y = CSI_EXIT[1] - half_opening, CSI_EXIT[1] + half_opening
    outer_low, outer_high = GUIDE_SIDE_Y
    floor_z, lip_z = -9.95, -7.9
    profile = [
        (15.1, -16.30), (16.42, -16.30), (16.42, -13.5), (18.0, -12.0),
        (30.0, -12.0), (31.58, -13.5), (31.58, -16.30), (32.9, -16.30),
        (32.9, -13.5), (outer_high, -10.48), (outer_high, lip_z),
        (high_y, lip_z), (high_y, floor_z), (low_y, floor_z),
        (low_y, lip_z), (outer_low, lip_z), (outer_low, -10.48), (15.1, -13.5),
    ]
    guide = _yz(profile, *GUIDE_X)
    passage_corners = [
        edge for edge in guide.edges("|X").vals()
        if any(abs(edge.Center().y - y) < 1e-6 for y in (low_y, high_y))
        and floor_z - 1e-6 <= edge.Center().z <= lip_z + 1e-6
    ]
    guide = guide.newObject(passage_corners).fillet(GUIDE_EDGE_RADIUS)
    # The rounded U is tangent along its inner edges. Round the two axial
    # openings along that contour so the ribbon can enter from either end.
    passage_edges = [
        edge for edge in guide.edges().vals()
        if any(abs(edge.Center().x - x) < 1e-6 for x in GUIDE_X)
        and low_y - 1e-6 <= edge.Center().y <= high_y + 1e-6
        and floor_z - 1e-6 <= edge.Center().z < lip_z
    ]
    guide = guide.newObject(passage_edges).fillet(GUIDE_EDGE_RADIUS)
    for y0, y1 in ((15.1, 16.42), (31.58, 32.9)):
        # Taper into the receiver pockets without stepping out over empty space.
        key = _xz([
            (GUIDE_X[0], -15.80), (17.83, -16.98), (18.07, -16.98),
            (GUIDE_X[1], -15.80), (GUIDE_X[1], -15.5), (GUIDE_X[0], -15.5),
        ], y0, y1)
        guide = guide.union(key)
    return guide


def _ffc_keeper():
    low_y, high_y = GUIDE_SIDE_Y[0] - 0.08, GUIDE_SIDE_Y[1] + 0.08
    top_z, roof_z, tip_z = -5.72, -7.72, -9.20
    profile = [
        (low_y - 0.82, tip_z), (low_y, tip_z), (low_y, roof_z), (high_y, roof_z),
        (high_y, tip_z), (high_y + 0.82, tip_z),
        (high_y + 0.82, top_z), (low_y - 0.82, top_z),
    ]
    keeper = _yz(profile, *GUIDE_X)
    roof_edges = [
        edge for edge in keeper.edges("|Y").vals()
        if abs(edge.Center().z - roof_z) < 1e-6
    ]
    return keeper.newObject(roof_edges).fillet(GUIDE_EDGE_RADIUS)


def _pairs(angle):
    wedge = _wedge(angle)
    saddle = _saddle(angle)
    return {
        "camera-glue-foot": (_foot(), (1, 0, 0), 180),
        "camera-boom-right": (_cheek(15.0), (1, 0, 0), 90),
        "camera-boom-left": (_cheek(33.0), (1, 0, 0), 90),
        # With its installed roof against the bed, the dovetail flanks grow
        # inwards on 45-degree slopes and the cheek mortises stay vertical.
        "camera-receiver": (_receiver(), (1, 0, 0), 180),
        f"camera-wedge-{angle}": (wedge, (1, 0, 0), 90),
        "camera-wedge-latch": (_side_latch(), (0, 0, 1), 0),
        "camera-head-saddle": (saddle, (1, 0, 0), 90),
        "camera-flex-guide": (_ffc_guide(), (0, 1, 0), -90),
        "camera-flex-keeper": (_ffc_keeper(), (0, 1, 0), -90),
    }


def parts(angle=0):
    """Return printable parts as slug -> (installed, bed-oriented)."""
    _check_angle(angle)
    result = {
        slug: (shape, _print(shape, axis, rotation))
        for slug, (shape, axis, rotation) in _pairs(angle).items()
    }
    # The same saddle is transferred between wedges; its print file is common.
    result["camera-head-saddle"] = (
        result["camera-head-saddle"][0], _print(_saddle(0), (0, 1, 0), 45),
    )
    return result


def lens_center(angle=0):
    """Nominal optical entrance center in installed CadQuery coordinates."""
    _check_angle(angle)
    theta = radians(angle)
    x, y, z = HEAD_SEAT
    return (x + LENS_OFFSET * cos(theta), y, z - LENS_OFFSET * sin(theta))


def _route_dimensions(angle, free):
    theta = radians(angle)
    q = pi / 2 + theta
    start_x, _, start_z = CSI_EXIT
    head_x, _, head_z = HEAD_SEAT
    end_x = head_x + 0.8 * cos(theta) + 5.5 * sin(theta)
    end_z = head_z - 0.8 * sin(theta) + 5.5 * cos(theta)
    end_line = (start_z - end_z - FFC_RADIUS * (1 - cos(q))) / sin(q)
    first_line = end_x - start_x - FFC_RADIUS * sin(q) - end_line * cos(q)
    minimum = first_line + FFC_RADIUS * q + end_line
    if end_line < 0 or free < minimum - 1e-9:
        raise ValueError(f"camera index {angle}° needs at least {minimum:.3f} mm to reach its flex seat")

    excess = free - minimum
    limit = radians(75)
    alpha, dip_straight = limit, 0.0
    arc_extra = 4 * FFC_RADIUS * (limit - sin(limit))
    if excess > arc_extra:
        dip_straight = (excess - arc_extra) / (2 * (1 - cos(limit)))
    else:
        low, high = 0.0, limit
        for _ in range(40):
            alpha = (low + high) / 2
            if 4 * FFC_RADIUS * (alpha - sin(alpha)) < excess:
                low = alpha
            else:
                high = alpha
    span = 4 * FFC_RADIUS * sin(alpha) + 2 * dip_straight * cos(alpha)
    remaining = first_line - FFC_STIFF_LENGTH - span
    if remaining < 0:
        raise ValueError(f"{free:g} mm flex exceeds the camera's planar slack corridor at {angle}°")
    return end_x, end_z, minimum, q, end_line, alpha, dip_straight, remaining


def flex_route(angle=0, free=FFC_FREE):
    """Generate a tangent centerline with a broad dip, ending at the rigid neck."""
    _check_angle(angle)
    end_x, end_z, minimum, q, end_line, alpha, dip_straight, remaining = _route_dimensions(angle, free)
    x, y, z = CSI_EXIT
    heading = 0.0
    edges = []

    def point():
        return cq.Vector(x, y, z)

    def line(length):
        nonlocal x, z
        if length > 1e-7:
            start = point()
            x += length * cos(heading)
            z += length * sin(heading)
            edges.append(cq.Edge.makeLine(start, point()))

    def turn(change):
        nonlocal x, z, heading
        if abs(change) > 1e-7:
            start = point()
            radius = FFC_RADIUS if change > 0 else -FFC_RADIUS
            middle_heading = heading + change / 2
            middle = cq.Vector(
                x + radius * (sin(middle_heading) - sin(heading)), y,
                z + radius * (cos(heading) - cos(middle_heading)),
            )
            x += radius * (sin(heading + change) - sin(heading))
            z += radius * (cos(heading) - cos(heading + change))
            heading += change
            edges.append(cq.Edge.makeThreePointArc(start, middle, point()))

    line(FFC_STIFF_LENGTH)
    if free - minimum > 1e-7:
        turn(-alpha)
        line(dip_straight)
        turn(alpha)
        turn(alpha)
        line(dip_straight)
        turn(-alpha)
    line(remaining)
    turn(-q)
    line(end_line)
    if hypot(x - end_x, z - end_z) > 1e-6:
        raise RuntimeError("camera flex path failed to meet the rigid-neck datum")
    wire = cq.Wire.assembleEdges(edges)
    return wire, {
        "minimum_mm": minimum,
        "free_mm": wire.Length(),
        "slack_mm": free - minimum,
        "bend_radius_mm": FFC_RADIUS,
        "dip_angle_deg": degrees(alpha),
        "transition": (end_x, y, end_z),
    }


def refs(angle=0, free=FFC_FREE):
    """Return separate reference solids for the head, lens, neck and ribbon."""
    wire, _ = flex_route(angle, free)
    profile = cq.Workplane("YZ", origin=CSI_EXIT).rect(FFC_WIDTH, FFC_THICKNESS)
    ribbon = profile.sweep(cq.Workplane(obj=wire), isFrenet=True)
    head_half = HEAD_SIDE / 2
    head = _box(0.0, 2.3, -head_half, head_half, -head_half, head_half)
    lens = (
        cq.Workplane("YZ", origin=(2.3, 0, 0))
        .circle(LENS_DIAMETER / 2)
        .extrude(LENS_OFFSET - 2.3)
    )
    neck = _box(0.70, 0.90, -head_half, head_half, head_half, 5.5)
    return {
        "camera-rigid-head": _at_head(head, angle),
        "camera-lens": _at_head(lens, angle),
        "camera-flex-neck": _at_head(neck, angle),
        "camera-ffc": ribbon,
    }


def optical_cone(angle=0, length=50.0, margin=0.0):
    """Nominal forward sight volume; use margin to expand obstacles separately."""
    center = lens_center(angle)
    theta = radians(angle)
    axis = (cos(theta), 0.0, -sin(theta))
    end_radius = margin + length * tan(radians(HALF_CONE))
    cone = cq.Solid.makeCone(margin, end_radius, length, center, axis)
    return cq.Workplane(obj=cone)
