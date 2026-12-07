"""Front electronics for Split D/E in deck X, negative deck Y, deck Z.

The printed Pi retention geometry is based on the preceding underdeck kit.
Hardware and connector solids are nominal mating and clearance models.
"""

from functools import lru_cache
import math

import cadquery as cq


PI_Y = 24.0  # Local cassette section centerline
PI_CORNERS = ((-71.5, 12.5), (-71.5, 35.5), (-13.5, 12.5), (-13.5, 35.5))
PI_PAD_X = (-69.0, -30.0)
PI_DROP = 7.3
PI_X = 119.0
PI_BOARD_Z = -12.8
PI_CSI_X = 151.5
PI_CSI_Z = -15.5
U3_CENTER = (184.0, -24.0, -15.5)
U3_BRACKETS = (-16.4, -43.4)
FLOOR = -44.45
MAX_DEPTH = -31.5


def block(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY", origin=(x0, y0, z0)).box(
        x1 - x0, y1 - y0, z1 - z0, centered=(False, False, False)
    )


def yz(profile, x0, length):
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(profile).close().extrude(length)


def xz(profile, y0, thickness):
    return cq.Workplane("XZ", origin=(0, y0, 0)).polyline(profile).close().extrude(thickness)


def xy(profile, z0, height):
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(profile).close().extrude(height)


def print_face(part, axis=None, angle=180):
    if axis is not None:
        part = part.rotate((0, 0, 0), axis, angle)
    bounds = part.val().BoundingBox()
    return part.translate((-bounds.xmin, -bounds.ymin, -bounds.zmin))


def _variant(mode):
    if mode == "D":
        return 16.0, -24.0
    if mode == "E":
        return 0.0, -32.0
    raise ValueError(f"Unknown split-deck mode {mode!r}")


def _pi_position(part, y):
    return part.translate((PI_CSI_X + 10, y - PI_Y, -PI_DROP))


def _pi_base():
    # The integral glue spine and cross webs extend through the extra drop.
    # Column faces taper in from the broad glue pads before the slide shelves.
    base = block(-70.4, -24, 22.9, 25.1, -1.6, PI_DROP)
    for px in PI_PAD_X:
        base = base.union(block(px - .95, px + .95, 12.5, 35.5, -1.6, PI_DROP))
        for side in (-1, 1):
            y = PI_Y + side * 11.5
            pad = (cq.Workplane("XY", origin=(px, y, PI_DROP)).rect(9.0, 7.4)
                   .workplane(offset=-1.3).rect(9.0, 7.4)
                   .workplane(offset=-5.6).center(0.5, side*1.75).rect(5.5, 4.8)
                   .loft(ruled=True))
            stem = block(px-2.25, px+3.25, y+side*1.75-2.4, y+side*1.75+2.4, -1.6, 0.5)
            base = base.union(pad).union(stem)
            rail = [(14.95, -0.35), (15.5, -0.35), (16.75, -1.6),
                    (16.75, -4.6), (13.35, -4.6), (14.95, -3.0)]
            base = base.union(yz([(PI_Y + side * u, z) for u, z in rail], px, 4))
    base = base.union(block(-26, -24, 23.1, 24.9, -4.1, -0.4))
    keeper = block(-37.2, -34.4, 7.25, 9.2, -3.85, -2.8)
    root = (cq.Workplane("XY", origin=(-35.8, 8.225, -2.8)).rect(2.8, 1.95)
            .workplane(offset=2.4).center(1.5, 0.875).rect(1.0, 0.20)
            .loft(ruled=True))
    # The ear grows from the aft face of the front glue pad. Leave the
    # underside and the spring return on the original latch datum.
    ear = (cq.Workplane("XY", origin=(-34.0, 11.9, 4.8)).rect(1.1, 3)
           .workplane(offset=-5.2).center(-.75, -2.55).rect(2.3, 2.4)
           .loft(ruled=True))
    return base.union(keeper).union(root).union(ear)


def _pi_tab(px, side):
    section = [(10.7, -2.1), (14.7, -2.1), (14.7, -2.95),
               (13.95, -3.7), (10.7, -3.7)]
    return yz([(PI_Y + side * u, z) for u, z in section], px - 2, 6)


def _pi_locator(x, y):
    # The pilot starts at the board's backside and tapers over its last 0.4 mm.
    collar = cq.Workplane("XY", origin=(x, y, -4.6)).circle(2.2).extrude(2.5)
    pin = cq.Workplane("XY", origin=(x, y, -5.2)).circle(1.075).extrude(0.65)
    tip = cq.Workplane("XY", origin=(x, y, -5.6)).circle(0.675).workplane(
        offset=0.4
    ).circle(1.075).loft()
    return collar.union(pin).union(tip)


def _pi_end_position(shape, forward):
    if forward:
        return shape.rotate((0, PI_Y, 0), (0, PI_Y, 1), 180).translate((-10, 0, 0))
    return shape.translate((-75, 0, 0))


def _pi_end_socket(y):
    socket = block(0.6, 6.2, y - 1.7, y + 1.7, -4.6, -2.1)
    channel = block(0.55, 4.7, y - 0.87, y + 0.87, -3.72, -2.48)
    detent = block(3.23, 4.45, y + 0.82, y + 1.36, -3.72, -2.48)
    # Taper the roof above the full-depth tongue slot. Both long walls and
    # the blind end grow inward at 45° before the last narrow bridge.
    roof = (cq.Workplane("XY", origin=(2.625, y, -3.72)).rect(4.15, 1.74)
            .workplane(offset=-0.40).center(-0.20, 0).rect(3.75, 0.94)
            .loft(ruled=True))
    return socket, channel.union(detent).union(roof)


def pi_cassette():
    cassette = block(-75, -10, 22.75, 25.25, -3.7, -2.1)
    for x in (-71.5, -29.0, -13.5):
        cassette = cassette.union(block(x - 1.3, x + 1.3, 12.2, 35.8, -3.7, -2.1))
    for x, y in PI_CORNERS:
        cassette = cassette.union(_pi_locator(x, y))
    for x in PI_PAD_X:
        for direction in (-1, 1):
            cassette = cassette.union(_pi_tab(x, direction))
    # Stop lug runs alongside the ladder and engages only the forward stop.
    cassette = cassette.union(block(-32, -26, 23.15, 24.85, -3.7, -2.1))
    # Keep the central ladder interrupted at the fixed stop, with a lateral bypass.
    cassette = cassette.cut(block(-26, -18.75, 22.6, 25.4, -4.2, -1.95))
    cassette = cassette.union(block(-28, -17, 25.2, 27.2, -3.7, -2.1))
    cassette = cassette.union(block(-18.7, -17, 24.7, 26.8, -3.7, -2.1))
    # Latch cartridge inserts from the GPIO side into an open-sided socket.
    root = block(-51.5, -46.3, 9.3, 24.3, -4.55, -2.1)
    root = root.cut(block(-50.4, -47.6, 9.2, 13.5, -3.95, -2.35))
    exit_slot = block(-47.65, -46.1, 9.1, 12.23, -3.95, -2.35)
    # Leave the leaf exit open above and bridge only the 2.8 mm cartridge
    # socket between its two supported walls. The roof lip grows at 45°.
    lip = [(9.1, -3.95), (12.23, -3.95), (11.53, -4.65), (9.1, -4.65)]
    cassette = cassette.union(root.cut(exit_slot).cut(yz(lip, -50.4, 4.3)))
    for forward in (False, True):
        for y in (18.5, 29.5):
            socket, opening = _pi_end_socket(y)
            cassette = cassette.union(_pi_end_position(socket, forward))
            cassette = cassette.cut(_pi_end_position(opening, forward))
    # Open jacket eye for a removable tie well outside the populated pin field.
    cassette = cassette.union(block(-75.0, -71.0, 8.0, 13.0, -3.7, -2.1))
    cassette = cassette.cut(block(-74.2, -72.0, 9.0, 10.45, -3.8, -2.0))
    return cassette


def pi_latch(pressed=False):
    # The planar leaf swings away from the keeper. The vertical shoulder
    # catches in the aft direction and the opposite edge cams during insertion.
    offset = 0.95 if pressed else 0.0
    profile = [(-48.4, 10.65), (-34.2, 9.85 + offset),
               (-34.2, 8.65 + offset), (-32.25, 9.85 + offset),
               (-32.25, 11.30 + offset), (-48.4, 12.1)]
    leaf = xy(profile, -3.84, 1.4)
    leaf = leaf.union(block(-50.25, -47.6, 9.3, 13.35, -3.84, -2.44))
    thumb = 0.45 if pressed else 0.0
    tab = [(-43.1, 10.7 + thumb), (-42.4, 7.15 + thumb),
           (-39.1, 7.15 + thumb), (-38.45, 11.6 + thumb)]
    return leaf.union(xy(tab, -3.84, 1.4))


def pi_retainer(forward):
    # Local axial coordinate starts at the short edge and grows into the PCB.
    # The end bridge stays above the board. The two 3 mm toes are on the
    # nominally unpopulated corner lands, leaving the short-edge connector window open.
    # Carry the flat pull grip above the socket plane. It increases the
    # bed contact area while keeping fingers above the CSI/SD opening.
    part = block(-1.4, -0.1, 11.0, 37.0, -5.60, 2.35)
    for y in (12.5, 35.5):
        part = part.union(block(-1.4, -0.3, y - 1.7, y + 1.7, -7.9, -2.1))
        part = part.union(block(-1.4, 3, y - 1.7, y + 1.7, -7.9, -6.55))
    for y in (18.5, 29.5):
        tongue = [(-0.35, y - 0.7), (4.55, y - 0.7), (4.55, y + 0.65),
                  (3.98, y + 1.25), (3.4, y + 1.25), (3.4, y + 0.7),
                  (-0.35, y + 0.7)]
        part = part.union(xy(tongue, -3.6, 1.0))
    return _pi_end_position(part, forward)


def _sonar_hanger(y):
    # Each neck bonds aft of the crossbar and goes below it with a 2 mm
    # gap. Print on the broad profile so the neck and root share layers.
    profile = [
        (145.5, 0), (157.4, 0), (157.4, -15.5), (168.8, -15.5),
        (168.8, -5.0), (173.0, -5.0), (173.0, -6.85), (172.25, -6.85),
        (172.25, -5.5), (170.35, -5.5), (170.35, -28.4),
        (168.8, -28.4), (168.8, -19.0), (154.0, -19.0), (151.5, -4.2),
        (145.5, -2.2),
    ]
    hanger = xz(profile, y + 2.05, 4.1)
    # Pull the transverse retaining key straight outward to drop the board.
    socket = block(168.98, 170.18, y - 2.2, y + 2.2, -27.38, -24.4)
    return hanger.cut(socket)


def _sonar_key(y, pressed=False):
    # The captive lower angle bears on the edge, below the cans. Its fork
    # runs through the hanger with a small positive detent on its far side.
    key = block(168.25, 173.1, y - 3.5, y - 2.15, -27.2, -25.5)
    key = key.union(block(170.40, 173.1, y - 3.5, y + 1.4, -27.2, -25.5))
    key = key.union(block(172.25, 173.1, y - 3.5, y + 1.4, -25.6, -24.45))
    grip = [(169.35, y-2.8), (169.35, y-11.0), (170.35, y-12.0),
            (180.50, y-12.0), (181.50, y-11.0), (181.50, y-3.8),
            (180.50, y-2.8)]
    key = key.union(xy(grip, -27.2, 1.25))
    flex = .20 if pressed else 0.0
    lead = [(169.10, y-3.0), (170.05, y-3.0), (170.05-flex, y+2.12),
            (170.30-flex, y+2.12), (170.05-flex, y+2.75),
            (169.72-flex, y+2.75), (169.28-flex, y+2.02), (169.10, y+2.02)]
    key = key.union(xy(lead, -27.2, 2.47))
    return key


def _echo_foot(y, open_by=0.0):
    # Empty center allows end tabs to clear solder and both pin rows.
    foot = block(122, 142, y - 4.6, y + 4.6, -1.5, 0)
    foot = foot.cut(block(127.5, 136.5, y - 2.8, y + 2.8, -1.6, .1))
    for side in (-1, 1):
        def x(u):
            return 132 + side*u
        seat_x0, seat_x1 = sorted((x(5.6), x(7.55)))
        foot = foot.union(block(seat_x0, seat_x1, y - 2.5, y + 2.5, -7.2, -.1))
        lane = [(7.62,-.8), (9.40,-.8), (9.38+open_by,-8.2),
                (8.87+open_by,-10.25), (7.88+open_by,-10.25),
                (6.92+open_by,-9.29), (6.92+open_by,-9.02), (7.65+open_by,-9.02)]
        foot = foot.union(xz([(x(u), z) for u, z in lane], y + 1.35, 2.7))
    return foot


def _pin_row(count, x, y, step, z0, z1, half=.32):
    pins = [block(x+i*step-half, x+i*step+half, y-half, y+half, z0, z1).val()
            for i in range(count)]
    return cq.Workplane().newObject([cq.Compound.makeCompound(pins)])


def _round_lead(path, radius, bend):
    nodes = [cq.Vector(*point) for point in path]
    wire = cq.Wire.makePolygon(nodes).fillet(bend)
    plane = cq.Plane(origin=nodes[0], normal=nodes[1]-nodes[0])
    return cq.Workplane(plane).circle(radius).sweep(wire)


def _pi_refs(y):
    pcb = block(-75, -10, 9, 39, -6.3, -4.7)
    for x, corner_y in PI_CORNERS:
        hole = cq.Workplane("XY", origin=(x, corner_y, -6.5)).circle(1.375).extrude(2.3)
        pcb = pcb.cut(hole)
    gpio_socket = block(-68.5, -16, 9.05, 14.55, -17.0, -8.05)
    refs = {
        "pi-pcb": pcb,
        "pi-csi": block(-13, -10, 17.5, 30.5, -9.2, -6.3),
        "pi-microsd": block(-77.8, -66.8, 18.45, 29.55, -7.45, -6.3),
        "pi-mini-hdmi-body": block(-68.2, -57, 36.3, 39.3, -9.25, -6.3),
        "pi-usb-data-body": block(-37.35, -29.85, 35.6, 39.3, -9.0, -6.3),
        "pi-usb-power-body": block(-24.75, -17.25, 35.6, 39.3, -9.0, -6.3),
        "pi-flight-power-plug": block(-25.75, -16.25, 39.3, 46.0, -12.8, -6.3),
        "pi-power-lead": _round_lead([(-25.75, 45.5, -9.0), (-27.5, 45.5, -9.0),
                                      (-30, 44.3, -9.0), (-43, 44.3, -9.0)], .48, 1.2),
        "pi-soc": block(-47, -33, 17.4, 31.4, -7.6, -6.3),
        "pi-rf-shield": block(-28.5, -17.5, 20, 31, -7.9, -6.3),
    }
    for row_y, name in ((13.08, "odd"), (10.54, "even")):
        refs[f"pi-gpio-{name}-pins"] = _pin_row(20, -66.63, row_y, 2.54, -12.2, -6.3)
        sockets = _pin_row(20, -66.63, row_y, 2.54, -12.6, -7.9, half=.49)
        gpio_socket = gpio_socket.cut(sockets)
    refs["pi-gpio-low-profile-socket"] = gpio_socket
    for i, x in enumerate((-62.82, -57.74, -47.58, -39.96), 1):
        refs[f"pi-gpio-lead-{i}"] = _round_lead(
            [(x, 9.05, -15.7), (x, 6.5, -15.7), (x, 1.8, -22.7),
             (x, -4.5, -22.7)], .49, 2.0)
    return {name: _pi_position(part, y) for name, part in refs.items()}


def _sonar_refs():
    face_x, y, z = U3_CENTER
    pcb_x = face_x - 12
    refs = {
        "sonar-pcb": block(pcb_x - 1.6, pcb_x, y-22.5, y+22.5, z-10, z+10),
        "sonar-crystal": block(pcb_x, pcb_x+3, y-4.4, y+4.4, z+6.1, z+9.5),
        "sonar-rear-plug": block(161.8, 167.8, y-5.2, y+5.2, -25.3, -22.4),
    }
    pins = []
    for i in range(4):
        py = y + (i - 1.5)*2.54
        pins.append(block(167.8, 170.4, py-.32, py+.32, -24.17, -23.53).val())
        refs[f"sonar-lead-{i+1}"] = _round_lead(
            [(161.8, py, -23.85), (157.7, py, -23.85), (153.1, py-.9, -25.3),
             (150.0, py-2, -25.3)], .40, 1.5)
    refs["sonar-header"] = cq.Workplane().newObject([cq.Compound.makeCompound(pins)])
    for cy, label in ((y+13, "inboard"), (y-13, "outboard")):
        refs[f"sonar-can-{label}"] = cq.Workplane("YZ", origin=(pcb_x, cy, z)).circle(8).extrude(12)
    return refs


def _echo_refs(y):
    refs = {
        "echo-pcb": block(124.5, 139.5, y-6.5, y+6.5, -8.8, -7.2),
        "echo-chip": block(130.3, 133.7, y-1.2, y+1.2, -9.85, -8.8),
    }
    for side, bank in ((-1, "outboard"), (1, "inboard")):
        py = y + side*5.15
        refs[f"echo-{bank}-pins"] = _pin_row(6, 125.65, py, 2.54, -13.8, -8.8)
        holes = _pin_row(6, 125.65, py, 2.54, -14.2, -11.0, half=.49)
        socket = block(124.4,139.6,py-1.23,py+1.23,-18.5,-11.2)
        refs[f"echo-{bank}-plug"] = socket.cut(holes)
        for i, px in enumerate((125.65, 128.19, 138.35), 1):
            refs[f"echo-{bank}-lead-{i}"] = _round_lead(
                [(px, py, -18.5), (px, py, -20.6),
                 (px, py+side*2.3, -22.6), (px, py+side*5.8, -22.6)], .38, 1.1)
    return refs


@lru_cache(maxsize=2)
def parts(mode):
    """Map part names to mounted and flat-bed workplanes."""
    pi_y, echo_y = _variant(mode)
    pi_parts = {
        "pi-glue-base": (_pi_base(), (1, 0, 0), 180),
        "pi-cassette": (pi_cassette(), (1, 0, 0), 180),
        "pi-slide-latch": (pi_latch(), None, 0),
        "pi-sd-end-retainer": (pi_retainer(False), (0, 1, 0), -90),
        "pi-csi-end-retainer": (pi_retainer(True), (0, 1, 0), 90),
    }
    named = {name: (_pi_position(part, pi_y), axis, angle)
             for name, (part, axis, angle) in pi_parts.items()}
    named["echo-foot"] = (_echo_foot(echo_y), (1, 0, 0), 180)
    for y, side in zip(U3_BRACKETS, ("inboard", "outboard")):
        named[f"sonar-hanger-{side}"] = (_sonar_hanger(y), (1, 0, 0), 90)
        named[f"sonar-lower-key-{side}"] = (_sonar_key(y), None, 0)
    return {name: (part, print_face(part, axis, angle))
            for name, (part, axis, angle) in named.items()}


@lru_cache(maxsize=2)
def refs(mode):
    """Installed board, port, pin, and plugged-lead reference solids."""
    pi_y, echo_y = _variant(mode)
    return {**_pi_refs(pi_y), **_sonar_refs(), **_echo_refs(echo_y)}


def _assert_sweep(label, moving, obstacles, start, end):
    """Sweep nominal solids along one service stroke at at most 0.5 mm intervals."""
    from frame import bboxes_overlap, clashes

    count = math.ceil(math.dist(start, end) / .5)
    low = [min(a,b) for a,b in zip(start,end)]
    high = [max(a,b) for a,b in zip(start,end)]
    depth = min(s.BoundingBox().zmin for s in moving.values()) + low[2]
    if depth <= FLOOR:
        raise ValueError(f"{label} goes below the ground datum ({depth:.3f} mm)")

    gauges = {
        name: block(bb.xmin + low[0], bb.xmax + high[0],
                    bb.ymin + low[1], bb.ymax + high[1],
                    bb.zmin + low[2], bb.zmax + high[2]).val()
        for name, s in moving.items() for bb in [s.BoundingBox()]
    }
    for gauge in gauges.values():
        bb = gauge.BoundingBox()
        near_x = max(bb.xmin, min(0.0, bb.xmax))
        near_y = max(bb.ymin, min(0.0, bb.ymax))
        if math.hypot(near_x, near_y) <= 53.0:
            raise ValueError(f"{label} enters the lift guard")
    active = {name: s for name, s in obstacles.items() if any(
        bboxes_overlap(s.BoundingBox(), g.BoundingBox()) for g in gauges.values()
    )}
    for i in range(count+1):
        offset = cq.Vector(*(a + (b-a)*i/count for a,b in zip(start,end)))
        shifted = {n:s.translate(offset) for n,s in moving.items()}
        bad = clashes(shifted, active)
        if bad:
            raise ValueError(f"{label}, offset {offset.toTuple()}: {bad}")
    return {"start_mm": start, "end_mm": end, "nominal_positions": count+1,
            "min_floor_gap_mm": round(depth-FLOOR, 4)}


@lru_cache(maxsize=3)
def checks(mode, camera_angle=0):
    """Assert supported attachment, component datums, and local service motions."""
    from frame import clashes, frame, solid
    import cameras

    pi_y, echo_y = _variant(mode)
    mounted = {n: solid(pair[0]) for n,pair in parts(mode).items()}
    hardware = {n: solid(p) for n,p in refs(mode).items()}
    fixed = frame()
    installed = {**mounted, **hardware}
    hits = clashes(mounted, mounted, identical=True) + clashes(mounted, hardware) + clashes(installed, fixed)
    if hits:
        raise ValueError(f"{mode} front installed interference: {hits}")

    crossbar = fixed["front_crossbar"]
    gaps = {name: round(hardware[f"sonar-{name}"].distance(crossbar), 4)
            for name in ("pcb", "header", "rear-plug")}
    if min(gaps.values()) <= 2.0:
        raise ValueError(f"{mode} U3 crossbar gaps: {gaps}")
    for name in ("pi-glue-base", "echo-foot", "sonar-hanger-inboard", "sonar-hanger-outboard"):
        # The hanger's cantilever projects beyond the panel. Only its
        # intersection with the glue plane is checked against the bond bay.
        pads = mounted[name].intersect(block(50, 185, -54, 54, -.001, .001).val())
        bb = pads.BoundingBox()
        if bb.xmin < 52 or bb.xmax > 158 or max(abs(bb.ymin),abs(bb.ymax)) > 50.5:
            raise ValueError(f"{mode} glue pad outside the flat front panel: {name}")

    depth = min(s.BoundingBox().zmin for s in installed.values())
    if depth < MAX_DEPTH - 1e-5:
        raise ValueError(f"{mode} front assembly nominal depth {-depth:.3f} mm")
    pi_center = hardware["pi-pcb"].BoundingBox().center
    echo_center = hardware["echo-pcb"].BoundingBox().center
    can_faces = [hardware[f"sonar-can-{n}"].BoundingBox() for n in ("inboard","outboard")]
    acoustic_mid = tuple((a+b)/2 for a,b in zip(
        (can_faces[0].xmax, can_faces[0].center.y, can_faces[0].center.z),
        (can_faces[1].xmax, can_faces[1].center.y, can_faces[1].center.z)
    ))
    for actual, expected in ((pi_center.toTuple(), (PI_X, pi_y, PI_BOARD_Z)),
                             (echo_center.toTuple(), (132,echo_y,-8)), (acoustic_mid,U3_CENTER)):
        if math.dist(actual,expected) > 1e-5:
            raise ValueError(f"{mode} nominal anchor drift {actual} vs {expected}")

    report = {}
    def sweep(label, moving, obstacles, start, end):
        report[label] = _assert_sweep(label, moving, obstacles, start, end)

    camera = {n:solid(pair[0]) for n,pair in cameras.parts(mode,camera_angle).items()}
    camera.update({n:solid(wp) for n,wp in cameras.refs(mode,camera_angle).items()})
    all_obstacles = {**installed, **fixed, **camera}
    park = (0,0,0)
    slide = (-5,0,0)
    dropped = (-5,0,-3.5)
    pi_carriage = {n:s for n,s in installed.items() if n.startswith("pi-") and n != "pi-glue-base"}
    # Detach the leading ribbon before actuating the spring and moving aft.
    # The two low-profile plugs can then travel with the cassette.
    release = {**pi_carriage, "pi-slide-latch": solid(_pi_position(pi_latch(True), pi_y))}
    base_obstacles = {n:s for n,s in all_obstacles.items() if n not in pi_carriage}
    disconnected = {n:s for n,s in base_obstacles.items() if n != "camera-csi-ribbon"}
    sweep("pi-cassette-aft", release, disconnected, park, slide)
    sweep("pi-cassette-drop", release, disconnected, slide, dropped)

    peripherals = {
        "microsd": (("pi-microsd",), (-21,0,0)),
        "power": (("pi-flight-power-plug", "pi-power-lead"), (0,8,0)),
        "gpio": (tuple(n for n in pi_carriage if n == "pi-gpio-low-profile-socket"
                       or n.startswith("pi-gpio-lead-")), (0,0,-6)),
    }
    for access_name, (moving_names, travel) in peripherals.items():
        active = {n:pi_carriage[n] for n in moving_names}
        relative_fixed = {n:s for n,s in pi_carriage.items() if n not in moving_names}
        for pose, start in (("seated", park), ("released", dropped)):
            obstacles = {**(base_obstacles if pose=="seated" else disconnected), **{
                n:s.translate(cq.Vector(*start)) for n,s in relative_fixed.items()
            }}
            end = tuple(a+b for a,b in zip(start, travel))
            sweep(f"pi-{access_name}-{pose}", active, obstacles, start, end)

    power_end = hardware["pi-flight-power-plug"].translate(cq.Vector(0,8,0))
    power_gusset = min(power_end.distance(s) for n,s in fixed.items() if n.startswith("front_gusset"))
    if power_gusset < .49:
        raise ValueError(f"{mode} seated power pull gusset gap: {power_gusset:.3f} mm")

    board = hardware["sonar-pcb"]
    locked_contacts = {
        "pi-aft-latch": mounted["pi-slide-latch"].translate(cq.Vector(-.5,0,0))
                        .intersect(mounted["pi-glue-base"]).Volume(),
        "pi-slide-shelves": mounted["pi-cassette"].translate(cq.Vector(0,0,-.8))
                             .intersect(mounted["pi-glue-base"]).Volume(),
        "echo-end-lips": hardware["echo-pcb"].translate(cq.Vector(0,0,-.5))
                         .intersect(mounted["echo-foot"]).Volume(),
    }
    for y, side in zip(U3_BRACKETS, ("inboard","outboard")):
        key = f"sonar-lower-key-{side}"
        locked_contacts[key] = mounted[key].translate(cq.Vector(0,-.5,0)).intersect(
            mounted[f"sonar-hanger-{side}"]
        ).Volume()
        locked_contacts[f"sonar-pcb-support-{side}"] = board.translate(cq.Vector(0,0,-.5)).intersect(
            mounted[key]
        ).Volume()
        stationary = {n:s for n,s in all_obstacles.items() if n != key}
        sweep(f"{key}-release", {key:solid(_sonar_key(y,True))}, stationary, park, (0,-6,0))
    if min(locked_contacts.values()) <= .001:
        raise ValueError(f"{mode} latch or retention shoulder failed to engage: {locked_contacts}")
    sonar = {n:s for n,s in hardware.items() if n.startswith("sonar-")}
    plug = {n:s for n,s in sonar.items() if n == "sonar-rear-plug" or n.startswith("sonar-lead-")}
    sweep("sonar-plug-unplug", plug, {n:s for n,s in all_obstacles.items() if n not in plug},
          park, (-7,0,0))
    bare_sonar = {n:s for n,s in sonar.items() if n not in plug}
    stationary = {n:s for n,s in all_obstacles.items() if n not in sonar and not n.startswith("sonar-lower-key")}
    if mode == "E":
        stationary.pop("camera-csi-ribbon")
    sweep("sonar-pcb-drop", bare_sonar, stationary, park, (0,0,-4))
    if mode == "E":
        # Move beyond the hanger cheeks and outboard of the nose-rail guide.
        sweep("sonar-clear-hangers", bare_sonar, stationary, (0,0,-4), (3,0,-4))
        sweep("sonar-outboard", bare_sonar, stationary, (3,0,-4), (3,-16,-4))
        sweep("sonar-withdraw", bare_sonar, stationary, (3,-16,-4), (18,-16,-4))
    else:
        sweep("sonar-withdraw", bare_sonar, stationary, (0,0,-4), (18,0,-4))

    echo = {n:s for n,s in hardware.items() if n.startswith("echo-")}
    echo_obstacles = {n:s for n,s in all_obstacles.items() if n not in echo}
    echo_obstacles["echo-foot"] = solid(_echo_foot(echo_y,1.0))
    sweep("echo-board-lower", echo, echo_obstacles, park, (0,0,-4))

    return {"pi_datum_cad_mm": [PI_X, pi_y, PI_BOARD_Z],
            "csi_exit_cad_mm": [PI_CSI_X, pi_y, PI_CSI_Z],
            "echo_datum_cad_mm": [132,echo_y,-8.0],
            "sonar_face_cad_mm": list(U3_CENTER), "sonar_crossbar_gap_mm": gaps,
            "installed_depth_mm": round(-depth,4),
            "seated_power_pull_gusset_gap_mm": round(power_gusset,4),
            "petg_full_solid_mass_g": round(sum(s.Volume() for s in mounted.values())*.00127,3),
            "locked_motion_interference_mm3": {n:round(v,5) for n,v in locked_contacts.items()},
            "stroke_scope": "Front electronics, camera assembly and nominal airframe. Disconnect the CSI flex "
                            "before sliding the Pi. Clear the E ribbon before lowering U3.",
            "sweeps": report}
