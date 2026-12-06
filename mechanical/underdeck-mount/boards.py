"""Screw-free Pi Zero 2 W and XIAO ESP32-S3 carriers (millimetres).

Installed coordinates are deck X, negative deck Y, deck Z.  Electronics and
terminated connectors are nominal fit proxies, with the PCBs at the specified
installed height.  The adhesive contacts are at Z=0.
"""

import cadquery as cq


PI_Y = 24.0
PI_CORNERS = ((-71.5, 12.5), (-71.5, 35.5), (-13.5, 12.5), (-13.5, 35.5))
PI_PAD_X = (-69.0, -30.0)
PI_PAD_Y = (12.5, 35.5)
XIAO_X = -52.0
XIAO_PAD_X = (-62.5, -41.5)
XIAO_PAD_Y = (-43.5, -23.5)
XIAO_SEAT_DROP = 1.0


def block(x0, x1, y0, y1, z0, z1):
    """Create a box from its six bounds."""
    return cq.Workplane("XY", origin=(x0, y0, z0)).box(
        x1 - x0, y1 - y0, z1 - z0, centered=(False, False, False)
    )


def yz(profile, x0, length):
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(profile).close().extrude(length)


def xy(profile, z0, height):
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(profile).close().extrude(height)


def print_face(part, axis=None, angle=180):
    if axis is not None:
        part = part.rotate((0, 0, 0), axis, angle)
    bounds = part.val().BoundingBox()
    return part.translate((-bounds.xmin, -bounds.ymin, -bounds.zmin))


def pi_base():
    base = block(-70.4, -24, 22.6, 25.4, -1.6, 0)
    for px in PI_PAD_X:
        base = base.union(block(px - 1.4, px + 1.4, 12.5, 35.5, -1.6, 0))
        for py in PI_PAD_Y:
            base = base.union(block(px - 5, px + 5, py - 4, py + 4, -1.6, 0))
        for side in (-1, 1):
            # 45-degree shelf accepts the cassette's matching beveled tab.
            # The root starts within the adhesive pad and grows outward.
            rail = [(14.95, -0.35), (15.5, -0.35), (16.75, -1.6),
                    (16.75, -4.6), (13.35, -4.6), (14.95, -3.0)]
            base = base.union(yz([(PI_Y + side * u, z) for u, z in rail], px, 4))
    # Fit stop and thumb-latch keeper on separate load paths.
    base = base.union(block(-26, -24, 23.1, 24.9, -4.1, -0.4))
    keeper = block(-37.2, -34.4, 7.25, 9.2, -3.85, -2.8)
    root = (cq.Workplane("XY", origin=(-35.8, 8.225, -2.8)).rect(2.8, 1.95)
            .workplane(offset=2.4).center(1.5, 0.875).rect(1.0, 0.20)
            .loft(ruled=True))
    base = base.union(keeper.union(root))
    # A pre-threaded removable tie bears on the enclosed deck-side eye.
    anchor = block(-33.8, -29.2, 8.55, 10.7, -2.05, -0.35)
    eye = block(-32.85, -30.25, 8.2, 17.0, -1.66, -0.55)
    return base.union(anchor).cut(eye)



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
    part = block(-1.15, -0.1, 11.65, 36.35, -3.65, -2.1)
    for y in (12.5, 35.5):
        part = part.union(block(-1.15, -0.3, y - 1.7, y + 1.7, -7.9, -2.1))
        part = part.union(block(-1.15, 3, y - 1.7, y + 1.7, -7.9, -6.55))
    for y in (18.5, 29.5):
        tongue = [(-0.35, y - 0.7), (4.55, y - 0.7), (4.55, y + 0.65),
                  (3.98, y + 1.25), (3.4, y + 1.25), (3.4, y + 0.7),
                  (-0.35, y + 0.7)]
        part = part.union(xy(tongue, -3.6, 1.0))
    return _pi_end_position(part, forward)


def xiao_base():
    drop = XIAO_SEAT_DROP
    base = block(-63.5, -40.5, -35.5, -32.5, -1.6, 0)
    for x in XIAO_PAD_X:
        base = base.union(block(x - 1.5, x + 1.5, -46, -21, -1.6, 0))
        for y in XIAO_PAD_Y:
            base = base.union(block(x - 2.5, x + 2.5, y - 2.5, y + 2.5, -1.6, 0))
    # Central ribs approach four small hard contacts between the header rows.
    # The front pair sit behind the receptacle insertion envelope.
    for x, y in ((-58.9, -39.45), (-45.1, -39.45), (-55.6, -25.2), (-50.55, -25.2)):
        base = base.union(block(x - 0.8, x + 0.8, min(y, -34), max(y, -34), -1.6, 0))
        seat = block(x - 1.5, x + 1.5, y - 1.5, y + 1.5, -6.4 - drop, 0)
        if y < -34:
            # Relieve the terminated pin on the deck-facing side of the row.
            pin_x = XIAO_X + (-7.62 if x < XIAO_X else 7.62)
            x0, x1 = sorted((pin_x, x + (-1.6 if x < XIAO_X else 1.6)))
            seat = seat.cut(block(x0, x1, -40.28, -37.88, -6.5 - drop, -4.65 - drop))
            relief = (cq.Workplane("XY", origin=(pin_x, -39.08, -6.5 - drop))
                      .circle(1.2).extrude(1.85))
            seat = seat.cut(relief)
        base = base.union(seat)
    # A receiver stop on the aft PCB shoulders takes the USB insertion load.
    stop = [(-24.2, -1.6), (-23.7, -1.6), (-21.55, -3.75 - drop),
            (-21.55, -8 - drop), (-23.2, -8 - drop), (-23.2, -6.4 - drop),
            (-24.0, -5.6 - drop), (-24.2, -5.6 - drop)]
    for x in (-55.6, -50.55):
        base = base.union(yz(stop, x - 1.5, 3.0))
    # Short corner guides register both X edges without crossing the populated
    # header-row span. The left nose shoulder also takes plug withdrawal load.
    for x0, x1 in ((-62.6, -61.2), (-42.8, -41.4)):
        for y in (-44.4, -24.9):
            guide = block(x0, x1, y, y + 1.4, -8 - drop, -1.4)
            if x0 < XIAO_X and y > -34:
                guide = guide.cut(block(-62.7, -62.38, y - 0.1, y + 1.5, -3.24, -1.74))
            if x0 > XIAO_X and y < -34:
                guide = guide.cut(block(-41.62, -41.3, y - 0.1, y + 1.5, -3.24, -1.74))
            base = base.union(guide)
    base = base.union(block(-62.6, -60, -46, -44.8, -8 - drop, -1.4))
    # The diagonally opposed clip roots fit narrow cartridge receivers.

    for y in (-44.5, -23.5):
        holder = block(-65.0, -61.4, y - 1.5, y + 1.5, -3.65, -1.25)
        socket = block(-65.2, -62.4, y - 0.88, y + 0.88, -3.25, -1.75)
        holder = holder.cut(socket)
        sign = -1 if y == -23.5 else 1
        relief = [(-1.65, -4), (0.05, -4), (0.05, -3.12),
                  (-0.5, -1.88), (-1.65, -1.88)]
        holder = holder.cut(yz([(y + sign * u, z) for u, z in relief], -65.1, 3.75))
        if y < -34:
            holder = holder.mirror("YZ", (XIAO_X, 0, 0))
        base = base.union(holder)
    return base


def xiao_clip(front, pressed=False):
    # The short edge faces local positive u. Print in the u/Z plane, so the
    # sideways flex of the leaf and cam is in the layer plane.
    edge = -44.5 if front else -23.5
    sign = 1 if front else -1
    release = 0.9 if pressed else 0.0
    drop = XIAO_SEAT_DROP
    profile = [(-0.72, -1.88), (0.72, -1.88), (-0.35, -3.1),
               (-0.35 - release, -7.1 - drop), (-0.18 - release, -8.20 - drop),
               (0.55 - release, -8.28 - drop),
               (0.55 - release, -8.58 - drop), (0.0 - release, -9.15 - drop),
               (-1.45, -9.7 - drop), (-1.5 - release, -7.1 - drop), (-1.62, -3.3)]
    leaf = yz([(edge + sign * u, z) for u, z in profile], -64.95, 2.40)
    root = block(-64.95, -62.5, edge - 0.72, edge + 0.72, -3.1, -1.88)
    toe = [(edge + sign * u, z) for u, z in profile[3:9]]
    clip = leaf.union(root).union(yz(toe, -62.6, 2.55))
    if front:
        return clip.mirror("YZ", (XIAO_X, 0, 0))
    return clip


def _pi_board():
    pcb = block(-75, -10, 9, 39, -6.2, -4.6)
    for x, y in PI_CORNERS:
        hole = cq.Workplane("XY", origin=(x, y, -6.5)).circle(1.375).extrude(2.3)
        pcb = pcb.cut(hole)
    return pcb


def _pin_row(count, first_x, first_y, step_x, step_y, z0, z1):
    pins = []
    for i in range(count):
        x = first_x + i * step_x
        y = first_y + i * step_y
        pins.append(block(x - 0.32, x + 0.32, y - 0.32, y + 0.32, z0, z1).val())
    return cq.Workplane().newObject([cq.Compound.makeCompound(pins)])


def refs():
    """Installed component bodies and replaceable connector fit proxies."""
    pi = {
        "pi-pcb": _pi_board(),
        "pi-csi": block(-13, -10, 17.5, 30.5, -9.2, -6.2),
        "pi-microsd": block(-77.8, -66.8, 18.45, 29.55, -7.45, -6.2),
        "pi-mini-hdmi-body": block(-68.2, -57, 36.3, 39.3, -9.25, -6.2),
        "pi-usb-data-body": block(-37.35, -29.85, 35.6, 39.3, -9.0, -6.2),
        "pi-usb-power-body": block(-24.75, -17.25, 35.6, 39.3, -9.0, -6.2),
        "pi-flight-power-plug": block(-25.75, -16.25, 39.3, 53, -12.8, -6.2),
        "pi-soc": block(-47, -33, 17.4, 31.4, -7.6, -6.2),
        "pi-rf-shield": block(-28.5, -17.5, 20, 31, -7.9, -6.2),
        "pi-gpio-odd-pins": _pin_row(20, -66.63, 13.08, 2.54, 0, -12.2, -6.2),
        "pi-gpio-even-pins": _pin_row(20, -66.63, 10.54, 2.54, 0, -12.2, -6.2),
        "pi-gpio-housing-envelope": block(-68.5, -16, 4, 17, -21.2, -6.2),
        "pi-gpio-bend-envelope": block(-68.5, -16, -8, 17, -29, -21.2),
    }
    xiao = {
        "xiao-pcb": block(-60.9, -43.1, -44.5, -23.5, -8, -6.4),
        # Installed bounds derived from Seeed XIAO-ESP32S3 v2 STEP, with
        # the actual extrusion thickness of the PCB left as a fit parameter.
        "xiao-usbc-body": block(-56.462, -47.522, -46.004, -38.704, -7.39, -3.19),
        "xiao-usbc-plug": block(-60, -44, -61, -46.004, -9.79, -0.79),
        "xiao-rf-shield": block(-58.3, -45.7, -37.767, -27.167, -6.4, -4.4),
        "xiao-ufl": block(-48.823, -45.723, -26.744, -23.744, -6.4, -5.15),
        "xiao-boot": block(-58.724, -57.124, -44.187, -41.587, -6.4, -5.67),
        "xiao-reset": block(-46.866, -45.266, -44.205, -41.605, -6.4, -5.67),
        "xiao-west-pins": _pin_row(7, -59.62, -41.62, 0, 2.54, -14, -8),
        "xiao-east-pins": _pin_row(7, -44.38, -41.62, 0, 2.54, -14, -8),
        "xiao-west-housing-envelope": block(-62.12, -57.12, -42.62, -25.38, -22, -8),
        "xiao-east-housing-envelope": block(-46.88, -41.88, -42.62, -25.38, -22, -8),
        "xiao-west-wire-envelope": block(-64.5, -57.12, -42.62, -25.38, -29, -22),
        "xiao-east-wire-envelope": block(-46.88, -39.5, -42.62, -25.38, -29, -22),
    }
    return {**pi, **{name: part.translate((0, 0, -XIAO_SEAT_DROP)) for name, part in xiao.items()}}


def service_envelopes():
    """Nominal plug clearance gauges for service, separate from installed parts."""
    xiao_plug = block(-60, -44, -69.5, -44.5, -11.29, 0.71)
    return {
        "pi-mini-hdmi-overmold": block(-69, -56.2, 39.3, 56.0, -13.5, -5.5),
        "pi-usb-data-overmold": block(-38.5, -28.7, 39.3, 55.0, -12.8, -5.5),
        "xiao-usbc-12mm-corridor": xiao_plug.translate((0, 0, -XIAO_SEAT_DROP)),
    }


def pads():
    """Glue pad centers and dimensions in deck coordinates."""
    return [(x, -y, 10, 8) for x in PI_PAD_X for y in PI_PAD_Y] + [
        (x, -y, 5, 5) for x in XIAO_PAD_X for y in XIAO_PAD_Y
    ]


def parts():
    """Map each print part to its installed and flat-print geometry."""
    components = [
        ("pi-glue-base", pi_base(), (1, 0, 0), 180),
        ("pi-cassette", pi_cassette(), (1, 0, 0), 180),
        ("pi-slide-latch", pi_latch(), None, 0),
        ("pi-sd-end-retainer", pi_retainer(False), (0, 1, 0), -90),
        ("pi-csi-end-retainer", pi_retainer(True), (0, 1, 0), 90),
        ("xiao-cradle", xiao_base(), (1, 0, 0), 180),
        ("xiao-aft-clip", xiao_clip(False), (0, 1, 0), -90),
        ("xiao-usb-clip", xiao_clip(True), (0, 1, 0), 90),
    ]
    return {name: (solid, print_face(solid, axis, angle))
            for name, solid, axis, angle in components}
