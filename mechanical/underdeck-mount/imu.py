"""Deck-mounted IMU adapter family, in mm. Local +Z points away from the deck."""
import math

import cadquery as cq

CENTER = (-97.0, 11.0)
# X span, Y span, connector family. The contact lands require a real-board survey.
PRESETS = {
    "gy521": (20.8, 15.6, "header"),
    "stemma-qt": (25.4, 17.8, "qt"),
    "qt-icm20948": (25.7, 17.7, "qt"),
    "qt-bno055": (25.4, 20.32, "qt"),
    "qt-bno085": (25.6, 22.7, "qt"),
    "compact": (16.0, 16.0, "compact"),
    "compact-20x15": (20.0, 15.0, "compact"),
}
VARIANTS = tuple(PRESETS)
ADAPTER_TOP = 2.9
ADAPTER_BOTTOM = 4.5
PCB_TOP = 7.45
PCB_BOTTOM = PCB_TOP + 1.6
ROUND_KEY = (-12.0, -10.0)
SQUARE_KEY = (12.0, 10.0)


def _box(x, y, z, w, d, h):
    return cq.Workplane("XY").box(w, d, h, centered=(True, True, False)).translate((x, y, z))


def _pin(x, y, z, radius, height):
    return cq.Workplane("XY").circle(radius).extrude(height).translate((x, y, z))


def _stroke(x, y, u, v, width, z, h):
    dx, dy = u - x, v - y
    return (_box(0, 0, z, math.hypot(dx, dy) + width * .45, width, h)
            .rotate((0, 0, 0), (0, 0, 1), math.degrees(math.atan2(dy, dx)))
            .translate(((x + u) / 2, (y + v) / 2, 0)))


# Single-stroke block lettering is independent of installed fonts and sliceable
# with a 0.4 mm nozzle. Paths are traced as seen from below the released adapter.
_GLYPHS = {
    "+": ("35", "17"), "X": ("08", "26"), "F": ("602", "35"),
    "W": ("06482",), "D": ("0675210",), "Y": ("047", "24"),
    "R": ("602543", "48"), "I": ("02", "17", "68"), "G": ("2068754",),
    "H": ("06", "28", "35"), "T": ("02", "17"),
}


def _legend(base, words, row):
    x = -8.3
    for ch in words:
        for path in _GLYPHS.get(ch, ()):
            for a, b in zip(path, path[1:]):
                def point(n):
                    return x + int(n) % 3 * .67, row + (1 - int(n) // 3) * 1.05
                base = base.union(_stroke(*point(a), *point(b), .62, 1.59, .41))
        x += 1.15 if ch == " " else 2.07
    return base


def _base():
    p = _box(0, -12, 0, 34, 6, 1.6).union(_box(0, 12, 0, 34, 6, 1.6))
    for x in (-15, 15):
        p = p.union(_box(x, 0, 0, 2, 20.6, 1.6))
    p = p.union(_stroke(-14.5, -9.7, 14.5, 9.7, 1.6, 0, 1.6))
    for x, y in (ROUND_KEY, SQUARE_KEY, (-12, 10)):
        p = p.union(_pin(x, y, 0, 2.55, ADAPTER_TOP))
    p = p.union(_pin(*ROUND_KEY, ADAPTER_TOP, 1.4, 1))
    p = p.union(_box(*SQUARE_KEY, ADAPTER_TOP, 2, 4, 1))
    for s in (-1, 1):
        # Two end piers support a 3 mm bridge. The finger on the adapter
        # springs through its side window and bears on the bridge in shear.
        for x in (4.6, 9.2):
            p = p.union(_box(x, s*13.6, 1.59, 1.6, 1.6, 4.71))
        p = p.union(_box(6.9, s*13.6, 4.66, 6.2, 1.6, 1.65))
    p = _legend(p, "+X FWD", -11.35)
    return _legend(p, "+Y RIGHT", 11.35)


def _adapter(l, w, family):
    a, b = l/2, w/2
    p = _box(0, -9.2, ADAPTER_TOP, 31.5, 1.6, 1.6)
    p = p.union(_box(0, 9.2, ADAPTER_TOP, 31.5, 1.6, 1.6))
    p = p.union(_box(0, 0, ADAPTER_TOP, 1.6, 19.2, 1.6))
    for x, y in (ROUND_KEY, SQUARE_KEY, (-12, 10)):
        p = p.union(_box(x, y, ADAPTER_TOP, 5.4, 6.6, 1.6))
    for s in (-1, 1):
        # Cantilever is free along its length. The inboard clearance is open
        # through the print and the tip remains reachable from the bottom.
        p = p.union(_box(-9.9, s*10.7, ADAPTER_TOP, 2.2, 3.5, 1.6))
        p = p.union(_box(-.85, s*11.9, ADAPTER_TOP, 18.4, 1.4, 1.6))
        tooth = [(s*12.2, 2.9), (s*12.65, 2.9), (s*13.50, 3.75),
                 (s*13.50, 4.50), (s*12.2, 4.50)]
        p = p.union(cq.Workplane("YZ").polyline(tooth).close().extrude(2.4).translate((5.7,0,0)))
        # Only the fixed end of each board leaf shares the transverse rail.
        # The QT socket approaches either short end through its open middle.
        beam_x = s*(a+1.0)
        tip_y = 6.0 if family == "qt" else b-4.1
        p = p.union(_box(beam_x, (-9.9+tip_y)/2, ADAPTER_TOP, 1.4, tip_y+9.9+1.4, 1.6))
        # Reinforce the leaf at its root with a continuous radius.
        p = p.union(_pin(beam_x, -9.6, ADAPTER_TOP, 1.55, 1.6))
        for sy in (-1, 1):
            y = sy*(b-1.6)
            # Connect the four board seats independently to the stiff spine.
            x = s*(a - (3.0 if family == "qt" else 1.35))
            end = sy*9.6
            p = p.union(_box(x, (end+y)/2, ADAPTER_TOP, 3, abs(end-y)+3, 1.6))
            p = p.union(_box(x, y, ADAPTER_BOTTOM, 3, 3, PCB_TOP-ADAPTER_BOTTOM))
            # Stops stay on the PCB perimeter; the wired side is clear below it.
            stop_y = sy*(b+0.30+0.55)
            p = p.union(_box(x, (y+stop_y)/2, ADAPTER_TOP, 2, abs(y-stop_y)+1.1, 1.6))
            p = p.union(_box(x, stop_y, ADAPTER_BOTTOM, 2.2, 1.1, PCB_TOP+1.0-ADAPTER_BOTTOM))
        # Chamfer the approach side of the lip. A 0.55 mm overlap holds the
        # opposite face; the narrow projecting underside spans two bead widths.
        wall = [(a+.30, ADAPTER_BOTTOM), (a+1.70, ADAPTER_BOTTOM),
                (a+1.70, 10.94), (a+.50, 10.94), (a-.55, 9.89),
                (a-.55, PCB_TOP+1.95), (a+.30, PCB_TOP+1.95)]
        p = p.union(cq.Workplane("XZ").polyline([(s*x,z) for x,z in wall])
                    .close().extrude(2.0).translate((0,tip_y+.9,0)))
        # Short side gussets support the flat, load-bearing shoulder as a
        # 1.12 mm bridge. The 45-degree tips clear the installed board.
        gusset = [(s*(a+.34), PCB_TOP+1.95-.68), (s*(a+.34), PCB_TOP+1.95+.03),
                  (s*(a-.34), PCB_TOP+1.95+.03), (s*(a-.34), PCB_TOP+1.95)]
        for offset in (.9, -.66):
            p = p.union(cq.Workplane("XZ").polyline(gusset).close().extrude(.44)
                        .translate((0,tip_y+offset,0)))
        # Relieve the corner of the nearby key block alongside the front pier.
        p = p.cut(_box(9.2,s*13.7,ADAPTER_TOP-.05,2.05,2.25,1.7))
        # The back fence locates the PCB during insertion and gives the second
        # X datum without closing either middle connector opening.
        fx = s*(a+.9)
        fence_y = -6.4 if family == "qt" else -b+1.6
        p = p.union(_box(fx, fence_y, ADAPTER_BOTTOM, 1.2, 2, PCB_TOP+.9-ADAPTER_BOTTOM))
    # Continue both bores through the neighboring standoffs. The QT corner
    # seats sit inboard of the keys, leaving a continuous printed load path.
    p = p.cut(_pin(*ROUND_KEY, ADAPTER_TOP-.1, 1.65, 9))
    return p.cut(_box(*SQUARE_KEY, ADAPTER_TOP-.1, 2.5,4.5,9))


def _installed(wp):
    return wp.rotate((0,0,0), (1,0,0), 180).translate((CENTER[0], -CENTER[1], 0))


def _print(wp):
    b = wp.val().BoundingBox()
    return wp.translate((-(b.xmin+b.xmax)/2, -(b.ymin+b.ymax)/2, -b.zmin))


def parts(variant="gy521"):
    l, w, family = PRESETS[variant]
    shapes = {"imu-base": _base(), "imu-adapter-"+variant: _adapter(l,w,family)}
    return {name: (_installed(p), _print(p)) for name,p in shapes.items()}


def service_route(variant="gy521", drop=0.):
    """Installed service-tail proxy, ending in the deck guide at (-79,30,-3.8)."""
    from sonar import routed_cable
    l,w,family = PRESETS[variant]
    def controls(loop,dz):
        if family == "qt":
            start = l/2+4.8
            z = PCB_BOTTOM+1.5+dz
            return [(start,0,z),(start+4.3,0,z),(22+loop,6,16.2),
                    (22+loop,16,18.5),(7,18,10.6),(8.5,19,3.8),(18,19,3.8)]
        y = w/2-1.45
        return [(0,y,PCB_BOTTOM+10.5+dz),(0,y,24.7+dz*.35),
                (-6-loop,y+2,25.1),(-6-loop,17,22),
                (3,19,8),(8,19,3.8),(18,19,3.8)]
    cable = routed_cable(lambda k:controls(k,drop), lambda k:controls(k,0),
                         reserve=4., bend=1.6, radius=.95)
    return _installed(cable)


def refs(variant="gy521"):
    l, w, family = PRESETS[variant]
    r = {"imu-pcb": _box(0,0,PCB_TOP,l,w,1.6),
         "imu-sensor-package": _box(0,0,PCB_BOTTOM,4,4,1.2)}
    if family == "qt":
        for s, label in ((-1, "aft"), (1, "forward")):
            r["imu-qt-"+label] = _box(s*(l/2-1.8),0,PCB_BOTTOM,3.6,6,3)
            r["imu-plug-"+label] = _box(s*(l/2+2.4),0,PCB_BOTTOM+.2,4.8,6.2,2.6)
    else:
        row = 8 if family == "header" else 6
        r["imu-header"] = _box(0,w/2-1.45,PCB_BOTTOM,2.54*row,2.54,2.5)
        r["imu-plug"] = _box(0,w/2-1.45,PCB_BOTTOM+2.5,2.54*row,2.6,8)
    installed = {name:_installed(p) for name,p in r.items()}
    installed["imu-harness-flexible"] = service_route(variant)
    return installed


def pads():
    return [(CENTER[0], CENTER[1]+s*12, 34, 6) for s in (-1, 1)]
