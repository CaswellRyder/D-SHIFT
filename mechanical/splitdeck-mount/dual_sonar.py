"""Optional second HC-SR04 ultrasonic mounts (100% screwless, support-free).

Provides two screwless dual-sonar options in the Split-Deck CAD frame
(X forward, Y_cad = -deck Y left, Z up, deck underside Z = 0):

1. Aft downward altitude/floor-guard HC-SR04 at deck (-115, 0, -25.1) mm
   (PCB at Z = -13.1..-11.5 mm, twin cans facing -Z down, baseline across Y),
   plus a dedicated snap-in aft Echo level-shifter foot at (-115, -39, -8) mm.
   Compatible with BOTH Split D (45 mm stock camera) and Split E (150 mm nose).

2. Mirrored left-forward HC-SR04 hanger & lower-key pair at deck (184, -24, -15.5) mm
   for Split E (150 mm nose camera), where the left front bay is unoccupied.
"""

from functools import lru_cache

import cadquery as cq

from front import (
    FLOOR,
    U3_BRACKETS,
    U3_CENTER,
    _assert_sweep,
    _echo_foot,
    _echo_refs,
    _round_lead,
    _sonar_hanger,
    _sonar_key,
    block,
    print_face,
    yz,
)

AFT_SONAR_X = -115.0
AFT_SONAR_Y = 0.0
AFT_SONAR_PCB_TOP_Z = -16.0   # 16.0 mm standoff clears both 6 mm low-profile & 14 mm standard Dupont plugs.
AFT_SONAR_PCB_BOT_Z = -17.6   # 1.6 mm PCB thickness
AFT_SONAR_CAN_BOT_Z = -29.6   # 12.0 mm cans facing straight down (-Z); 14.85 mm floor gap (> Pi's 13.85 mm)
AFT_ECHO_X = -115.0
AFT_ECHO_Y = -39.0            # Right aft bay (deck +39 mm), next to aft sonar & XIAO


def _aft_sonar_cradle(released=False):
    """One-piece screwless snap-in cradle for downward aft HC-SR04.

    Printed upside-down (glue face on build plate Z=0): zero supports, zero
    micro-gaps, and <= 2.4 mm unsupported catch-lip span (matching the proven
    BNO055 catch geometry). Two 2.2 mm wide flexible short-end catches retain
    the 45 x 20 x 1.6 mm PCB; four unified L-corner seat towers locate it with
    0.25 mm nominal play while leaving the entire upper center open for both
    straight (+Z, up to 14 mm Dupont) and right-angle (+/-X) 4-pin headers and
    the underside completely clear of the twin Ø16 mm cans and crystal.
    """
    cx, cy = AFT_SONAR_X, AFT_SONAR_Y
    z_top = AFT_SONAR_PCB_TOP_Z
    z_bot = AFT_SONAR_PCB_BOT_Z
    # Symmetric glue-pad frame on Z=0 (574 mm^2 flat bed contact).
    parts = [
        block(cx - 12.5, cx + 12.5, cy - 27.0, cy - 19.6, -1.6, 0.0),
        block(cx - 12.5, cx + 12.5, cy + 19.6, cy + 27.0, -1.6, 0.0),
        block(cx + 10.2, cx + 12.5, cy - 20.0, cy + 20.0, -1.6, 0.0),
        block(cx - 12.5, cx - 10.2, cy - 20.0, cy + 20.0, -1.6, 0.0),
    ]
    # Four unified L-corner towers: flat Z-seat shelf bearing on the unpopulated
    # PCB corners plus X/Y retaining pocket walls (0.25 mm play, zero micro-gaps).
    for sx in (-1, 1):
        for sy in (-1, 1):
            # PCB Z-seat shelf (clear of Ø16 cans at |Y|=13 R=8)
            x0, x1 = sorted((cx + sx * 7.05, cx + sx * 10.25))
            y0, y1 = sorted((cy + sy * 20.10, cy + sy * 22.75))
            parts.append(block(x0, x1, y0, y1, z_top, -1.4))
            # Outer X corner retaining wall
            x0, x1 = sorted((cx + sx * 10.25, cx + sx * 12.05))
            y0, y1 = sorted((cy + sy * 20.10, cy + sy * 24.50))
            parts.append(block(x0, x1, y0, y1, z_bot + 0.1, -1.4))
            # Outer Y corner retaining wall (stays >= 3.9 mm clear of central snap catch)
            x0, x1 = sorted((cx + sx * 5.00, cx + sx * 12.05))
            y0, y1 = sorted((cy + sy * 22.75, cy + sy * 24.50))
            parts.append(block(x0, x1, y0, y1, z_bot + 0.1, -1.4))

    # Two short-end cantilevered snap catches at Y = +/-22.75 mm, centered at X = cx.
    # 2.2 mm wide (matching proven BNO055 catch), 1.75 mm stem thickness (0.86%
    # bending strain at 0.85 mm snap deflection), 0.70 mm PCB overlap, 0.80 mm
    # clear of Ø16 mm cans, 45 deg lead-in ramp for support-free upside-down print.
    flex = 1.15 if released else 0.0
    for sy in (-1, 1):
        def y_at(u, z):
            shift = flex * min(1.0, max(0.0, (-z - 1.6) / (-z_bot - 1.6)))
            return cy + sy * (u + shift)

        prof = [
            (22.75, -1.4),
            (24.50, -1.4),
            (24.50, z_bot - 1.50),
            (23.16, z_bot - 1.50),
            (21.80, z_bot - 0.14),
            (21.80, z_bot - 0.10),
            (22.75, z_bot - 0.10),
        ]
        catch = yz([(y_at(u, z), z) for u, z in prof], cx - 1.1, 2.2)
        parts.append(catch)

    built, *rest = parts
    for shape in rest:
        built = built.union(shape)
    return built


def _aft_sonar_refs():
    """Nominal Elegoo HC-SR04 board, cans, crystal, 4-pin header, and rear plug."""
    cx, cy = AFT_SONAR_X, AFT_SONAR_Y
    zt, zb = AFT_SONAR_PCB_TOP_Z, AFT_SONAR_PCB_BOT_Z
    refs = {
        "sonar-aft-pcb": block(cx - 10.0, cx + 10.0, cy - 22.5, cy + 22.5, zb, zt),
        "sonar-aft-crystal": block(cx + 6.1, cx + 9.5, cy - 4.4, cy + 4.4, zb - 3.0, zb),
        "sonar-aft-rear-plug": block(cx - 9.8, cx - 6.9, cy - 5.2, cy + 5.2, zt + 2.6, zt + 14.0),
    }
    pins = []
    for i in range(4):
        py = cy + (i - 1.5) * 2.54
        pins.append(block(cx - 8.67, cx - 8.03, py - 0.32, py + 0.32, zt, zt + 2.6).val())
        refs[f"sonar-aft-lead-{i+1}"] = _round_lead(
            [
                (cx - 8.35, py, zt + 14.0),
                (cx - 8.35, py, zt + 15.2),
                (cx - 2.0, py, zt + 15.2),
                (cx + 6.0, py - 4.0, zt + 13.5),
            ],
            0.40,
            0.9,
        )
    refs["sonar-aft-header"] = cq.Workplane().newObject([cq.Compound.makeCompound(pins)])
    for sy, label in ((-1, "right"), (1, "left")):
        refs[f"sonar-aft-can-{label}"] = (
            cq.Workplane("XY", origin=(cx, cy + sy * 13.0, zb))
            .circle(8.0)
            .extrude(-12.0)
        )
    return refs


def _aft_echo_foot(open_by=0.0):
    """Snap-in Echo level-shifter foot shifted to the aft bay (same geometry as echo-foot)."""
    return _echo_foot(0.0, open_by=open_by).translate((AFT_ECHO_X - 132.0, AFT_ECHO_Y, 0.0))


def _aft_echo_refs():
    return {
        f"aft-{name}": wp.translate((AFT_ECHO_X - 132.0, AFT_ECHO_Y, 0.0))
        for name, wp in _echo_refs(0.0).items()
    }


def _left_forward_sonar_parts():
    """Mirrored left-forward HC-SR04 hangers & keys for dual-forward option (Split E)."""
    out = {}
    for y, side in zip(U3_BRACKETS, ("inboard", "outboard")):
        hanger = _sonar_hanger(y).mirror("XZ")
        key = _sonar_key(y).mirror("XZ")
        out[f"sonar-left-hanger-{side}"] = (hanger, print_face(hanger, (1, 0, 0), 90))
        out[f"sonar-left-lower-key-{side}"] = (key, print_face(key, None, 0))
    return out


def _left_forward_sonar_refs():
    face_x, y_right, z = U3_CENTER
    y = -y_right  # +24.0 CAD Y (deck left -24.0)
    pcb_x = face_x - 12.0
    refs = {
        "sonar-left-pcb": block(pcb_x - 1.6, pcb_x, y - 22.5, y + 22.5, z - 10, z + 10),
        "sonar-left-crystal": block(pcb_x, pcb_x + 3, y - 4.4, y + 4.4, z + 6.1, z + 9.5),
        "sonar-left-rear-plug": block(161.8, 167.8, y - 5.2, y + 5.2, -25.3, -22.4),
    }
    pins = []
    for i in range(4):
        py = y + (i - 1.5) * 2.54
        pins.append(block(167.8, 170.4, py - 0.32, py + 0.32, -24.17, -23.53).val())
        refs[f"sonar-left-lead-{i+1}"] = _round_lead(
            [(161.8, py, -23.85), (157.7, py, -23.85), (153.1, py + 0.9, -25.3),
             (150.0, py + 2.0, -25.3)],
            0.40,
            1.5,
        )
    refs["sonar-left-header"] = cq.Workplane().newObject([cq.Compound.makeCompound(pins)])
    for cy, label in ((y - 13, "inboard"), (y + 13, "outboard")):
        refs[f"sonar-left-can-{label}"] = cq.Workplane("YZ", origin=(pcb_x, cy, z)).circle(8).extrude(12)
    return refs


@lru_cache(maxsize=2)
def aft_parts():
    """Return optional aft downward sonar + aft Echo foot as (installed, printable)."""
    cradle = _aft_sonar_cradle()
    echo = _aft_echo_foot()
    return {
        "sonar-aft-down-cradle": (cradle, print_face(cradle, (1, 0, 0), 180)),
        "echo-foot-aft": (echo, print_face(echo, (1, 0, 0), 180)),
    }


@lru_cache(maxsize=1)
def aft_refs():
    return {**_aft_sonar_refs(), **_aft_echo_refs()}


@lru_cache(maxsize=1)
def left_forward_parts():
    return _left_forward_sonar_parts()


@lru_cache(maxsize=1)
def left_forward_refs():
    return _left_forward_sonar_refs()


def check_dual_sonar(mode, base_parts, base_refs):
    """Verify zero solid collisions, floor/guard margins, retention, and service drop."""
    from frame import clashes, frame, solid

    static = frame()
    base_mounted = {n: solid(p[0]) for n, p in base_parts.items()}
    base_hw = {n: solid(w) for n, w in base_refs.items()}
    base_all = {**base_mounted, **base_hw, **static}

    extra_mounted = {n: solid(p[0]) for n, p in aft_parts().items()}
    extra_hw = {n: solid(w) for n, w in aft_refs().items()}
    hits = (
        clashes(extra_mounted, extra_mounted, identical=True)
        + clashes(extra_mounted, extra_hw)
        + clashes(extra_mounted, base_all)
        + clashes(extra_hw, base_all)
    )
    if hits:
        raise ValueError(f"{mode} aft dual-sonar interference (mm³): {hits}")

    # Verify glue pads stay inside the flat aft deck bay (X in [-150,-52], |Y| <= 50.5).
    for name in ("sonar-aft-down-cradle", "echo-foot-aft"):
        pad = extra_mounted[name].intersect(block(-152, -50, -54, 54, -0.001, 0.001).val())
        bb = pad.BoundingBox()
        if bb.xmin < -150 or bb.xmax > -52 or max(abs(bb.ymin), abs(bb.ymax)) > 50.5:
            raise ValueError(f"{mode} aft dual-sonar glue pad outside aft bay: {name} {bb}")

    # Verify positive snap retention overlap on PCB and Echo shifter.
    pcb = extra_hw["sonar-aft-pcb"]
    retention = {
        "sonar-aft-catches": pcb.translate(cq.Vector(0, 0, -0.5))
        .intersect(extra_mounted["sonar-aft-down-cradle"])
        .Volume(),
        "echo-aft-lips": extra_hw["aft-echo-pcb"]
        .translate(cq.Vector(0, 0, -0.5))
        .intersect(extra_mounted["echo-foot-aft"])
        .Volume(),
    }
    if min(retention.values()) <= 0.001:
        raise ValueError(f"{mode} aft dual-sonar snap retention failed: {retention}")

    # Verify screwless service drop (flex catches out, drop 12 mm straight down).
    sonar_body = {
        n: s for n, s in extra_hw.items()
        if n.startswith("sonar-aft-") and n != "sonar-aft-rear-plug" and not n.startswith("sonar-aft-lead-")
    }
    obstacles = {
        **base_all,
        "sonar-aft-down-cradle": solid(_aft_sonar_cradle(released=True)),
        "echo-foot-aft": extra_mounted["echo-foot-aft"],
    }
    drop = _assert_sweep("sonar-aft-drop", sonar_body, obstacles, (0, 0, 0), (0, 0, -12))

    # Floor & R53 guard margins.
    cylinder = cq.Solid.makeCylinder(53, 300, cq.Vector(0, 0, -100))
    all_aft = {**extra_mounted, **extra_hw}
    floor_gap = min(s.BoundingBox().zmin for s in all_aft.values()) - FLOOR
    guard_gap = min(s.distance(cylinder) for s in all_aft.values())
    if floor_gap < 12.0 or guard_gap < 2.5:
        raise ValueError(f"{mode} aft dual-sonar clearance failed: floor={floor_gap}, R53={guard_gap}")

    report = {
        "aft_downward": {
            "can_face_z_mm": AFT_SONAR_CAN_BOT_Z,
            "pcb_standoff_mm": -AFT_SONAR_PCB_TOP_Z,
            "floor_gap_mm": round(floor_gap, 3),
            "r53_margin_mm": round(guard_gap, 3),
            "petg_mass_g": round(sum(s.Volume() for s in extra_mounted.values()) * 0.00127, 3),
            "retention_overlap_mm3": {k: round(v, 4) for k, v in retention.items()},
            "service_drop": drop,
        }
    }

    # On Split E, also verify optional mirrored left-forward HC-SR04 (U3-left).
    if mode == "E":
        lf_mounted = {n: solid(p[0]) for n, p in left_forward_parts().items()}
        lf_hw = {n: solid(w) for n, w in left_forward_refs().items()}
        lf_hits = (
            clashes(lf_mounted, lf_mounted, identical=True)
            + clashes(lf_mounted, lf_hw)
            + clashes(lf_mounted, base_all)
            + clashes(lf_hw, base_all)
        )
        lf_floor = min(s.BoundingBox().zmin for s in {**lf_mounted, **lf_hw}.values()) - FLOOR
        lf_guard = min(s.distance(cylinder) for s in {**lf_mounted, **lf_hw}.values())
        report["left_forward_E"] = {
            "interferences_mm3": lf_hits,
            "floor_gap_mm": round(lf_floor, 3),
            "r53_margin_mm": round(lf_guard, 3),
            "petg_mass_g": round(sum(s.Volume() for s in lf_mounted.values()) * 0.00127, 3),
        }
        if lf_hits:
            raise ValueError(f"Split E left-forward dual-sonar interference: {lf_hits}")
    return report


def pack_plate(path, meshes, max_x=175.0, max_y=175.0, gap=5.0):
    """Pack watertight meshes into a 3MF plate, preferring 175x175 (fits Prusa MINI+)."""
    import zipfile
    from xml.etree import ElementTree as ET
    import numpy as np
    import trimesh
    from printing import RELS, TYPES

    def _try_pack(lim_x, lim_y):
        x, y, row = gap, gap, 0.0
        placed = []
        ordered = sorted(meshes.items(), key=lambda item: (-item[1].extents[1], -item[1].extents[0]))
        for name, mesh in ordered:
            w, d = float(mesh.extents[0]), float(mesh.extents[1])
            if x + w > lim_x:
                x, y, row = gap, y + row + gap, 0.0
            if x + w > lim_x or y + d > lim_y:
                return None
            placed.append((name, mesh, x, y))
            x += w + gap
            row = max(row, d)
        max_bx = max(px + float(m.extents[0]) for _, m, px, _ in placed)
        max_by = max(py + float(m.extents[1]) for _, m, _, py in placed)
        return placed, (round(max_bx, 2), round(max_by, 2))

    result = _try_pack(max_x, max_y)
    if result is None:
        result = _try_pack(210.0, 215.0)
    if result is None:
        raise ValueError(f"Could not pack {len(meshes)} meshes onto 210x215 mm plate")
    placed, footprint = result

    doc = ET.Element("model", unit="millimeter", xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02")
    resources = ET.SubElement(doc, "resources")
    build = ET.SubElement(doc, "build")
    for i, (name, mesh, px, py) in enumerate(placed, 1):
        obj = ET.SubElement(resources, "object", id=str(i), type="model", name=name)
        geom = ET.SubElement(obj, "mesh")
        vs, ts = ET.SubElement(geom, "vertices"), ET.SubElement(geom, "triangles")
        for a, b, c in mesh.vertices:
            ET.SubElement(vs, "vertex", x=f"{a:.8f}", y=f"{b:.8f}", z=f"{c:.8f}")
        for a, b, c in mesh.faces:
            ET.SubElement(ts, "triangle", v1=str(a), v2=str(b), v3=str(c))
        dx, dy = px - mesh.bounds[0, 0], py - mesh.bounds[0, 1]
        ET.SubElement(build, "item", objectid=str(i), transform=f"1 0 0 0 1 0 0 0 1 {dx:.8f} {dy:.8f} 0")

    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", TYPES)
        z.writestr("_rels/.rels", RELS)
        z.writestr("3D/3dmodel.model", ET.tostring(doc, encoding="utf-8", xml_declaration=True))

    decoded = trimesh.load_scene(path).dump()
    if len(decoded) != len(meshes) or not all(m.is_volume for m in decoded):
        raise ValueError(f"3MF round-trip failed for {path}")
    for i, a in enumerate(decoded):
        for b in decoded[:i]:
            if np.all(np.minimum(a.bounds[1, :2], b.bounds[1, :2]) - np.maximum(a.bounds[0, :2], b.bounds[0, :2]) > 0):
                raise ValueError(f"3MF plate overlap in {path}")
    return footprint


def build_dual_sonar_plates(out_dir):
    """Verify, export, and pack screwless dual-sonar STLs and 3MF build plates."""
    import hashlib
    import json
    from pathlib import Path
    import trimesh
    import frame as frm
    import printing
    import splitdeck

    out = Path(out_dir)
    checks = {}
    for mode in ("D", "E"):
        parts, refs = splitdeck.layout(mode, 0)
        checks[mode] = check_dual_sonar(mode, parts, refs)

    new_parts = {**aft_parts(), **left_forward_parts()}
    new_meshes = {}
    new_volumes = {}
    for name, (installed, printable) in new_parts.items():
        v_inst = frm.solid(installed).Volume() / 1000.0
        v_prt = frm.solid(printable).Volume() / 1000.0
        if abs(v_inst - v_prt) > 0.001:
            raise ValueError(f"{name} volume mismatch between installed and print poses")
        stl = out / f"{name}.stl"
        m = printing.validate_mesh(stl, printable)
        new_meshes[name] = m
        new_volumes[name] = round(v_inst, 4)

    # Load existing verified Split-Deck part lists & STLs (zero edits to base STLs).
    base_checks = json.loads((out / "cad-checks.json").read_text())
    default_names = list(base_checks["plate_parts"]["splitdeck-print-set"])
    alt_names = list(base_checks["plate_parts"]["splitdeck-alternates"])
    base_meshes = {n: trimesh.load_mesh(out / f"{n}.stl") for n in default_names + alt_names}

    all_meshes = {**base_meshes, **new_meshes}
    dual_default = default_names + ["sonar-aft-down-cradle", "echo-foot-aft"]
    dual_alts = alt_names + [
        "sonar-left-hanger-inboard",
        "sonar-left-hanger-outboard",
        "sonar-left-lower-key-inboard",
        "sonar-left-lower-key-outboard",
    ]

    p_main = out / "splitdeck-dual-sonar-print-set.3mf"
    p_alt = out / "splitdeck-dual-sonar-alternates.3mf"
    fp_main = pack_plate(p_main, {n: all_meshes[n] for n in dual_default})
    fp_alt = pack_plate(p_alt, {n: all_meshes[n] for n in dual_alts})

    total_main_petg = sum(all_meshes[n].volume for n in dual_default) * 0.00127
    total_alt_petg = sum(all_meshes[n].volume for n in dual_alts) * 0.00127

    summary = {
        "screwless_verified": True,
        "screw_count": 0,
        "dual_sonar_checks": checks,
        "new_parts_cm3": new_volumes,
        "plates": {
            "splitdeck-dual-sonar-print-set.3mf": {
                "part_count": len(dual_default),
                "parts": dual_default,
                "footprint_mm": list(fp_main),
                "petg_mass_g": round(total_main_petg, 2),
                "sha256": hashlib.sha256(p_main.read_bytes()).hexdigest(),
            },
            "splitdeck-dual-sonar-alternates.3mf": {
                "part_count": len(dual_alts),
                "parts": dual_alts,
                "footprint_mm": list(fp_alt),
                "petg_mass_g": round(total_alt_petg, 2),
                "sha256": hashlib.sha256(p_alt.read_bytes()).hexdigest(),
            },
        },
    }
    (out / "dual-sonar-checks.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


if __name__ == "__main__":
    import json
    from pathlib import Path
    rep = build_dual_sonar_plates(Path(__file__).resolve().parent)
    print(json.dumps(rep, indent=2))
