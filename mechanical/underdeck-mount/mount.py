"""Generate the five-component underdeck kit (CadQuery 2.8.0, millimetres).

Assembly coordinates are right handed: (x,y,z) = (forward, -right, up).
The flat front bond edge is x=0, and the glue face is z=0.
"""
import argparse
from functools import lru_cache
from itertools import combinations, product
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

import boards
import camera
import imu
import sonar

ROOT = Path(__file__).resolve().parent
FLOOR = -44.45
GUARD_CENTER = (-170.0, 0.0)
GUARD_RADIUS = 50.0
PETG = 1.27
PLA = 1.24
DEFAULT = (0, "gy521", "shifter")
GUIDES = ((-32.0, 2.0), (-73.0, 49.0), (-79.0, 30.0))
GROUP_COLORS = {"boards": (0.13, 0.40, 0.46), "camera": (0.87, 0.47, 0.15),
                "imu": (0.33, 0.40, 0.62), "sonar": (0.23, 0.51, 0.42),
                "cables": (0.44, 0.45, 0.45)}


def wire_guides():
    # Open PETG jaws on a broad glue land. The 45-degree inner lips grow
    # inward from the sidewalls and retain the insulated jacket.
    profile = [(-4, 0), (4, 0), (4, 5.6), (3.3, 6.3), (1.45, 6.3),
               (1.45, 5.8), (2.6, 4.65), (2.6, 1.5), (-2.6, 1.5),
               (-2.6, 4.65), (-1.45, 5.8), (-1.45, 6.3), (-3.3, 6.3), (-4, 5.6)]
    part = cq.Workplane("YZ", origin=(-4,0,0)).polyline(profile).close().extrude(8)
    return {f"cable-guide-{i}": (part.rotate((0,0,0),(1,0,0),180).translate((x,-y,0)), part)
            for i, (x,y) in enumerate(GUIDES,1)}


@lru_cache(maxsize=None)
def group(name, option=None):
    if name == "cables":
        return wire_guides(), {}
    module = {"boards": boards, "camera": camera, "imu": imu, "sonar": sonar}[name]
    args = () if option is None else (option,)
    return module.parts(*args), module.refs(*args)


def layout(angle=0, adapter="gy521", echo="shifter"):
    parts, refs, families = {}, {}, {}
    for family, option in (("boards", None), ("camera", angle), ("imu", adapter),
                           ("sonar", echo), ("cables", None)):
        hardware, components = group(family, option)
        if set(parts) & set(hardware) or set(refs) & set(components):
            raise ValueError(f"Duplicate names in {family}")
        parts.update(hardware)
        refs.update(components)
        families.update(dict.fromkeys([*hardware, *components], family))
    return parts, refs, families


def guard(inner, outer, depth=20):
    ring = cq.Workplane("XY").circle(outer)
    if inner:
        ring = ring.circle(inner)
    return ring.extrude(-depth).translate((*GUARD_CENTER,0))


def volume(obj):
    return sum(s.Volume() for s in obj.solids().vals())


@lru_cache(maxsize=None)
def one_shape(obj):
    return cq.Compound.makeCompound(obj.solids().vals())


def color(name, family, printed):
    if printed:
        return GROUP_COLORS[family]
    k = name.lower()
    if any(word in k for word in ("flex","ribbon","ffc")):
        return (0.84, 0.48, 0.15)
    if any(word in k for word in ("pcb","board","breakout")):
        return (0.13, 0.36, 0.24)
    if any(word in k for word in ("can-", "transducer", "crystal","shell","shield","socket","receptacle")):
        return (0.67, 0.69, 0.68)
    return (0.22, 0.24, 0.26)


def build_step(path, parts, refs, families):
    model = cq.Assembly(name="Underdeck instrument kit")
    objects = [(n, pair[0], True) for n, pair in parts.items()]
    objects.extend((n, obj, False) for n, obj in refs.items())
    solids, expected_volume = 0, 0
    for n, obj, printed in objects:
        opacity = 0.20 if n.endswith("-envelope") else 1.
        model.add(one_shape(obj), name=n, color=cq.Color(*color(n, families[n], printed), opacity))
        solids += len(obj.solids().vals())
        expected_volume += volume(obj)
    for n, obj, rgb in (("Lift guard reference OD100",guard(46.96,50),(0.60,0.65,0.66,0.40)),
                        ("Radial clearance OD106",guard(50,53,34),(0.85,0.52,0.30,0.16))):
        model.add(obj, name=n, color=cq.Color(*rgb))
        solids += 1
        expected_volume += volume(obj)
    model.export(str(path))
    decoded = cq.importers.importStep(str(path))
    if len(decoded.solids().vals()) != solids or not np.isclose(volume(decoded), expected_volume, rtol=2e-6):
        raise ValueError("STEP round-trip changed solids or volume")
    return solids


def box_overlap(a, b):
    return all(min(getattr(a, k+"max"), getattr(b, k+"max"))
               - max(getattr(a, k+"min"), getattr(b,k+"min")) > 1e-5 for k in "xyz")


@lru_cache(maxsize=None)
def overlap_volume(a,b):
    return a.intersect(b).Volume()


def intersections(objects, refs):
    shapes = {n: one_shape(wp) for n, wp in {**objects, **refs}.items()}
    bounds = {n: s.BoundingBox() for n,s in shapes.items()}
    failures = []
    for n, m in combinations(shapes,2):
        if (n in objects or m in objects) and box_overlap(bounds[n],bounds[m]):
            overlap = overlap_volume(shapes[n],shapes[m])
            if overlap > 1e-4:
                failures.append((n,m,round(overlap,4)))
    return failures


def validate_mesh(path, wp):
    solids = wp.solids().vals()
    if len(solids)!=1 or not solids[0].isValid() or solids[0].Volume() <= 0:
        raise ValueError(f"Invalid printable solid: {path.stem}")
    cq.exporters.export(wp,str(path),tolerance=.018,angularTolerance=.10)
    m = trimesh.load_mesh(path)
    # Round sub-micron noise from 90-degree print rotations before delivery.
    # Some slicers compare nominally coplanar STL vertices bit-for-bit.
    m.vertices = np.round(m.vertices, decimals=5)
    m.merge_vertices()
    # Conical hole closures can tessellate to a zero-area pole triangle.
    # Discard only repeated-index facets; never fill or bridge an open edge.
    a,b,c=m.faces.T
    m.update_faces((a!=b) & (a!=c) & (b!=c))
    m.remove_unreferenced_vertices()
    m.export(path)
    m = trimesh.load_mesh(path)
    counts = np.bincount(m.edges_unique_inverse)
    if not (m.is_volume and m.is_winding_consistent and len(m.split(only_watertight=False))==1
            and np.all(counts==2) and m.unique_faces().all() and m.nondegenerate_faces().all()
            and abs(m.bounds[0,2])<=.02 and np.isclose(m.volume, solids[0].Volume(), rtol=.003)):
        raise ValueError(f"STL topology, volume or bed contact: {path.name}")
    return m


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT)
    parser.add_argument("--assembly-step",type=Path,help="Export one installed option combination to a STEP file")
    parser.add_argument("--angle",type=int,choices=camera.ANGLE_STOPS,default=DEFAULT[0])
    parser.add_argument("--imu",choices=imu.VARIANTS,default=DEFAULT[1])
    parser.add_argument("--echo",choices=sonar.MODES,default=DEFAULT[2])
    args=parser.parse_args()
    if args.assembly_step:
        from kit_export import before_prints,check_cones
        parts,refs,families=layout(args.angle,args.imu,args.echo)
        before_prints(parts,refs)
        check_cones(parts,refs,args.angle,families)
        args.assembly_step.parent.mkdir(parents=True,exist_ok=True)
        build_step(args.assembly_step,parts,refs,families)
        return
    if (args.angle,args.imu,args.echo)!=DEFAULT:
        parser.error("Choose --assembly-step PATH for a custom configuration")
    out=args.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    from kit_export import export_kit
    export_kit(out)


if __name__ == "__main__":
    main()
