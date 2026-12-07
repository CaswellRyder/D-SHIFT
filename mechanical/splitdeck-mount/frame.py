"""Photogrammetric airframe proxies and geometry queries, in millimetres."""
from functools import lru_cache
from pathlib import Path
import json
import cadquery as cq

ROOT = Path(__file__).resolve().parent
AIRFRAME = json.loads((ROOT / "airframe.json").read_text())


@lru_cache(maxsize=1)
def frame():
    result = {}
    for item in AIRFRAME["boxes"]:
        x, y, z = item["pmin"]
        X, Y, Z = item["pmax"]
        result[item["name"]] = cq.Solid.makeBox(X-x, Y-y, Z-z, cq.Vector(x,-Y,z))
    for ring in AIRFRAME["rings"]:
        direction = cq.Vector(*{"X": (1,0,0), "Y": (0,1,0), "Z": (0,0,1)}[ring["axis"]])
        x,y,z = ring["center"]
        half = ring["half_len"]
        start = cq.Vector(x,-y,z) - direction * half
        outer = cq.Solid.makeCylinder(ring["r_out"], 2*half, start, direction)
        inner = cq.Solid.makeCylinder(ring["r_in"], 2*half, start, direction)
        result[ring["name"]] = outer.cut(inner)
    return result


def solid(wp):
    if isinstance(wp, cq.Shape):
        return wp
    shapes = wp.solids().vals()
    if not shapes:
        raise ValueError("Expected a solid")
    return shapes[0] if len(shapes)==1 else cq.Compound.makeCompound(shapes)


def bboxes_overlap(a,b):
    return all(min(getattr(a,k+"max"),getattr(b,k+"max")) -
               max(getattr(a,k+"min"),getattr(b,k+"min")) > 1e-6 for k in "xyz")


def clashes(left, right, identical=False):
    bad = []
    lhs = [(n,s,s.BoundingBox()) for n,s in left.items()]
    rhs = lhs if identical else [(n,s,s.BoundingBox()) for n,s in right.items()]
    for i,(a,s,bb) in enumerate(lhs):
        for b,t,tb in rhs[i+1:] if identical else rhs:
            if bboxes_overlap(bb,tb):
                common = s.intersect(t).Volume()
                if common > 1e-4:
                    bad.append((a,b,round(common,5)))
    return bad
