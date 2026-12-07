"""Check depositing perimeters in the delivered 3MF plate coordinate system."""
from collections import defaultdict
import re

import numpy as np
import shapely
import trimesh
from shapely.ops import unary_union

LAYER_MM = 0.2
LATERAL_SUPPORT_MM = 0.2
LIMIT_MM = 3.0
PERIMETERS = {"Perimeter", "External perimeter", "Overhang perimeter"}
COORDINATES = re.compile(r"([XYE])(-?\d+(?:\.\d*)?)")


def perimeter_lines(data, roles=PERIMETERS):
    """Decode the linear, absolute-coordinate PrusaSlicer export used by this kit."""
    layers = defaultdict(list)
    x = y = e = z = 0.0
    role = ""
    for line in data.splitlines():
        if line.startswith(";Z:"):
            z = float(line[3:])
        elif line.startswith(";TYPE:"):
            role = line[6:]
        elif line.startswith(("G91", "M83", "G2 ", "G3 ")):
            raise ValueError("Unexpected relative or arc toolpath mode")
        elif line.startswith(("G1 ", "G0 ", "G92 ")):
            command = line.partition(";")[0]
            coords = {key: float(value) for key, value in COORDINATES.findall(command)}
            nx, ny, ne = coords.get("X", x), coords.get("Y", y), coords.get("E", e)
            depositing = not command.startswith("G92") and ne > e and (nx, ny) != (x, y)
            if depositing and role in roles and z > LAYER_MM + 0.001:
                layers[round(z, 3)].append(((x, y), (nx, ny)))
            x, y, e = nx, ny, ne
    if not layers:
        raise ValueError("No depositing perimeter moves found")
    return layers


def unsupported_width(segments, move_indices):
    """Greatest straight-line distance across a connected unsupported perimeter."""
    previous_index = -2
    chain = []
    maximum = 0.0
    span_ends = None
    for segment, index in zip(segments, move_indices):
        if segment.geom_type != "LineString" or segment.is_empty:
            continue
        start, end = np.asarray(segment.coords)[[0, -1]]
        if (index > previous_index + 1 or not chain
                or np.linalg.norm(start - chain[-1]) > 0.00001):
            chain = [start]
        distances = np.linalg.norm(np.asarray(chain) - end, axis=1)
        farthest = distances.argmax()
        if distances[farthest] > maximum:
            maximum = float(distances[farthest])
            span_ends = [chain[farthest].tolist(), end.tolist()]
        chain.append(end)
        previous_index = index
    return maximum, span_ends


def audit_spans(plate, data, roles=PERIMETERS):
    """Measure individual moves and spans across adjoining unsupported moves."""
    layers = {z: np.asarray(lines) for z, lines in perimeter_lines(data, roles).items()}
    scene = trimesh.load_scene(plate)
    part_results = {}
    for name in scene.graph.nodes_geometry:
        transform, key = scene.graph[name]
        mesh = scene.geometry[key].copy()
        mesh.apply_transform(transform)
        low, high = mesh.bounds[:, :2]
        zs = [z for z in layers if z <= mesh.bounds[1, 2] + LAYER_MM / 2 + 0.001]
        # G-code Z is the top of the layer. Section the center of the previous
        # layer and offset slightly to avoid sections coplanar with mesh faces.
        heights = np.asarray(zs) - 1.5 * LAYER_MM + 0.00003
        sections = mesh.section_multiplane([0, 0, 0], [0, 0, 1], heights)
        longest = widest = 0.0
        widest_span = worst_move = None
        move_count = 0
        for z, section in zip(zs, sections):
            lines = layers[z]
            # The packaged layout leaves 5 mm of space between part boxes.
            midpoints = lines.mean(axis=1)
            selected = lines[((midpoints >= low - 0.5) & (midpoints <= high + 0.5)).all(axis=1)]
            if not len(selected):
                continue
            move_count += len(selected)
            paths = shapely.linestrings(selected)
            backing = (unary_union(section.polygons_full).buffer(LATERAL_SUPPORT_MM)
                       if section is not None else shapely.Polygon())
            shapely.prepare(backing)
            exposed = np.flatnonzero(~shapely.covers(backing, paths))
            if not len(exposed):
                continue
            pieces = shapely.difference(paths[exposed], backing)
            segments, owners = shapely.get_parts(pieces, return_index=True)
            move_indices = exposed[owners]
            width, ends = unsupported_width(segments, move_indices)
            if width > widest:
                widest, widest_span = width, [z, ends]
            if len(segments):
                lengths = shapely.length(segments)
                index = lengths.argmax()
                if lengths[index] > longest:
                    longest = float(lengths[index])
                    worst_move = [z, selected[move_indices[index]].tolist()]
        if move_count == 0:
            raise ValueError(f"No aligned toolpaths for {name}")
        part_results[name] = dict(
            max_unsupported_move_mm=longest, worst_move=worst_move,
            max_unsupported_span_mm=widest, widest_span=widest_span,
            perimeter_moves=move_count,
        )
    assigned = sum(result["perimeter_moves"] for result in part_results.values())
    if assigned != sum(len(lines) for lines in layers.values()):
        raise ValueError("Some sliced perimeter moves do not align with unique 3MF objects")
    return part_results
