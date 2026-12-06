"""Nominal module service sweeps and printable-toolpath checks."""
import math
from functools import lru_cache
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np
from shapely.ops import unary_union

from mount import (FLOOR, GUARD_CENTER, boards, box_overlap, imu as imu_model, one_shape,
                   overlap_volume, sonar as sonar_model)


def module_name(n):
    return n.split("-")[0]


def parked_usb_clearance(parts):
    """Check the full overmold against the nominal deck and installed latches."""
    gauge=one_shape(boards.service_envelopes()["xiao-usbc-12mm-corridor"])
    b=gauge.BoundingBox()
    if not np.allclose([b.xlen,b.ylen,b.zlen],[16,25,12],atol=1e-5):
        raise ValueError("Unexpected USB-C gauge dimensions")
    deck=cq.Solid.makeBox(120,114.3,5,cq.Vector(-120,-57.15,0))
    overlap=gauge.intersect(deck).Volume()
    gap=gauge.distance(deck)
    if overlap>1e-6 or gap<.25-1e-6:
        raise ValueError(f"Seated USB-C gauge clearance {gap:.3f} mm, overlap {overlap:.4f} mm³")
    swept=cq.Solid.makeBox(b.xlen,b.ylen+8,b.zlen,cq.Vector(b.xmin,b.ymin-8,b.zmin))
    for name,(mounted,_) in parts.items():
        solid=one_shape(mounted)
        if box_overlap(swept.BoundingBox(),solid.BoundingBox()) and swept.intersect(solid).Volume()>1e-5:
            raise ValueError(f"USB-C gauge catches {name}")
    return dict(gauge_mm=[16,25,12],deck_clearance_mm=round(gap,5),deck_overlap_mm3=overlap,
                outward_withdrawal_checked_mm=8)


def service_sweeps(parts, refs):
    """Sample motions at <=1 mm. Own released catches are checked in module design."""
    all_parts={**{n:p[0] for n,p in parts.items()}, **refs}
    stationary={n:one_shape(wp) for n,wp in all_parts.items()}
    gauges=boards.service_envelopes()
    service_only={n:wp for n,wp in gauges.items() if n.startswith("pi-")}
    service_only.update({"pi-slide-latch":boards.pi_latch(True),
                         "xiao-aft-clip":boards.xiao_clip(False,True),
                         "xiao-usb-clip":boards.xiao_clip(True,True)})
    imu_socket=parts["imu-base"][0]
    for y in (-13.6,13.6):
        release=imu_model._installed(imu_model._box(6.9,y,4.64,3.01,1.7,1.7))
        imu_socket=imu_socket.cut(release)
    service_only["imu-base"]=imu_socket
    stationary.update({n:one_shape(wp) for n,wp in service_only.items()})
    bounds={n:s.BoundingBox() for n,s in stationary.items()}
    report={}
    def test(name,moving,start,end,own_fixed=(),fixed_offset=None):
        if not moving: raise ValueError(f"Empty service group {name}")
        count=math.ceil(math.dist(start,end))
        moving_groups={module_name(m) for m in moving}
        used=[n for n in all_parts if module_name(n) not in moving_groups]
        used.extend(own_fixed)
        lowest=0.
        for n in moving:
            bb=bounds[n]
            low=np.array([bb.xmin,bb.ymin,bb.zmin]);high=np.array([bb.xmax,bb.ymax,bb.zmax])
            sweep_low=low+np.minimum(start,end);sweep_high=high+np.maximum(start,end)
            lowest=min(lowest,sweep_low[2])
            center=np.array(GUARD_CENTER)
            closest=np.maximum(sweep_low[:2],np.minimum(center,sweep_high[:2]))
            if np.linalg.norm(center-closest)<=53:
                raise ValueError(f"Swept bounding box of {n} reaches guard in {name}")
            for o in used:
                obstacle=stationary[o]
                if fixed_offset and o in own_fixed:
                    obstacle=obstacle.translate(cq.Vector(*fixed_offset))
                    ob=obstacle.BoundingBox()
                else:
                    ob=bounds[o]
                olow=np.array([ob.xmin,ob.ymin,ob.zmin]);ohigh=np.array([ob.xmax,ob.ymax,ob.zmax])
                if np.any(np.minimum(sweep_high,ohigh)-np.maximum(sweep_low,olow)<1e-5): continue
                for d in np.linspace(start,end,count+1):
                    if np.any(np.minimum(high+d,ohigh)-np.maximum(low+d,olow)<1e-5): continue
                    shifted=stationary[n].translate(cq.Vector(*d))
                    if shifted.intersect(obstacle).Volume()>1e-4:
                        raise ValueError(f"Service collision in {name}: {n} and {o}, offset {d.tolist()}")
        report[name]=dict(from_mm=start,to_mm=end,positions=count+1,
                          min_floor_gap_mm=round(lowest-FLOOR,3))
    origin=(0,0,0)
    pi=[n for n in all_parts if n.startswith("pi-") and n!="pi-glue-base"]
    xiao=[n for n in refs if n.startswith("xiao-") and n!="xiao-usbc-plug"]
    camera=[n for n in all_parts if (n.startswith("camera-wedge-") and n!="camera-wedge-latch")
            or n in ("camera-head-saddle","camera-rigid-head","camera-lens","camera-flex-neck")]
    imu=[n for n in all_parts if n.startswith("imu-") and n!="imu-base" and "harness" not in n]
    sonar=[n for n in refs if n.startswith("sonar-") and "harness" not in n]
    pi_prints=[n for n in parts if n.startswith("pi-")]
    xiao_prints=[n for n in parts if n.startswith("xiao-")]
    sonar_prints=[n for n in parts if n.startswith("sonar-") and "retainer" not in n]
    test("Pi release slide",pi,origin,(-5,0,0),["pi-glue-base"])
    test("Pi cassette drop",pi,(-5,0,0),(-5,0,-3.5),["pi-glue-base"])
    test("Pi microSD withdrawal",["pi-microsd"],origin,(-21,0,0),pi_prints)
    for name in ("pi-flight-power-plug","pi-mini-hdmi-overmold","pi-usb-data-overmold"):
        test(name+" withdrawal",[name],origin,(0,8,0),pi_prints)
    test("Pi GPIO plug pull",[n for n in refs if n.startswith("pi-gpio-") and n.endswith("-envelope")],
         origin,(0,0,-6),pi_prints)
    test("XIAO release",xiao,origin,(0,0,-4),xiao_prints)
    test("XIAO USB-C unplug",["xiao-usbc-plug"],origin,(0,-8,0),xiao_prints)
    test("Camera lateral re-index",camera,origin,(0,20,0),
         ["camera-glue-foot","camera-boom-left","camera-boom-right","camera-receiver"])
    test("IMU drop",imu,origin,(0,0,-4),["imu-base"])
    test("Sonar drop",sonar,origin,(0,0,-4),sonar_prints)
    test("Sonar forward withdrawal",sonar,(0,0,-4),(18,0,-4),sonar_prints)
    if "imu-plug-aft" in refs:
        test("QT removal staging",imu,(0,0,-4),(5,0,-4),["imu-base"])
    for n in refs:
        if n.startswith("imu-plug"):
            if n.endswith("aft"):
                adapter_name=next(k for k in parts if k.startswith("imu-adapter-"))
                test(n+" withdrawal",[n],(5,0,-4),(0,0,-4),[adapter_name],(5,0,-4))
            else:
                move=(0,0,-6) if n=="imu-plug" else (5,0,0)
                test(n+" withdrawal",[n],origin,move,[k for k in parts if k.startswith("imu-")])
    return report


@lru_cache(maxsize=None)
def cable_pose(kind,variant,drop,forward):
    cable = (imu_model.service_route(variant,drop) if kind=="imu" else
             sonar_model.service_route(variant,drop,forward))
    return one_shape(cable)


def harness_sweeps(parts,refs,adapter,echo):
    objects={**{n:p[0] for n,p in parts.items()},**refs}
    shapes={n:one_shape(p) for n,p in objects.items()}
    bounds={n:s.BoundingBox() for n,s in shapes.items()}
    results={}
    for kind,variant in (("imu",adapter),("sonar",echo)):
        poses=[(d,0) for d in range(5)]
        if kind=="sonar": poses.extend((4,x) for x in range(1,19))
        floor_gap=1000.
        for drop,forward in poses:
            cable=cable_pose(kind,variant,drop,forward)
            bb=cable.BoundingBox()
            floor_gap=min(floor_gap,bb.zmin-FLOOR)
            for n,other in shapes.items():
                # The connector end terminates on its own board. Its released
                # hardware translates with the sensor and is checked separately.
                if n in refs and n.startswith(kind+"-"): continue
                if kind=="imu" and n.startswith("imu-adapter-") and drop:
                    other=other.translate(cq.Vector(0,0,-drop))
                if kind=="sonar" and drop and n.startswith("sonar-retainer-"): continue
                bound=other.BoundingBox() if kind=="imu" and n.startswith("imu-adapter-") else bounds[n]
                if box_overlap(bb,bound) and overlap_volume(cable,other)>1e-4:
                    raise ValueError(f"{kind} harness at drop {drop}, forward {forward} hits {n}")
        results[kind+" constant-length cable"]=dict(positions=len(poses),min_floor_gap_mm=round(floor_gap,3))
    return results


def check_layers(meshes):
    """Look for new floating islands at 0.20 mm layers, allowing one layer of lateral growth."""
    for name,mesh in meshes.items():
        heights=np.arange(.10003,mesh.bounds[1,2],.2)
        sections=mesh.section_multiplane([0,0,0],[0,0,1],heights)
        prior=None
        for height,section in zip(heights,sections):
            if section is None: continue
            layer=unary_union(section.polygons_full).buffer(0)
            regions=layer.geoms if layer.geom_type=="MultiPolygon" else [layer]
            if prior is not None:
                backing=prior.buffer(.20)
                for region in regions:
                    if region.area>.12 and not region.intersects(backing):
                        raise ValueError(f"Unbacked island on {name} at {height:.2f} mm, area {region.area:.3f}")
            prior=layer
    return dict(layer_height_mm=.20,min_island_area_mm2=.12,lateral_allowance_mm=.20,
                checked_parts=len(meshes),floating_islands=0)


def slice_plates(binary, default_plate, alternates):
    from kit_export import plate
    from toolpath_checks import LIMIT_MM, audit_spans
    summary={}
    with TemporaryDirectory() as folder:
        folder=Path(folder)
        alt=folder/"alternate.3mf"
        plate(alt,alternates)
        for label,src in (("default",default_plate),("alternates",alt)):
            gcode=folder/(label+".gcode")
            proc=subprocess.run([str(binary),"--export-gcode","--layer-height","0.2","--first-layer-height","0.2",
                "--nozzle-diameter","0.4","--perimeters","3","--fill-density","20%","--no-support-material",
                "--bed-shape","0x0,220x0,220x220,0x220","--output",str(gcode),str(src)],
                capture_output=True,text=True,timeout=240)
            if proc.returncode or not gcode.is_file():
                raise ValueError(f"Slicing failed: {proc.stderr[-1800:]} {proc.stdout[-1000:]}")
            data=gcode.read_text()
            version=re.search(r"PrusaSlicer ([\d.]+)",data)
            layers=data.count(";LAYER_CHANGE")
            if layers<1 or not version or ";TYPE:Support material" in data or ";TYPE:External perimeter" not in data:
                raise ValueError(f"Unexpected {label} toolpath content")
            log=proc.stdout+"\n"+proc.stderr
            if "loose extrusions" in log.lower():
                raise ValueError(log[log.lower().index("loose extrusions"):][:400])
            spans=audit_spans(src,data)
            failures={name:item for name,item in spans.items()
                      if item["max_unsupported_span_mm"]>LIMIT_MM or item["max_unsupported_move_mm"]>LIMIT_MM}
            if failures:
                raise ValueError(f"Unsupported perimeter exceeds {LIMIT_MM} mm: {failures}")
            # With one affected object PrusaSlicer prints its name before the
            # warning. On multi-object plates the warning precedes the names.
            adhesion=[]
            lines=log.splitlines()
            for index,line in enumerate(lines):
                if line.strip()=="Low bed adhesion":
                    for other in lines[max(0,index-1):index+2]:
                        adhesion.extend(n for n in other.split(", ") if n in spans)
            diagnostics=[line.partition("[error]")[2].strip() for line in lines if "[error]" in line]
            summary[label]=dict(version=version[1],layers=layers,support_paths=0,
                                loose_extrusion_warnings=0,limit_mm=LIMIT_MM,
                                max_unsupported_move_mm=max(s["max_unsupported_move_mm"] for s in spans.values()),
                                max_unsupported_span_mm=max(s["max_unsupported_span_mm"] for s in spans.values()),
                                low_bed_adhesion=sorted(set(adhesion)),slicer_diagnostics=diagnostics,
                                perimeters=spans)
    return summary
