"""3MF plate export, assembly QA and packaging. See README for rerun commands."""
import json
import math
import os
import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET

import cadquery as cq
import numpy as np
import trimesh

from mount import (DEFAULT, FLOOR, PETG, PLA, ROOT, GUARD_CENTER, build_step, guard, imu,
                   box_overlap, intersections, layout, one_shape, overlap_volume, validate_mesh, volume)

TYPES = ('<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
         '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
         '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
         '</Types>')
RELS = ('<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Target="/3D/3dmodel.model" Id="rel0" '
        'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')


def plate(path, meshes):
    doc = ET.Element("model", unit="millimeter", xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02")
    resources = ET.SubElement(doc, "resources")
    build = ET.SubElement(doc, "build")
    x, y, row = 5., 5., 0.
    ordered = sorted(meshes.items(),key=lambda item: -item[1].extents[1])
    for i, (name, mesh) in enumerate(ordered,1):
        width, depth = mesh.extents[:2]
        if x + width > 210:
            x, y, row = 5., y+row+5., 0.
        if y+depth > 215:
            raise ValueError(f"Print plate exceeds 215 mm at {name}")
        obj = ET.SubElement(resources,"object",id=str(i),type="model",name=name)
        geom = ET.SubElement(obj,"mesh")
        vs, ts = ET.SubElement(geom,"vertices"), ET.SubElement(geom,"triangles")
        for a,b,c in mesh.vertices:
            ET.SubElement(vs,"vertex",x=f"{a:.8f}",y=f"{b:.8f}",z=f"{c:.8f}")
        for a,b,c in mesh.faces:
            ET.SubElement(ts,"triangle",v1=str(a),v2=str(b),v3=str(c))
        dx,dy = x-mesh.bounds[0,0],y-mesh.bounds[0,1]
        ET.SubElement(build,"item",objectid=str(i),transform=f"1 0 0 0 1 0 0 0 1 {dx:.8f} {dy:.8f} 0")
        x += width+5
        row=max(row,depth)
    with zipfile.ZipFile(path,"w",zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml",TYPES)
        z.writestr("_rels/.rels",RELS)
        z.writestr("3D/3dmodel.model",ET.tostring(doc,encoding="utf-8",xml_declaration=True))
    decoded = trimesh.load_scene(path).dump()
    if len(decoded)!=len(meshes) or not all(m.is_volume for m in decoded):
        raise ValueError("3MF round-trip failed")
    for i, a in enumerate(decoded):
        for b in decoded[:i]:
            if np.all(np.minimum(a.bounds[1,:2],b.bounds[1,:2])-np.maximum(a.bounds[0,:2],b.bounds[0,:2])>0):
                raise ValueError("3MF plate overlap")


def before_prints(parts, refs):
    mounted = {n:p[0] for n,p in parts.items()}
    contacts = intersections(mounted,refs)
    if contacts:
        raise ValueError(f"Interference in cubic mm: {contacts}")
    shapes = [one_shape(w) for w in {**mounted,**refs}.values()]
    bounds = [s.BoundingBox() for s in shapes]
    zmin=min(b.zmin for b in bounds)
    if zmin < -30.001 or max(b.zmax for b in bounds)>0.001:
        raise ValueError(f"Installed stack outside deck-to-floor budget: {zmin}")
    # Full-height solid disk tests the entire swept guard footprint, including its bore.
    cylinder = one_shape(guard(0,53,50))
    keepout_gap = min(s.distance(cylinder) for s in shapes)
    if keepout_gap < 0.001:
        raise ValueError("Intersection with OD106 guard keep-out")
    return zmin, keepout_gap


def check_cones(parts, refs, angle, families):
    # Finite nominal corridors to 180 mm. Own emitting faces are the origins.
    # The other instruments, their nominal leads and all print parts are obstacles.
    theta = math.radians(angle)
    lens = (24+4.5*math.cos(theta),24,-20.5-4.5*math.sin(theta))
    def cone(p, axis, radius, half_angle):
        return cq.Solid.makeCone(radius, radius+180*math.tan(math.radians(half_angle)),
                                 180,cq.Vector(*p),cq.Vector(*axis))
    checks = {"optical": cone(lens,(math.cos(theta),0,-math.sin(theta)),0,65)}
    for y in (-11,-37):
        checks[f"acoustic-{abs(y)}"] = cone((22,y,-15.5),(1,0,0),10,15)
    objects = {**{n:p[0] for n,p in parts.items()}, **refs}
    for key,region in checks.items():
        for name,wp in objects.items():
            # Each sensor illuminates space from its own optical/acoustic exit.
            own_ref = name=="camera-lens" if key=="optical" else name.startswith("sonar-can-")
            if own_ref:
                continue
            shape=one_shape(wp)
            if shape.BoundingBox().xmax < (lens[0]-2.0 if key=="optical" else 22-1e-5):
                continue
            if key=="optical" and shape.distance(region)<2.0-1e-4:
                raise ValueError(f"{name} encroaches optical margin at {angle} deg")
            if shape.intersect(region).Volume()>1e-4:
                raise ValueError(f"{name} occludes {key} at {angle} deg")


def cross_option_checks(presets):
    # An IMU alternative and a conditioner alternative can change wiring on
    # opposite ends of the bay. Check all combinations, including wire/plug
    # volumes between neighbouring assemblies, before offering swap options.
    from itertools import combinations, product
    checked=set()
    configs=[]
    for angle,adapter,echo in product((0,15),presets,("shifter","divider")):
        parts,refs,family=layout(angle,adapter,echo)
        objects={**{n:p[0] for n,p in parts.items()},**refs}
        for (n,a),(m,b) in combinations(objects.items(),2):
            if family[n]==family[m] and (family[n]!="boards" or n.split("-")[0]==m.split("-")[0]):
                continue
            if (a,b) in checked: continue
            checked.add((a,b))
            x,y=one_shape(a),one_shape(b)
            if box_overlap(x.BoundingBox(),y.BoundingBox()) and overlap_volume(x,y)>1e-4:
                raise ValueError(f"{(angle,adapter,echo)}: {n} and {m} overlap")
        configs.append([angle,adapter,echo])
    return configs


def export_kit(out):
    from kit_views import overview, template
    from kit_checks import service_sweeps, harness_sweeps, check_layers, slice_plates, parked_usb_clearance
    presets=list(imu.VARIANTS)
    # Each group is independent. Test every installed swap against all the default
    # neighbours, then combine mass extrema. Large service sweeps are separate.
    states = [DEFAULT,(15,*DEFAULT[1:]),(0,DEFAULT[1],"divider")]
    states.extend((0,v,"shifter") for v in presets if v!=DEFAULT[1])
    inventory, meshes, result, service = {}, {}, [], {}
    for state in states:
        print(f"Checking {state}",flush=True)
        parts,refs,families=layout(*state)
        for n,(placed,printable) in parts.items():
            cc=volume(placed)/1000
            if not np.isclose(cc,volume(printable)/1000,rtol=1e-6):
                raise ValueError(f"Print transform changed {n}")
            if n in inventory:
                if not np.isclose(cc,inventory[n],atol=1e-7):
                    raise ValueError(f"Different geometry reuses {n} STL")
                continue
            meshes[n]=validate_mesh(out/(n+".stl"),printable)
            inventory[n]=cc
        zmin,gap=before_prints(parts,refs)
        check_cones(parts,refs,state[0],families)
        motion=service_sweeps(parts,refs)
        motion.update(harness_sweeps(parts,refs,state[1],state[2]))
        service[" / ".join(map(str,state))]=motion
        cc=sum(inventory[n] for n in parts)
        result.append(dict(angle=state[0],imu=state[1],echo=state[2],parts=list(parts),
                           volume_cm3=cc,petg_g=cc*PETG,pla_g=cc*PLA,lowest_z=zmin,
                           nominal_clearance_mm=zmin-FLOOR,guard_keepout_gap_mm=gap))
    # Nominal alternative masses are additive because swapping one module
    # changes no other mount or cable guide.
    base=result[0]["petg_g"]
    worst=base+max(0,result[1]["petg_g"]-base)+max(0,result[2]["petg_g"]-base)+max(
        [0]+[s["petg_g"]-base for s in result[3:]])
    if worst>30:
        raise ValueError(f"Worst installed PETG mass {worst:.3f} g exceeds 30 g")
    parts, refs, families = layout(*DEFAULT)
    plate(out/"print-set.3mf",{n:meshes[n] for n in parts})
    installed_choices=cross_option_checks(presets)
    layer_checks=check_layers(meshes)
    slicer=os.environ.get("PRUSA_SLICER")
    slices=slice_plates(slicer,out/"print-set.3mf",{n:m for n,m in meshes.items() if n not in parts}) if slicer else None
    step_count=build_step(out/"underdeck-mount.step",parts,refs,families)
    template(out/"fit-template.pdf",parts,families)
    overview(out/"mount-overview.png",parts,refs,families,result[0])
    evidence=dict(density_g_cm3={"PETG":PETG,"PLA":PLA},inventory_cm3=inventory,
                  installed_states=result,max_installed_petg_g=worst,step_solids=step_count,
                  default_3mf_objects=len(parts),per_part_STLs=len(meshes),service_samples=service,
                  optical_clearance_deg=65,acoustic_clearance_deg=15,angular_check_length_mm=180,
                  installed_combinations_checked=installed_choices,layer_support_checks=layer_checks,toolpaths=slices,
                  parked_xiao_usbc=parked_usb_clearance(parts))
    (out/"cad-checks.json").write_text(json.dumps(evidence,indent=2)+"\n")
    update_readme(out,inventory,result,worst,slices)
    package(out,set(meshes))


def update_readme(out,inventory,states,worst,slices):
    source=(ROOT/"README.md").read_text().split("<!-- CAD MASS TABLE -->")[0].rstrip()
    s=states[0]
    lines=["","<!-- CAD MASS TABLE -->"]
    if slices:
        lines.extend(["## Print verification","",
                      "| PrusaSlicer plate | Parts | Longest unsupported move | Widest contiguous unsupported span | Loose extrusion warnings |",
                      "| --- | ---: | ---: | ---: | ---: |"])
        for name,report in slices.items():
            lines.append(f"| {name.title()} | {len(report['perimeters'])} | "
                         f"{report['max_unsupported_move_mm']:.3f} mm | {report['max_unsupported_span_mm']:.3f} mm | "
                         f"{report['loose_extrusion_warnings']} |")
        lines.extend(["",f"PrusaSlicer {slices['default']['version']} used 0.20 mm layers with supports disabled. "
                      "The span check measures the greatest distance across connected unsupported perimeter moves, "
                      "allowing 0.20 mm lateral support from the previous layer.",""])
    lines.extend(["## CAD mass ledger","",
           f"The installed level / GY-521 / shifter set has {s['volume_cm3']:.4f} cm³ of printed material. "
           f"Solid-volume estimates are **{s['petg_g']:.3f} g PETG** and **{s['pla_g']:.3f} g PLA**. "
           f"The heaviest offered configuration is {worst:.3f} g PETG. The densities used are "
           "1.27 and 1.24 g/cm³. Wiring, electronics, adhesive and slicer settings affect the actual aircraft mass.",
           "", "| Printable part | B-rep cm³ | PETG g | PLA g | Default plate |",
           "| --- | ---: | ---: | ---: | --- |"])
    for n,cc in sorted(inventory.items()):
        lines.append(f"| {n} | {cc:.5f} | {cc*PETG:.4f} | {cc*PLA:.4f} | {'Yes' if n in s['parts'] else 'Alternate'} |")
    (out/"README.md").write_text(source+"\n"+"\n".join(lines)+"\n")


def package(out, names):
    other=["print-set.3mf","underdeck-mount.step","fit-template.pdf","mount-overview.png",
           "cad-checks.json","README.md"]
    sources=["mount.py","boards.py","camera.py","imu.py","sonar.py","kit_export.py","kit_views.py",
             "kit_checks.py","toolpath_checks.py"]
    files=[*(out/n for n in other),*(out/(n+".stl") for n in sorted(names)),*(ROOT/n for n in sources)]
    with zipfile.ZipFile(out/"underdeck-kit.zip","w",zipfile.ZIP_DEFLATED) as z:
        for p in files:z.write(p,p.name)
    with zipfile.ZipFile(out/"underdeck-kit.zip") as z:
        if z.testzip() or any(z.read(p.name)!=p.read_bytes() for p in files):
            raise ValueError("Archive round-trip failed")
