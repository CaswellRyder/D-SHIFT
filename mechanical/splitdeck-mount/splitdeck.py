"""Build and verify the Split-Deck print and bench-fit kit (CadQuery 2.8.0)."""
import argparse
import hashlib
from itertools import combinations
import json
import math
import os
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import cadquery as cq

from frame import ROOT, frame, solid, clashes
from printing import plate, slice_check, validate_mesh
from views import object_color, pictures, template
import harness


def layout(mode, angle):
    import front
    import aft
    import cameras
    parts = {**front.parts(mode), **aft.parts(mode), **cameras.parts(mode,angle), **harness.parts()}
    refs = {**front.refs(mode), **physical_aft_refs(aft, mode), **cameras.refs(mode,angle), **harness.refs()}
    return parts, refs


def physical_aft_refs(aft, mode):
    # Gauge, swept travel, and plug-relief solids are checked by aft.checks.
    return {n:wp for n,wp in aft.refs(mode).items()
            if not any(kind in n for kind in ("sweep", "gauge", "relief"))}


def view_volume(lens, down):
    # Rectangular frustum from the optical center; depth is along the optical axis.
    direction = cq.Vector(math.cos(down),0,-math.sin(down))
    up = cq.Vector(math.sin(down),0,math.cos(down))
    rings = []
    for d in (.0001,1000):
        width = cq.Vector(0, d*math.tan(math.radians(98.6/2)), 0)
        height = up * (d*math.tan(math.radians(81.1/2)))
        center = lens + direction*d
        rings.append(cq.Wire.makePolygon([center+width*i+height*j for i,j in
                                          ((1,1),(-1,1),(-1,-1),(1,-1))],close=True))
    return cq.Solid.makeLoft(rings, ruled=True)


def check_modules(aft_report, camera_report):
    imu = aft_report["bno055"]
    usb = aft_report["xiao"]
    battery = aft_report["battery"]
    foreign_contacts = [aft_report["contacts_with_print_parts_mm3"], aft_report["print_airframe_collisions_mm3"],
                        usb["usb_sweep_contacts_mm3"], usb["cradle_removal_contacts_mm3"],
                        imu["prewire_service_path_contacts_mm3"], imu["prewire_12mm_service_contacts_mm3"],
                        battery["pack_and_lead_airframe_collisions_mm3"]]
    if any(foreign_contacts) or any(imu["relief_vs_carrier_mm3"].values()):
        raise ValueError(f"Aft board or harness service interference: {foreign_contacts}")
    if usb["usb_deck_gap_mm"] < .3 or max(imu["nominal_play_mm"]) > .2:
        raise ValueError("XIAO USB-C clearance or BNO055 fit failed")
    if battery["released_sled_max_rail_intersection_mm3"] > .001 or any(
        not lock["engaged_fore_aft"] or lock["locked_sled_collision_mm3"] > .001
        for lock in battery["locked_positions"].values()
    ):
        raise ValueError("Battery carriage travel or lock failed")
    ribbon = camera_report["ribbon"]
    if (abs(ribbon["arc_length_mm"]-ribbon["nominal_mm"]) > .05
            or ribbon["centerline_radius_mm"] < 5.25
            or any(camera_report["ribbon_airframe_intersection_mm3"].values())
            or any(camera_report["part_ribbon_intersection_mm3"].values())):
        raise ValueError("Camera flex fit failed")
    if camera_report["print_bed_face_mm2"].get("camera-crossbar-guide",55.) < 55.:
        raise ValueError("Stock flex guide needs 55 mm² bed contact")


def camera_release(mode, angle, installed, equipment, static):
    import cameras
    import front
    surrounding = {**installed, **equipment, **static}
    # Ribbon and head shoe come off before wedge removal. The deflected snap
    # tips are represented by relieving only their projecting contact areas.
    if mode == "D":
        wedge_name=f"camera-wedge-{angle}"
        obstacle={n:s for n,s in surrounding.items() if n not in
                  (wedge_name, "camera-csi-ribbon","camera-lens-barrel","camera-rigid-head","camera-head-shoe")}
        nib=cameras._box(173.8,174.94,20.10,22.40,-28.59,-27.90).val()
        wedge=installed[wedge_name].cut(nib)
        return {"wedge_outboard":front._assert_sweep(wedge_name,{wedge_name:wedge},obstacle,(0,0,0),(0,25,0))}
    checks={}
    for index,x in enumerate(cameras.KEEPER_STATIONS,1):
        name=f"camera-snap-keeper-{index}"
        gname=f"camera-rail-guide-{index}"
        cap=installed[name]
        nibs=[cameras._box(x-2,x,lo,hi,-27.8,-25.8).val() for lo,hi in ((-10.65,-9.9),(9.9,10.65))]
        contacts=clashes({"cap":cap.translate((1,0,0))},{gname:installed[gname]})
        rail_hits=clashes({"guide":installed[gname].translate((0,0,-.5))},
                          {n:s for n,s in static.items() if n.startswith("nose_rail")})
        if not contacts or len(rail_hits)!=2:
            raise ValueError(f"{name}: keeper detents lost engagement")
        obstacle={n:s for n,s in surrounding.items() if n!=name}
        released={name:cap.cut(*nibs)}
        checks[name]={
            "forward":front._assert_sweep(name,released,obstacle,(0,0,0),(6,0,0)),
            "up":front._assert_sweep(name,released,obstacle,(6,0,0),(6,0,5)),
            "left":front._assert_sweep(name,released,obstacle,(6,0,5),(6,25,5)),
        }
    return checks


def audit(mode, angle, parts, refs):
    from views import group
    import front
    import aft
    import cameras
    installed = {n:solid(pair[0]) for n,pair in parts.items()}
    equipment = {n:solid(w) for n,w in refs.items()}
    all_shapes = {**installed, **equipment}
    static = frame()
    failures = (clashes(installed,installed,identical=True) + clashes(installed,equipment)
                + clashes(all_shapes,static))
    # Within one device, lead insulation and pins terminate in their connectors.
    for a,b in combinations(set(map(group,equipment)),2):
        failures.extend(clashes({n:s for n,s in equipment.items() if group(n)==a},
                                {n:s for n,s in equipment.items() if group(n)==b}))
    if failures:
        raise ValueError(f"{mode}/{angle} nominal solid interference (mm³): {failures}")
    cylinder = cq.Solid.makeCylinder(53,300,cq.Vector(0,0,-100))
    guard_gap,guard_item = min((s.distance(cylinder),n) for n,s in all_shapes.items())
    zmin,low_item = min((s.BoundingBox().zmin,n) for n,s in all_shapes.items())
    floor_gap = 44.45 + zmin
    sonar_gaps={n:equipment[n].distance(static["front_crossbar"]) for n in
                ("sonar-pcb","sonar-header","sonar-rear-plug")}
    if min(sonar_gaps.values()) < 2.-1e-5 or floor_gap < 12.-1e-5 or guard_gap < 2.5-1e-5:
        raise ValueError(f"{mode} ground {floor_gap}/{low_item}, R53 {guard_gap}/{guard_item}, U3 {sonar_gaps}")
    # Compute the lens entrance from the forward planar face of the actual lens proxy.
    direction = cq.Vector(math.cos(math.radians(angle)),0,-math.sin(math.radians(angle)))
    lens_name=next(n for n in equipment if "lens" in n)
    lens=max((f for f in equipment[lens_name].Faces() if f.geomType()=="PLANE"),
             key=lambda f:f.Center().dot(direction)).Center()
    view = view_volume(lens,math.radians(angle))
    sonar_shapes = {n:s for n,s in all_shapes.items() if group(n)=="Sonar"}
    optical_hits = clashes(sonar_shapes,{"camera frustum":view})
    if optical_hits:
        raise ValueError(f"U3 projects into camera view: {optical_hits}")
    cones = {}
    for name in ("sonar-can-inboard","sonar-can-outboard"):
        s=equipment[name]
        b=s.BoundingBox()
        cones[name]=cq.Solid.makeCone(8,8+180*math.tan(math.radians(15)),180,
                                cq.Vector(b.xmax,b.center.y,b.center.z),cq.Vector(1,0,0))
    acoustic_hits = clashes({n:s for n,s in all_shapes.items() if group(n)=="Camera"},cones)
    if mode=="D" and acoustic_hits:
        raise ValueError(f"Stock camera enters sonar cone: {acoustic_hits}")
    cc = sum(s.Volume() for s in installed.values())/1000
    if cc*1.27 > 30.:
        raise ValueError(f"{mode}/{angle} exceeds installed PETG target: {cc*1.27:.3f} g")
    aft_report = aft.checks(mode)
    camera_report = cameras.checks(mode,angle)
    check_modules(aft_report,camera_report)
    # Only the sled and strapped pack translate. Record trim authority without
    # assuming an all-up mass, lift capacity or buoyancy-center location.
    battery = aft_report["battery"]
    moving_mass = battery["pack_mass_g"] + installed["battery-trim-sled"].Volume() * .00127
    trim_effect = {str(station): round(moving_mass * (station-aft.BATTERY_X),2)
                   for station in battery["trim_index_deck_x_mm"]}
    pi_shapes = {n:s for n,s in all_shapes.items() if group(n)=="Pi"}
    pi_floor = 44.45 + min(s.BoundingBox().zmin for s in pi_shapes.values())
    pi_guard = min(s.distance(cylinder) for s in pi_shapes.values())
    if pi_floor < 12.95 or pi_guard < 2.7:
        raise ValueError("Pi floor or lift clearance failed")
    return dict(print_count=len(parts),print_volume_cm3=cc,print_petg_g=cc*1.27,print_pla_g=cc*1.24,
                floor_gap_mm=floor_gap,lowest_item=low_item,r53_margin_mm=guard_gap,nearest_guard_item=guard_item,
                sonar_pcb_crossbar_mm=sonar_gaps["sonar-pcb"],crossbar_mm=sonar_gaps,
                nominal_interferences=failures,sonar_in_camera_frustum=optical_hits,
                camera_in_sonar_cones=acoustic_hits,lens_deck_mm=[lens.x,-lens.y,lens.z],
                airframe_in_sonar_cones=clashes(static,cones),
                airframe_in_camera_frustum=clashes(static,{"camera frustum":view}),
                trim_moving_mass_g=moving_mass,trim_delta_first_moment_g_mm=trim_effect,
                camera_release=camera_release(mode,angle,installed,equipment,static),
                pi_floor_mm=pi_floor,pi_r53_margin_mm=pi_guard,
                front_service=front.checks(mode,angle),aft_service=aft_report,camera_service=camera_report)


def assembly(path, parts, refs):
    model = cq.Assembly(name="Split-Deck")
    records = {"Printed":{n:solid(pair[0]) for n,pair in parts.items()},
               "Equipment":{n:solid(w) for n,w in refs.items()}, "Airframe":frame()}
    count=0
    for category,objects in records.items():
        sub = cq.Assembly(name=category)
        for n,s in objects.items():
            if category=="Airframe":
                color=(.69,.57,.44,.38) if "shroud" not in n else (.32,.34,.30,.4)
            else:
                color=object_color(n,category=="Printed")
            sub.add(s,name=n,color=cq.Color(*color))
            count+=len(s.Solids())
        model.add(sub)
    keepout=cq.Solid.makeCylinder(53,52.45,cq.Vector(0,0,-44.45))
    model.add(keepout,name="Inspection-R53-keepout",color=cq.Color(.89,.40,.29,.12))
    count+=1
    model.export(str(path))
    reopened=cq.importers.importStep(str(path)).solids().vals()
    if len(reopened)!=count or not all(s.isValid() and s.Volume()>0 for s in reopened):
        raise ValueError("STEP round trip failed")
    return count


def build(out,binary):
    out.mkdir(parents=True,exist_ok=True)
    layouts={}
    states={}
    meshes={}
    masses={}
    for mode,angle in [('D',0),('D',15),('E',0)]:
        tag=mode+str(angle)
        print("Checking layout",tag,flush=True)
        parts,refs=layouts[mode,angle]=layout(mode,angle)
        states[tag]=audit(mode,angle,parts,refs)
        for n,(installed,printable) in parts.items():
            cc=solid(installed).Volume()/1000
            if abs(cc-solid(printable).Volume()/1000)>.001:
                raise ValueError(f"{n} volume differs in print orientation")
            if n not in meshes:
                meshes[n]=validate_mesh(out/(n+".stl"),printable)
                masses[n]=cc
            elif abs(masses[n]-cc)>.0001:
                raise ValueError(f"Different parts share name {n}")
    default=list(layouts['D',0][0])
    names={"splitdeck-print-set":default,"splitdeck-alternates":[n for n in meshes if n not in default]}
    slices={}
    for name,items in names.items():
        print("Slicing",name,flush=True)
        path=out/(name+".3mf")
        plate(path,{n:meshes[n] for n in items})
        slices[name]=slice_check(binary,path)
    step={}
    for mode in ('D','E'):
        path=out/('splitdeck-mount.step' if mode=='D' else 'splitdeck-E.step')
        step[mode]=assembly(path,*layouts[mode,0])
    pads=template(out/'fit-template.pdf',layouts)
    pictures(out,layouts,states)
    data=dict(frame="CAD=(deck X,-deck Y,deck Z), units mm, lift axis at origin",
              material_density_g_cm3={"PETG":1.27,"PLA":1.24},
              states=states,volume_cm3=masses,step_solid_counts=step,
              plate_parts=names,prusa_2_9_7=slices,template_contact_mm2=pads)
    (out/'cad-checks.json').write_text(json.dumps(data,indent=2,default=lambda x:x.item())+'\n')
    from guide import write_guide
    write_guide(out,data)
    geometry=[out/(n+'.stl') for n in meshes]+[out/(n+'.3mf') for n in names]
    docs=[out/n for n in ('README.md','cad-checks.json','mount-overview.png','orthographic-views.png',
                           'fit-template.pdf','splitdeck-mount.step','splitdeck-E.step')]
    files=sorted([*geometry,*docs,ROOT/'airframe.json',*ROOT.glob('*.py')])
    archive=out/'splitdeck-kit.zip'
    with ZipFile(archive,'w',ZIP_DEFLATED) as z:
        for f in files:
            z.write(f,f.name)
    with ZipFile(archive) as z:
        assert not z.testzip() and all(z.read(f.name)==f.read_bytes() for f in files)
    digest=hashlib.sha256(archive.read_bytes()).hexdigest()
    (out/'splitdeck-kit.sha256').write_text(digest+'  splitdeck-kit.zip\n')
    print(digest,flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=ROOT)
    parser.add_argument("--slicer",default=os.getenv("PRUSA_SLICER","prusa-slicer"))
    args=parser.parse_args()
    build(args.out.resolve(),args.slicer)
