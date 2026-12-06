"""Dimensionally scaled paper template and shaded views of exported CadQuery solids."""
import math
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Rectangle
from matplotlib.path import Path as PlotPath
from matplotlib.patches import PathPatch
from shapely.geometry import box, Polygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union
from matplotlib import font_manager
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import vtk
from vtk.util.numpy_support import vtk_to_numpy

from mount import GROUP_COLORS, GUIDES, boards, camera, color, imu, one_shape, sonar

INK="#182f37"
MUTED="#405b62"
BG=(248,249,246)


def footprints(parts):
    """Clip approved adhesive lands to the actual exterior faces of fixed parts."""
    masks = {"pi-glue-base":boards.pads()[:4], "xiao-cradle":boards.pads()[4:],
             "camera-glue-foot":camera.pads(), "imu-base":imu.pads(),
             "sonar-foot":sonar.pads()[:4], "sonar-echo-foot":sonar.pads()[4:6],
             "sonar-aft-tie":sonar.pads()[6:]}
    masks.update({f"cable-guide-{i}":[(x,y,8,8)] for i,(x,y) in enumerate(GUIDES,1)})
    paths = {}
    for name, rectangles in masks.items():
        wp = parts[name][0]
        faces = []
        for f in wp.faces().vals():
            bb=f.BoundingBox()
            if abs(bb.zmin)>1e-5 or abs(bb.zmax)>1e-5 or f.normalAt().z<.99:
                continue
            rings=[]
            for w in [f.outerWire(),*f.innerWires()]:
                vs=w.sample(.015)[0]
                rings.append([(-v.y,v.x) for v in vs])
            faces.append(Polygon(rings[0],rings[1:]).buffer(0))
        allowed=unary_union([box(y-d/2,x-w/2,y+d/2,x+w/2) for x,y,w,d in rectangles])
        area=unary_union(faces).intersection(allowed)
        if area.is_empty or area.area < 1:
            raise ValueError(f"Missing adhesive face for {name}")
        paths[name]=[area] if area.geom_type=="Polygon" else list(area.geoms)
    return paths


def paper_axes():
    fig=plt.figure(figsize=(8.5,11))
    ax=fig.add_axes((0,0,1,1))
    ax.set(xlim=(0,215.9),ylim=(0,279.4),aspect="equal")
    ax.axis("off")
    return fig,ax


def template(path,parts,families):
    def cross(ax,x,y):
        ax.plot([x-2,x+2],[y,y],color=INK,lw=.7)
        ax.plot([x,x],[y-2,y+2],color=INK,lw=.7)
        ax.add_patch(Circle((x,y),1.25,fill=False,lw=.55))
    def scale(ax,x,y):
        ax.plot([x,x+50],[y,y],color=INK,lw=1.2)
        for dx in (0,25,50):ax.plot([x+dx,x+dx],[y-1.6,y+1.6],color=INK,lw=.8)
        ax.text(x+25,y+3,"50 mm",ha="center",size=8)
    with PdfPages(path) as pdf:
        cx,cy=74.,232.
        fig,ax=paper_axes()
        ax.add_patch(Rectangle((cx-57.15,cy-120),114.3,120,fill=False,lw=.8,ec=INK))
        ax.add_patch(Circle((cx,cy-170),50,fill=False,lw=1.1,ec=INK))
        ax.add_patch(Circle((cx,cy-170),53,fill=False,lw=.6,ls="--",ec=MUTED))
        ax.plot([cx,cx],[cy-222,cy+29],color="#a5afab",ls="-.",lw=.45)
        for name,polygons in footprints(parts).items():
            for polygon in polygons:
                if polygon.geom_type != "Polygon": continue
                polygon=orient(polygon,sign=1)
                paths=[PlotPath(np.asarray(r.coords)+[cx,cy],closed=True)
                       for r in [polygon.exterior,*polygon.interiors]]
                color=GROUP_COLORS[families[name]]
                ax.add_patch(PathPatch(PlotPath.make_compound_path(*paths),lw=.65,
                             edgecolor=color,facecolor=(*color,.24)))
        for y in (-50,0,50):cross(ax,cx+y,cy)
        for yy,xx,s in ((-24,-45,"Pi"),(34,-52,"XIAO"),(11,-97,"IMU"),(-24,12,"Camera"),(24,11,"HC-SR04")):
            ax.text(cx+yy,cy+xx,s,ha="center",va="center",size=7.5,color=INK)
        ax.text(cx,cy-170,"Lift guard\nØ100 mm",ha="center",va="center",size=10,color=INK)
        ax.text(143,250,"Underdeck kit",size=14,weight="bold",color=INK)
        ax.text(143,242,"1:1   /   US Letter   /   1 of 2",size=8.5)
        ax.text(143,215,"Shaded glue lands",size=10,weight="bold")
        ax.text(143,207,"Top view through the deck.\nPlace the printed side up.\nTransfer marks through the sheet.\n\n+X = forward (up page)\n+Y = vehicle right (right page)\n\nThe three crosshairs mark\nthe front edge at right offsets\n−50, 0 and +50 mm.\n\nThe dashed circle includes\n3 mm guard clearance.\nVerify the guard center and\nflat panel on your airframe.",va="top",size=8.3,linespacing=1.5)
        ax.text(143,75,"Print at Actual Size.\nCheck the bar with a ruler.\n\nUse page 2 to record the\nfunnel mouth datum.",va="top",size=8.5,linespacing=1.5)
        scale(ax,145,40);pdf.savefig(fig);plt.close(fig)

        fig,ax=paper_axes();cy=34.
        ax.text(16,266,"Capture funnel survey",size=15,weight="bold",color=INK)
        ax.text(16,258,"1:1   /   Place over page 1 and align all three crosses on the front bond edge.",size=8.5)
        for x in range(0,211,10):
            ax.plot([cx-57.15,cx+57.15],[cy+x,cy+x],color="#c6ceca",lw=.4)
            if x%20==0:ax.text(cx-59,cy+x,str(x),ha="right",va="center",size=7)
        for y in range(-50,51,10):
            ax.plot([cx+y,cx+y],[cy,cy+210],color="#c6ceca",lw=.4)
            if y%20==0:ax.text(cx+y,cy-6,f"{y:+}",ha="center",size=7)
        for y in (-50,0,50):cross(ax,cx+y,cy)
        ax.text(143,224,"Measured funnel center",size=10,weight="bold")
        ax.text(143,213,"Mark the projection of the\nfunnel mouth center on the grid.\nMeasure height relative to the\nunderside glue plane.\n\nF_X forward   _______ mm\n\nF_Y right         _______ mm\n\nF_Z up             _______ mm\n\nTransfer the measurements to\nthe formula in the guide.",va="top",size=8.5,linespacing=1.55)
        ax.text(17,16,"Horizontal grid coordinate = +Y right. Vertical grid coordinate = +X forward. Units in mm.",size=8)
        scale(ax,145,40);pdf.savefig(fig);plt.close(fig)


def render(items,size,direction,up=(0,0,-1),padding=1.05):
    renderer=vtk.vtkRenderer()
    renderer.SetBackground(*[v/255 for v in BG])
    for obj,rgb,opacity in items:
        data=one_shape(obj).toVtkPolyData(.035,.12)
        mapper=vtk.vtkPolyDataMapper();mapper.SetInputData(data);mapper.ScalarVisibilityOff()
        actor=vtk.vtkActor();actor.SetMapper(mapper)
        prop=actor.GetProperty();prop.SetColor(*rgb);prop.SetOpacity(opacity)
        prop.SetAmbient(.25);prop.SetDiffuse(.78);prop.SetSpecular(.12);prop.SetSpecularPower(30)
        renderer.AddActor(actor)
    window=vtk.vtkRenderWindow();window.SetOffScreenRendering(1)
    window.SetMultiSamples(4);window.SetSize(*size);window.AddRenderer(renderer)
    cam=renderer.GetActiveCamera();cam.SetPosition(*direction);cam.SetViewUp(*up)
    cam.ParallelProjectionOn();renderer.ResetCamera()
    # Fit view-plane projections, avoiding a large empty margin on long thin parts.
    vertices=[]
    for wp,_,_ in items:
        vs,_=one_shape(wp).tessellate(.12,.16)
        vertices.extend(v.toTuple() for v in vs)
    xyz=np.asarray(vertices)
    direction=np.asarray(direction,dtype=float);direction/=np.linalg.norm(direction)
    right=np.cross(-direction,up);right/=np.linalg.norm(right)
    top=np.cross(direction,right)
    u,v,d=xyz@right,xyz@top,xyz@direction
    center=right*(u.min()+u.max())/2+top*(v.min()+v.max())/2+direction*(d.min()+d.max())/2
    cam.SetFocalPoint(*center);cam.SetPosition(*(center+direction*500));cam.SetViewUp(*top)
    cam.SetParallelScale(max(np.ptp(v)/2,np.ptp(u)*size[1]/size[0]/2)*padding)
    renderer.ResetCameraClippingRange();window.Render()
    cap=vtk.vtkWindowToImageFilter();cap.SetInput(window);cap.Update()
    arr=vtk_to_numpy(cap.GetOutput().GetPointData().GetScalars()).reshape(size[1],size[0],-1)
    im=Image.fromarray(arr[::-1].copy());window.Finalize();return im


def overview(path,parts,refs,families,state):
    im=Image.new("RGB",(1760,1100),BG);draw=ImageDraw.Draw(im)
    def label(x,y,s,pt,bold=False,ink=INK):
        prop=font_manager.FontProperties(family="DejaVu Sans",weight="bold" if bold else "normal")
        draw.text((x,y),s,font=ImageFont.truetype(font_manager.findfont(prop),pt),fill=ink)
    objects=[(n,p[0],True) for n,p in parts.items()]+[(n,obj,False) for n,obj in refs.items()]
    def items(which):
        return [(obj,color(n,families[n],pr),1) for n,obj,pr in objects
                if which(n) and not n.endswith("-envelope")]
    label(55,32,"Underdeck instrument kit",56,True)
    label(58,115,"Glue-on mounts and removable electronics  /  Nominal assembly seen from below",27,ink=MUTED)
    hero=items(lambda n:True)
    panel=cq.Workplane("XY").box(120,114.3,.35).translate((-60,0,.20))
    border=(cq.Workplane("XY").rect(120,114.3).rect(119.2,113.5).extrude(.42)
            .translate((-60,0,0)))
    hero.extend([(panel,(.75,.72,.62),.17),(border,(.55,.57,.54),1)])
    im.paste(render(hero,(1120,535),(.9,.68,-1.55),up=(.4,1,0),padding=1.07),(28,177))
    label(1170,231,"Installed print mass",26,ink=MUTED)
    label(1170,272,f"{state['petg_g']:.2f} g PETG",46,True)
    label(1170,340,"Solid-volume estimate",21,ink=MUTED)
    label(1170,413,f"{-state['lowest_z']:.1f} mm installed depth",31,True)
    label(1170,466,f"{state['nominal_clearance_mm']:.2f} mm nominal floor clearance",22)
    label(1170,526,"Default assembly",26,True)
    label(1170,571,"Level camera • GY-521 • Echo shifter",22)
    draw.line((54,734,1706,734),fill="#aebdb6",width=2)
    keys=[("Pi Zero 2 W",lambda n:families[n]=="boards" and ("pi-" in n.lower() or n.lower().startswith("pi "))),
          ("XIAO ESP32-S3",lambda n:families[n]=="boards" and "xiao" in n.lower()),
          ("Frank-S01 camera",lambda n:families[n]=="camera"),
          ("IMU adapter",lambda n:families[n]=="imu"),("HC-SR04 + Echo",lambda n:families[n]=="sonar")]
    for i,(title,select) in enumerate(keys):
        x=50+i*337;group=items(select)
        if group:
            im.paste(render(group,(310,209),(.9,-.75,-1.15),up=(0,0,-1),padding=1.08),(x,775))
        label(x,1004,title,24,True)
    label(52,1060,"Board and harness geometry represents nominal fit. Survey the panel, connectors, cable slack and net on the aircraft.",20,ink=MUTED)
    im.save(path)
