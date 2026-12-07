"""Full-scale registration drawings and parallel-projection CAD views."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Rectangle, PathPatch
from matplotlib.path import Path as PlotPath
from matplotlib import font_manager
from PIL import Image, ImageDraw, ImageFont
from shapely.geometry import Polygon,box
from shapely.geometry.polygon import orient
from shapely.ops import unary_union
import vtk
from vtk.util.numpy_support import vtk_to_numpy
from frame import AIRFRAME, frame, solid

BG=(246,247,242)
INK="#18342f"
MUTED="#4f645e"
PALETTE={"Pi":"#2a7181", "Camera":"#cd7735", "Sonar":"#369071",
         "Echo":"#738f50","XIAO":"#387797","BNO055":"#76679c",
         "Battery":"#a45b52","Wiring":"#797c64"}

def group(name):
    name=name.lower()
    for tokens,title in [(("sonar","u3","sr04"),"Sonar"),(("echo","shift"),"Echo"),
                          (("bno","imu","stemma","qt-"),"BNO055"),(("battery","lipo","strap","trim"),"Battery"),
                          (("xiao","esp32"),"XIAO"),(("pi-","raspberry","gpio"),"Pi"),
                          (("rail-wire","rail-signal"),"Wiring")]:
        if any(t in name for t in tokens):
            return title
    return "Camera"

def rgb(hexcolor):
    return tuple(int(hexcolor[i:i+2],16)/255 for i in (1,3,5))

def object_color(name, printed=False):
    n=name.lower()
    if printed:
        return rgb(PALETTE[group(n)])
    if any(k in n for k in ("ffc","ribbon","flex","cable","wire","bundle")):
        return (.83,.46,.16)
    if any(k in n for k in ("pcb","board","breakout")):
        return (.1,.37,.25)
    if any(k in n for k in ("can-","-can","transducer","usb","metal","shield","crystal")):
        return (.62,.67,.66)
    return (.19,.24,.25)

def render(items,size,direction,up=(0,0,-1),padding=1.05):
    renderer=vtk.vtkRenderer()
    renderer.SetBackground(*[v/255 for v in BG])
    for obj,rgb,opacity in items:
        data=obj.toVtkPolyData(.035,.12)
        mapper=vtk.vtkPolyDataMapper()
        mapper.SetInputData(data)
        mapper.ScalarVisibilityOff()
        actor=vtk.vtkActor()
        actor.SetMapper(mapper)
        prop=actor.GetProperty()
        prop.SetColor(*rgb)
        prop.SetOpacity(opacity)
        prop.SetAmbient(.25)
        prop.SetDiffuse(.78)
        prop.SetSpecular(.12)
        prop.SetSpecularPower(30)
        renderer.AddActor(actor)
    window=vtk.vtkRenderWindow()
    window.SetOffScreenRendering(1)
    window.SetMultiSamples(4)
    window.SetSize(*size)
    window.AddRenderer(renderer)
    cam=renderer.GetActiveCamera()
    cam.SetPosition(*direction)
    cam.SetViewUp(*up)
    cam.ParallelProjectionOn()
    renderer.ResetCamera()
    # Fit view-plane projections, avoiding a large empty margin on long thin parts.
    vertices=[]
    for wp,_,_ in items:
        vs,_=wp.tessellate(.12,.16)
        vertices.extend(v.toTuple() for v in vs)
    xyz=np.asarray(vertices)
    direction=np.asarray(direction,dtype=float)
    direction/=np.linalg.norm(direction)
    right=np.cross(-direction,up)
    right/=np.linalg.norm(right)
    top=np.cross(direction,right)
    u,v,d=xyz@right,xyz@top,xyz@direction
    center=right*(u.min()+u.max())/2+top*(v.min()+v.max())/2+direction*(d.min()+d.max())/2
    cam.SetFocalPoint(*center)
    cam.SetPosition(*(center+direction*500))
    cam.SetViewUp(*top)
    cam.SetParallelScale(max(np.ptp(v)/2,np.ptp(u)*size[1]/size[0]/2)*padding)
    renderer.ResetCameraClippingRange()
    window.Render()
    cap=vtk.vtkWindowToImageFilter()
    cap.SetInput(window)
    cap.Update()
    arr=vtk_to_numpy(cap.GetOutput().GetPointData().GetScalars()).reshape(size[1],size[0],-1)
    im=Image.fromarray(arr[::-1].copy())
    window.Finalize()
    return im


def footprints(parts):
    """Project horizontal faces that physically touch each airframe mounting plane."""
    contacts={}
    for name,(wp,_) in parts.items():
        faces=[]
        for f in solid(wp).Faces():
            b=f.BoundingBox()
            if abs(b.zmax-b.zmin)>1e-5:
                continue
            z=b.zmin
            for row in AIRFRAME["boxes"]:
                x,y,lo=row["pmin"]
                X,Y,hi=row["pmax"]
                # A mount below wood meets its underside with an upward normal.
                if not ((abs(z-lo)<1e-5 and f.normalAt().z>.99)
                        or (abs(z-hi)<1e-5 and f.normalAt().z<-.99)):
                    continue
                rings=[]
                for wire in [f.outerWire(),*f.innerWires()]:
                    rings.append([(-v.y,v.x) for v in wire.sample(.01)[0]])
                region=Polygon(rings[0],rings[1:]).buffer(0).intersection(box(y,x,Y,X))
                if region.area>.01:
                    faces.append(region)
        if faces:
            contacts[name]=unary_union(faces)
    return contacts


def template(path, layouts):
    from aft import TRIM_X
    contacts={mode:footprints(layouts[mode,0][0]) for mode in ('D','E')}
    with PdfPages(path) as pdf:
        for front in (True,False):
            fig=plt.figure(figsize=(8.5,11))
            page=fig.add_axes([0,0,1,1])
            page.set(xlim=(0,215.9),ylim=(0,279.4),aspect="equal")
            page.axis("off")
            cx=69
            origin=-31 if front else 180
            def label(x,y,s,pt=8,**kw):page.text(x,y,s,size=pt,color=kw.pop("color",INK),**kw)
            label(11,267, "Front bay and nose" if front else "Aft bay and battery",16,weight="bold")
            label(11,260,"ACTUAL SIZE   /   TOP VIEW THROUGH DECK   /   "+("1 OF 2" if front else "2 OF 2"),7.5,color=MUTED)
            # The viewport is exactly 1 mm per data unit on the physical sheet.
            bottom=10
            axes=fig.add_axes([(cx-58)/215.9,bottom/279.4,116/215.9,244/279.4])
            axes.set(xlim=(-58,58),ylim=(bottom-origin,254-origin),aspect="equal")
            axes.axis("off")
            for row in AIRFRAME["boxes"]:
                n=row["name"]
                if not (n.endswith("panel") or "nose_rail" in n or "side_rail" in n or "crossbar" in n or "front_nose_pad" in n):
                    continue
                x,y,_=row["pmin"]
                X,Y,_=row["pmax"]
                axes.add_patch(Rectangle((y,x),Y-y,X-x,facecolor="#eef0e9",edgecolor="#8c9b90",lw=.65))
            for radius in (50,53):
                axes.add_patch(Circle((0,0),radius,fill=False,ec="#707a71",ls="--" if radius==53 else "-",lw=.7))
            axes.axvline(0,color="#81928a",lw=.55,ls="-.")
            for mode in ('D','E'):
                for name,geometry in contacts[mode].items():
                    if front and name.startswith("rail-wire-clip-"):
                        continue
                    if mode=='E' and name in contacts['D'] and geometry.equals_exact(contacts['D'][name],.001):
                        continue
                    polygons=[geometry] if geometry.geom_type=="Polygon" else geometry.geoms
                    for poly in polygons:
                        if poly.geom_type!="Polygon":
                            continue
                        vertices=[]
                        codes=[]
                        poly=orient(poly)
                        for ring in [poly.exterior,*poly.interiors]:
                            pts=list(ring.coords)
                            vertices+=pts
                            codes += [PlotPath.MOVETO]+[PlotPath.LINETO]*(len(pts)-2)+[PlotPath.CLOSEPOLY]
                        color=PALETTE[group(name)]
                        axes.add_patch(PathPatch(PlotPath(vertices,codes),fc=color if mode=='D' else 'none',
                            ec=color,alpha=.55 if mode=='D' else 1,ls='-' if mode=='D' else '--',lw=.85))
            reg_x=52 if front else -52
            for cy in (-50.5,0,50.5):
                axes.plot([cy-2,cy+2],[reg_x,reg_x],c=INK,lw=.85)
                axes.plot([cy,cy],[reg_x-2,reg_x+2],c=INK,lw=.85)
            datums = ([("Pi",119,-16),("Pi E",119,0),("U3",184,24),("Echo",132,24),("Echo E",132,32),
                       ("D lens",188.5,-16),("E lens",282,0)]
                      if front else [("XIAO",-72,32),("BNO",-72,-24),("Pack",-131.5,0)])
            for title,x,y in datums:
                axes.plot(y,x,marker="+",ms=6,mew=.75,color=INK)
                axes.annotate(title,(y,x),xytext=(3,2),textcoords="offset points",fontsize=5.2,color=INK)
            if front:
                axes.plot(0,275,marker="x",color=INK,ms=7,mew=.8)
                axes.annotate("Funnel datum",(0,275),xytext=(4,-1),textcoords="offset points",fontsize=5.8,color=INK)
            else:
                for x in TRIM_X:
                    axes.plot([-36,36],[x,x],c=PALETTE["Battery"],lw=.6,ls=":")
                axes.add_patch(Rectangle((-36,-149),72,35,fc="none",ec=PALETTE["Battery"],lw=.75,ls="-."))
            label(136,238,"+X  Forward ↑",10,weight="bold")
            label(136,230,"+Y  Right →",9)
            label(136,208,"Register the sheet",10,weight="bold")
            label(136,201,"Align all three crosses to the\nfan-side edge of the flat bay.\nCheck nose and vehicle right.\nFor underside marks, place the\nprinted face against the wood\nand read through the back.",8,va="top",linespacing=1.45)
            label(136,165,"Mount contact faces",10,weight="bold")
            label(136,158,"Solid fill = stock 45 mm (D)\nDashed = changed for 150 mm (E)",8,va="top",linespacing=1.45)
            groups=("Pi","Camera","Sonar","Echo") if front else ("XIAO","BNO055","Battery","Wiring")
            for i,n in enumerate(groups):
                yy=139-8*i
                page.add_patch(Rectangle((136,yy-1),4,3,fc=PALETTE[n]))
                label(143,yy-1,n)
            tip=("Leave both nose-rail guides\nand ribbon keepers unglued.\nSheet 2 shows both signal clips\non the vehicle’s right rail."
                 if front else "For battery rails, lay this sheet\nprint-side up on top of the aft\npanel. Mark both signal clips\nunder the vehicle’s right rail.\nDotted lines mark pack centers.")
            label(136,88,tip,8,va="top",linespacing=1.45)
            label(136,48,"Print at 100% / Actual Size.",8,weight="bold")
            page.plot([136,186],[37,37],c=INK,lw=1.2)
            for xx in (136,161,186):
                page.plot([xx,xx],[35.5,38.5],c=INK,lw=.8)
            label(161,40,"50 mm",7,ha="center")
            pdf.savefig(fig)
            plt.close(fig)
    return {mode:{n:round(p.area,3) for n,p in g.items()} for mode,g in contacts.items()}


def pictures(out,layouts,states):
    fontpath={bold:font_manager.findfont(font_manager.FontProperties(family='DejaVu Sans',weight='bold' if bold else 'normal')) for bold in (True,False)}
    def text(draw,xy,s,size,b=False,col=INK):
        draw.text(xy,s,font=ImageFont.truetype(fontpath[b],size),fill=col)
    def items(mode, structure=True, subset=None):
        parts,refs=layouts[mode,0]
        result=[(solid(p[0]),object_color(n,True),1) for n,p in parts.items() if subset is None or group(n) in subset]
        result += [(solid(w),object_color(n),.38 if "envelope" in n else 1) for n,w in refs.items()
                   if (subset is None or group(n) in subset) and "gauge" not in n]
        if structure:
            for n,sh in frame().items():
                if n in ("front_deck_panel","aft_deck_panel","black_lift_shroud","nose_rail_L","nose_rail_R","front_nose_pad","side_rail_L","side_rail_R","front_crossbar"):
                    result.append((sh,(.68,.57,.44) if n!="black_lift_shroud" else (.17,.21,.19),.20 if "panel" in n else .38))
        return result
    img=Image.new('RGB',(1800,1140),BG)
    draw=ImageDraw.Draw(img)
    text(draw,(60,36),"Split-Deck mounting kit",56,True)
    text(draw,(62,114),"Stock 45 mm ribbon   /   Underside view, nose to the right",26,False,MUTED)
    img.paste(render(items('D'),(1230,480),(-.32,1.12,-1.50),up=(0,-1,0)),(36,179))
    text(draw,(1328,220),"Printed PETG",24)
    text(draw,(1328,255),f"{states['D0']['print_petg_g']:.2f} g",46,True)
    text(draw,(1328,350),"Floor clearance",24)
    text(draw,(1328,385),f"{states['D0']['floor_gap_mm']:.2f} mm",42,True)
    text(draw,(1328,481),"U3 PCB to crossbar",24)
    text(draw,(1328,516),f"{states['D0']['sonar_pcb_crossbar_mm']:.2f} mm",42,True)
    draw.line((54,690,1746,690),fill="#9daaa0",width=2)
    for i,(title,subset,mode) in enumerate([("Front electronics",("Pi","Sonar","Echo"),'D'),("Aft electronics",("BNO055","XIAO"),'D'),
            ("Battery trim sled",("Battery",),'D'),("Long-ribbon nose",("Camera",),'E')]):
        x=54+i*442
        chosen=items(mode,False,subset)
        if chosen:
            img.paste(render(chosen,(400,270),(.65,1.1,-1.45) if i!=2 else (.7,-1.1,1.3),up=(0,0,1),padding=1.08),(x,740))
        text(draw,(x,1025),title,25,True)
    text(draw,(54,1090),"Dimensions and clearances use the photo-derived airframe. Dry-fit the wired modules before bonding.",20,False,MUTED)
    img.save(out/'mount-overview.png')
    img=Image.new('RGB',(1800,1250),BG)
    draw=ImageDraw.Draw(img)
    text(draw,(60,36),"Placement projections",54,True)
    text(draw,(62,113),"Orthographic views   /   Both camera configurations   /   Nose to the right",25,False,MUTED)
    for i,(mode,label,direction,up) in enumerate([('D','D   •   underside',(0,0,-1),(0,-1,0)),
        ('D','D   •   side',(0,-1,0),(0,0,1)),('E','E   •   underside',(0,0,-1),(0,-1,0)),('E','E   •   side',(0,-1,0),(0,0,1))]):
        x=55+(i%2)*890
        y=185+(i//2)*515
        text(draw,(x,y),label,29,True)
        img.paste(render(items(mode),(825,375),direction,up,padding=1.05),(x,y+55))
    text(draw,(60,1184),"Blue = Pi / XIAO      Purple = BNO055      Green = sonar / Echo      Orange = camera      Red = battery carrier",21,False,MUTED)
    img.save(out/'orthographic-views.png')
