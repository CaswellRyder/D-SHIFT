"""Forward sonar and Echo conditioning carriers. Local XYZ = forward, right, down."""
import math

import cadquery as cq

STATIONS = (5., 44.)
CHEEK_T = 2.1
PCB_X, PCB_Y, PCB_DEPTH = 9.2, 24., 15.5
MODES = ("shifter", "divider")


def _box(x, y, z, w, d, h):
    return cq.Workplane("XY").box(w, d, h, centered=(True,True,False)).translate((x,y,z))


def _xz(section, y, t):
    return cq.Workplane("XZ").polyline(section).close().extrude(t).translate((0, y+t/2, 0))


def _strut(x1, z1, x2, z2, width, y, t):
    dx, dz = x2-x1, z2-z1
    length = math.hypot(dx,dz)
    nx, nz = -dz/length*width/2, dx/length*width/2
    return _xz([(x1+nx,z1+nz),(x2+nx,z2+nz),(x2-nx,z2-nz),(x1-nx,z1-nz)], y,t)


def _foot():
    p = _box(-6,4.5,0,12,9,1.6).union(_box(-6,44.5,0,12,9,1.6))
    for x in (-11,-1):
        p = p.union(_box(x,24.5,0,2,34,1.6))
    for y in STATIONS:
        for x, s in ((-9,1),(-3,-1)):
            p = p.cut(_box(x,y,-.1,5,2.6,1.8))
            # Glue-side recess for the shoulder. The tang ends flush with the
            # deck and loads the foot rather than pulling against adhesive.
            p = p.cut(_box(x+s*2.75,y,-.1,.62,2.6,.85))
    # Rounded lay-in jacket guide. The tie can be threaded after bonding,
    # through a 3 mm bridge immediately above the cable's upper tangent.
    x,y = -9.8,24.
    p = p.union(_box(x,y,0,3.8,12,2))
    guide = _box(x,y,1.6,3.8,11.6,25.0)
    guide = guide.cut(_box(x,y,20.4,5,8,9).edges("|X").fillet(.85))
    guide = guide.cut(_box(x,y,17.7,5,3,1.6))
    opening = [(y-3.6,4.5),(y+3.6,4.5),(y+3.6,12),(y,15.6),(y-3.6,12)]
    guide = guide.cut(cq.Workplane("YZ").polyline(opening).close().extrude(5).translate((x-2.5,0,0)))
    return p.union(guide)


def _cheek(y, out):
    t = CHEEK_T
    # Open truss built broad-face down. Two independent cantilevers can
    # deflect in the layer plane while their shoulders cross the foot.
    p = _xz([(-11.25,6.75),(-.75,6.75),(3.5,4.95),(8.1,5.1),
             (8.1,3.1),(2.8,3.0),(-1.3,4.85),(-11.25,4.85)],y,t)
    for x,s in ((-9,1),(-3,-1)):
        # One solid locating leg, one sprung leg, and positive seating ledges.
        p = p.union(_xz([(x-s*2.25,0),(x-s*.80,0),(x-s*.80,6.0),
                         (x-s*2.25,6.0)],y,t))
        profile = [(x+s*1.40,0),(x+s*2.45,0),(x+s*2.96,.51),
                   (x+s*2.96,.64),(x+s*2.25,.64),(x+s*2.25,5.45),
                   (x+s*.88,5.45),(x+s*.88,.52)]
        p = p.union(_xz(profile,y,t))
        p = p.union(_box(x,y+out*.74,1.6,4.45,3.58,.85))
        # Keep the two legs independent below the shoulder into their root.
        p = p.cut(_box(x+s*.28,y,0,1.03,6,4.8))
    for a,b,c,d,w in ((-10.0,5.8,-5.5,25.0,1.85),
                      (-1.7,5.8,6.9,24.8,1.85),
                      (-5.6,24.5,1.8,12.1,1.6),
                      (-9.3,9.2,1.7,12.3,1.6)):
        p = p.union(_strut(a,b,c,d,w,y,t))
    # Through-slots receive the two prongs of the removable lower shelf.
    heel = _box(.3,y,23.9,15.0,t,5.1)
    for x in (-3,3):
        heel = heel.cut(_box(x,y,25.55,1.95,4,2.50))
    p = p.union(heel)
    # Insertion track opens below the first 4 mm of PCB height.
    fork = _box(9.1,y,3.1,5.4,t,5.74)
    fork = fork.cut(_box(9.2,y,5.20,1.95,4,5))
    p = p.union(fork)
    outer = 1.2 if out < 0 else 46.8
    # Above-PCB cap and aft side support build from the broad face; the outer
    # button grows into the side edge at 45 degrees in the print orientation.
    outer_tip = outer+out*.98
    y0 = y-out*t/2
    def bridge(x, dx, z, h):
        return _box(x,(outer_tip+y0)/2,z,dx,abs(outer_tip-y0),h)
    p = p.union(bridge(9.0,4.6,3.25,1.95))
    p = p.union(bridge(7.55,1.35,4.5,3.95))
    polygon = [(7.0,outer),(8.22,outer),(9.20,outer_tip),(7.0,outer_tip)]
    p = p.union(cq.Workplane("XY").polyline(polygon).close().extrude(3.2).translate((0,0,5.2)))
    return p


def _lower_clip(y, out):
    # Inboard common handle and two fork prongs inserted outboard through
    # through-slots. Their lower faces carry the board load onto the cheek.
    root = y-out*9.0
    p = _box(1,root,25.8,10.2,2.2,2)
    p = p.union(_box(7.0,root,25.8,7.7,3.4,2))
    for x, direction in ((-3,-1),(3,1)):
        tip = y+out*2.4
        p = p.union(_box(x,(tip+root)/2,25.8,1.45,abs(tip-root),2))
        # Stop face bears outside the cheek. Press both tips towards each
        # other, then draw the complete shelf inboard to release the PCB.
        side = x+direction*.725
        points = [(side-direction*.20,y+out*1.24),(side+direction*.78,y+out*1.24),
                  (side+direction*.78,y+out*1.52),(side,y+out*2.45),
                  (side-direction*.20,y+out*2.45)]
        p = p.union(cq.Workplane("XY").polyline(points).close().extrude(2).translate((0,0,25.8)))
    return p


def _echo_foot():
    # Both fits use this foot. Bond only the two short end lands. The long
    # suspended latch beams move in XY, across the deck surface.
    p = _box(0,-7.9,0,20,2.2,1.6).union(_box(0,7.9,0,20,2.2,1.6))
    p = p.union(_box(0,0,0,8.2,16.6,3.7))
    for x in (-3.3,3.3):
        p = p.union(_box(x,0,3.7,1.6,13,5.0))
    # Slots go horizontally through the insulating saddle, including its
    # center. Thread small ties in situ, with a complete 5 x 5 open lumen.
    for y in (-4,4):
        p = p.cut(_box(0,y,1.05,12,3,1.6))
    for s in (-1,1):
        for y in (-5.3,5.3):
            p = p.union(_box(s*5.45,y,0,3.5,2.2,1.6))
            p = p.union(_box(s*6.15,y,1.6,2.3,2.2,8.6))
            p = p.union(_box(s*6.15,math.copysign(6.8+0.55,y),1.6,2.3,1.10,9.55))
            p = p.union(_box(s*6.15,(y+math.copysign(7.35,y))/2,0,
                             2.3,abs(y-math.copysign(7.35,y))+1.1,1.6))
        # Open side-row exits face +/-Y; the hooks bear at the unpopulated ends.
        x = s*8.6
        p = p.union(_box(x,-1.6,0,1.6,12.7,1.6))
        leaf = [(7.8,1.6),(9.4,1.6),(9.4,13.85),(8.15,13.85),
                (6.95,12.65),(6.95,12.15),(7.8,12.15)]
        p = p.union(_xz([(s*a,z) for a,z in leaf],4.0,1.5))
        # End gussets bridge the load-bearing lip, clearing the PCB bottom.
        gusset = [(7.84,11.47),(7.84,12.18),(7.16,12.18),(7.16,12.15)]
        for y in (3.47,4.53):
            p = p.union(_xz([(s*a,z) for a,z in gusset],y,.44))
    return p.translate((-22,21,0))


def _aft_tie():
    p = _box(-35,21,0,4.2,8.0,4.2)
    return p.cut(_box(-35,21,1.2,5,3,1.6))


def _installed(wp):
    return wp.rotate((0,0,0),(1,0,0),180)


def _print(wp, side=0):
    if side:
        wp = wp.rotate((0,0,0),(1,0,0),90*side)
    b = wp.val().BoundingBox()
    return wp.translate((-(b.xmin+b.xmax)/2,-(b.ymin+b.ymax)/2,-b.zmin))


def parts(mode="shifter"):
    if mode not in MODES:
        raise ValueError("unknown Echo conditioner "+mode)
    shapes = {"sonar-foot":(_foot(),0), "sonar-echo-foot":(_echo_foot(),0),
              "sonar-aft-tie":(_aft_tie(),0)}
    for y,out,label in ((STATIONS[0],-1,"left"),(STATIONS[1],1,"right")):
        shapes["sonar-cheek-"+label] = (_cheek(y,out),out)
        shapes["sonar-retainer-"+label] = (_lower_clip(y,out),0)
    return {name:(_installed(p),_print(p,side)) for name,(p,side) in shapes.items()}


def routed_cable(controls, parked_controls, reserve, bend, radius):
    """Constant-length rounded polyline with one adjustable service-loop span."""
    def length(points):
        points = [cq.Vector(*p) for p in points]
        edges = [b-a for a,b in zip(points,points[1:])]
        total = sum(e.Length for e in edges)
        for a,b in zip(edges,edges[1:]):
            turn = math.acos(max(-1.0, min(1.0,a.normalized().dot(b.normalized()))))
            total -= bend * (2*math.tan(turn/2)-turn)
        return total
    target = length(parked_controls(reserve))
    lo,hi = 0.,2*reserve
    if not length(controls(lo))-.01 <= target <= length(controls(hi))+.01:
        raise ValueError("Service position exhausts the modeled cable loop")
    for _ in range(24):
        mid = (lo+hi)/2
        if length(controls(mid)) < target:
            lo = mid
        else:
            hi = mid
    pts = [cq.Vector(*p) for p in controls((lo+hi)/2)]
    curve = cq.Wire.makePolygon(pts).fillet(bend)
    if abs(curve.Length()-target) > .015:
        raise ValueError("Cable centerline length changed at a bend")
    return cq.Workplane(cq.Plane(origin=pts[0],normal=pts[1]-pts[0])).circle(radius).sweep(curve)


def service_route(mode="shifter", drop=0., forward=0.):
    """Installed flexible harness at a service position, mm down and forward.

    Release the detachable sensor-side tie before withdrawing the board.
    The guide and downstream termination remain at their installed datums.
    """
    if mode not in MODES:
        raise ValueError(mode)
    def controls(loop, dz, dx):
        points = [(-.2+dx,24,23.85+dz),(-3.7+dx,24,23.85+dz),
                  (-7.1,24,23.85),(-13.8,24,23.85),(-18.,27.,27.3),
                  (-28.-.55*loop,29.+.75*loop,27.3),
                  (-28.-.55*loop,13.25,27.3)]
        if mode == "shifter":
            points.extend([(-22.,15.85,27.3),(-22.,15.85,21.3)])
        else:
            points.extend([(-22.,10.5,27.3),(-22.,10.5,6.2),(-22.,14.5,6.2)])
        return points
    cable = routed_cable(lambda k:controls(k,drop,forward), lambda k:controls(k,0,0),
                         reserve=15., bend=2.0, radius=1.05)
    return _installed(cable)


def refs(mode="shifter"):
    if mode not in MODES:
        raise ValueError("unknown Echo conditioner "+mode)
    r = {"sonar-pcb":_box(PCB_X,PCB_Y,5.5,1.6,45,20),
         "sonar-crystal":_box(11.5,24,6.0,3,8.8,3.4),
         "sonar-header":_box(7.1,24,22.4,2.6,10.16,2.6),
         "sonar-rear-plug":_box(2.8,24,22.4,6,10.4,2.9)}
    for y,label in ((11,"left"),(37,"right")):
        r["sonar-can-"+label] = cq.Workplane("YZ").center(y,PCB_DEPTH).circle(8).extrude(12).translate((10,0,0))
    if mode == "shifter":
        r["echo-pcb"] = _box(-22,21,10.2,15,13,1.6)
        for s, label in ((-1,"left"),(1,"right")):
            r["echo-header-"+label] = _box(-22,21+s*5.15,11.8,12.7,2.54,2.5)
            r["echo-housings-"+label] = _box(-22,21+s*5.15,14.3,12.8,2.6,7.0)
    else:
        r["echo-insulated-divider"] = (cq.Workplane("XZ").center(-22,6.20)
                                       .circle(2.45).extrude(13).translate((0,27.5,0)))
    installed = {name:_installed(p) for name,p in r.items()}
    installed["sonar-harness-flexible"] = service_route(mode)
    return installed


def pads():
    # Unbroken rectangular lands; exclude all mortises, shoulders, moving
    # tongues, and the flexible Echo-side leaf roots from the adhesive mask.
    return [(-6,1.75,12,3.5),(-6,7.8,12,2.4),(-6,41.2,12,2.4),
            (-6,47.25,12,3.5),(-22,13.1,20,2.2),(-22,28.9,20,2.2),
            (-35,21,4.2,8)]
