"""Open rail clips for the bay-to-bay signal bundle. Deck right is negative CAD Y."""
import cadquery as cq

# Move the cable channel beyond the outer rail while keeping the bonding
# flange centered on the wood. The outboard lip retains terminated leads.
CHANNEL_OFFSET = 1.0

def parts():
    # Section is in (deck-right, depth below deck). Wide base bonds to the
    # starboard rail; the outboard C leaves space for pre-terminated wires.
    profile = [(50.6,0),(57.1,0),(59.4,2.3),(59.4,5.5),(58.5,6.4),
               (57.65,6.4),(57.65,5.6),(58.45,4.8),(58.45,2.6),
               (57.95,2.1),(55.5,2.1),(54.95,2.65),(54.95,4.8),
               (55.75,5.6),(55.75,6.4),(54.95,6.4),(53.75,5.2),
               (53.75,2.8),(52.55,1.6),(50.6,1.6)]
    clip = cq.Workplane("YZ").polyline(profile).close().extrude(11).translate((0,CHANNEL_OFFSET,0))
    # Permanent bonding flange also stabilizes the part on the print bed.
    flange = cq.Workplane("XY").center(5.5,54).rect(20,12).extrude(0.8)
    clip = clip.union(flange)
    return {f"rail-wire-clip-{label}": (clip.rotate((0,0,0),(1,0,0),180).translate((x-5.5,0,0)), clip)
            for label,x in (("front",40),("aft",-40))}


def refs():
    # Only the constrained span is modeled. Free ends follow the fitted harness.
    return {"rail-signal-bundle": cq.Workplane(obj=cq.Solid.makeCylinder(
        1.25,84,cq.Vector(-42,-56.8-CHANNEL_OFFSET,-3.6),cq.Vector(1,0,0)))}
