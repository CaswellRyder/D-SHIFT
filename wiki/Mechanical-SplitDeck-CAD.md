# Mechanical: Split-Deck CAD

The electronics hang under the blimp's balsa deck in a printed kit we called the
**Split-Deck mount**. It holds the Pi, camera, XIAO, BNO055, HC-SR04 and battery
without a single screw: boards snap into carriers, carriers sit on glue bases, and
everything can be pulled for service without cutting a bond. The whole kit is
generated from Python with CadQuery, sliced in PrusaSlicer, and checked for
collisions, clearances and printability by scripts that ship with it.

Source: `mechanical/splitdeck-mount/` (`splitdeck.py`, `frame.py`, `front.py`,
`aft.py`, `cameras.py`, `dual_sonar.py`, `guide.py`, `harness.py`, `printing.py`,
`toolpath_checks.py`, `views.py`, `airframe.json`, `cad-checks.json`,
`dual-sonar-checks.json`).

![Mount overview](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/mechanical/splitdeck-mount/mount-overview.png)

## Coordinate frame

All CAD numbers are deck millimetres measured from the black lift fan center:

- **X** forward, **Y** right, **Z** up.
- `Z = 0` is the underside of the deck; `+6 mm` is its nominal top.
- The exported STEP uses a right-handed `(X, -Y, Z)`.

The airframe as modeled: 114.3 mm full outside platform width, 44.45 mm from floor to
panel underside, clear bays of about 108 x 101 mm forward and 98 x 101 mm aft
(measured from photos, so check your own airframe first).

## Layouts

The kit supports two camera layouts. Pick one before bonding anything, because the
Pi and Echo bases move between them.

| Layout | Camera | Ribbon | Lens position (deck mm) | Installed PETG | Floor gap |
| --- | --- | --- | --- | --- | --- |
| **D0** | Deck cantilever, level wedge | stock 45 mm | (188.50, -16.00, -20.50) | 28.86 g | 13.85 mm |
| **D15** | Deck cantilever, 15 degree down wedge | stock 45 mm | (188.35, -16.00, -21.66) | 28.89 g | 13.85 mm |
| **E0** | Nose pad, twin rail guides | 150 mm | (282.00, 0.00, -16.00) | 29.71 g | 13.96 mm |

All three keep 3.46 mm outside the 53 mm (R53) keep-out around the lift fan and
2.40 mm between the Pi PCB and the crossbar. The ribbon bend radius is 5.25 mm on the
centerline, and both routes use the full nominal ribbon length so the contacts carry
no tension.

### Shared datums

| Item | Position (deck mm) |
| --- | --- |
| Pi board center | (119, -16, -12.8) for D; (119, 0, -12.8) for E |
| XIAO datum | (-72, 32, -9) |
| BNO055 center | (-72, -24, -8) |
| Forward sonar face midpoint | (184, 24, -15.5) |
| Echo shifter | (132, 24, -8) for D; (132, 32, -8) for E |
| Capture funnel datum (camera survey) | (275, 0, 92) |

The camera mount files in `configs/` are the lens position minus the funnel datum,
in metres: `[-0.0865, -0.016, -0.1125]` for D level and `[0.007, 0, -0.108]` for E
level. See [[Vision and Models|Vision-and-Models]].

![Split-Deck D and E orthographic projections](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/mechanical/splitdeck-mount/orthographic-views.png)

## Parts

| Group | Parts | Notes |
| --- | --- | --- |
| Pi | `pi-glue-base`, `pi-cassette`, `pi-slide-latch`, `pi-sd-end-retainer`, `pi-csi-end-retainer` | Board sits component side down, CSI forward, microSD aft. Press the spring, slide 5 mm aft and lower 3.5 mm to remove. |
| Camera | `camera-head-shoe`, `camera-deck-cantilever`, `camera-wedge-0`, `camera-wedge-15`, `camera-crossbar-guide` | Removable shoe shared by both layouts; wedges swap by sliding out to vehicle left. |
| Camera (E only) | `camera-nose-pad-mount`, `camera-rail-guide-1/2`, `camera-snap-keeper-1/2` | Guides snap onto the twin nose rails; keepers release by spreading, sliding 6 mm forward and lifting 5 mm. |
| Forward sonar | `sonar-hanger-inboard/outboard`, `sonar-lower-key-inboard/outboard`, `echo-foot` | Cans point forward into the funnel; lead exits aft under the crossbar. |
| Aft electronics | `xiao-aft-cradle`, `bno055-qt-cradle` | XIAO USB-C points right; BNO055 chip down, STEMMA socket forward. |
| Battery | `battery-trim-left-rail`, `battery-trim-right-rail`, `battery-trim-sled` | Sled with spring paddle and five detents. |
| Wiring | `rail-wire-clip-front`, `rail-wire-clip-aft` | Open clips on the right outside rail for the inter-bay signal bundle. |

### Dual HC-SR04 options

`dual_sonar.py` adds two optional sonar positions on top of the forward one:

| Option | Layouts | Parts | Key numbers |
| --- | --- | --- | --- |
| Aft downward | D and E | `sonar-aft-down-cradle`, `echo-foot-aft` | Sonar at (-115, 0); can face at Z -29.6 mm; 16 mm PCB standoff; 14.85 mm floor gap; 3.794 g PETG; aft echo foot at (-115, -39, -8) |
| Left forward | E only | `sonar-left-hanger-inboard/outboard`, `sonar-left-lower-key-inboard/outboard` | 16.05 mm floor gap; 2.407 g PETG; no interferences |

`dual-sonar-checks.json` records `screwless_verified: true` and `screw_count: 0`.

![Dual-sonar aft cradle, underside plan, and 23-part build plate](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/mechanical/splitdeck-mount/dual-sonar-preview.png)

The forward sonar and camera are close together. The 98.6 x 81.1 degree camera
frustum clears the sonar in all three layouts, and the stock D camera clears both
+/-15 degree sonar cones. In layout E the nose camera hardware sits inside the sonar
cones, so treat that sonar as a diagnostic and check its reading against an empty
funnel first.

### BNO055 cradle

The cradle holds a bare Adafruit BNO055 Rev D on a round pilot, a relieved pilot and
an orientation key, closed by two catches. To plug or unplug the STEMMA QT lead,
release the catches, lower the board 7 mm and shift it 11 mm toward vehicle left.

**Bring a longer IMU lead.** The modeled route from the forward STEMMA QT socket to the
XIAO terminals is 79.1 to 84.2 mm. With 15 mm for handling, the lead must have at
least **99.2 mm** of usable wire. A 56 mm lead is too short.

![Split D aft bay BNO055 and XIAO underside layout](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/mechanical/splitdeck-mount/bno055-split-d-underside.png)

### Battery trim sled

| Detent | X (mm) |
| --- | --- |
| 1 (rearmost) | -141.5 |
| 2 | -136.5 |
| 3 (start here) | -131.5 |
| 4 | -126.5 |
| 5 | -120.0 |

The trim study in `cad-checks.json` moves the real sled with a 62 g pack through
every detent (70.37 g of moving mass). Divide the listed first-moment change (g mm)
by your measured all-up mass (g) to get the fore/aft center of gravity shift in mm.
At the rearmost detent the pack overhangs the aft panel by 9.0 mm.

## Checks

`splitdeck.py` writes the reports as it builds:

- **`cad-checks.json`:** installed collisions, clearances, service paths for every
  layout, and the battery trim sweep.
- **`dual-sonar-checks.json`:** the extra sonar options, retention overlaps, service
  drop (12 mm down, 2.85 mm minimum floor gap during removal) and plate hashes.
- **`toolpath_checks.py`:** slices both plates and measures the longest unsupported
  perimeter span per object, including bridge infill.

| Plate | Parts | Footprint | PETG mass | Longest unsupported span | Warnings |
| --- | --- | --- | --- | --- | --- |
| `splitdeck-dual-sonar-print-set.3mf` | 23 | 198.5 x 172.4 mm | 32.66 g | 2.924 mm | 0 |
| `splitdeck-dual-sonar-alternates.3mf` | 10 | 141.8 x 69.7 mm | 9.14 g | 1.780 mm | 0 |

![First-layer slicer toolpath inspection at Z = 0.20 mm](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/mechanical/splitdeck-mount/first-layer-plate.png)

The CAD checks cover geometry and toolpaths only. Snap force, wood deflection, glue
strength, acoustic behavior and loaded balance still need the bench test below.

## Printing

| Setting | Value |
| --- | --- |
| Material | PETG (PLA also works; masses listed for both) |
| Nozzle | 0.4 mm |
| Layer height | 0.20 mm |
| Perimeters | 3 |
| Infill | 20% |
| Supports | Off |
| Brim | None |
| Slicer | PrusaSlicer 2.9.7 |
| Bed | Sliced against a 220 x 220 mm bed, so both plates fit a Prusa Core One |

Use the supplied part orientations. The adhesion feet are permanent and counted in
the masses. Inspect the first layer and test each small latch before fitting a
board. The mass ledger uses solid B-rep volume times 1.27 g/cm^3 (PETG) or
1.24 g/cm^3 (PLA); real mass depends on infill and filament.

## Install and service

Before printing, print both pages of `fit-template.pdf` at 100% on US Letter, check
the 50 mm bars, and lay it against the airframe. Then:

1. **Pi cassette.** Fit the board, retainers and latch. Leave enough slack in the power
   and GPIO leads to make the 5 mm slide and 3.5 mm drop with them attached.
2. **Camera shoe.** Tape the rigid camera head into the shoe with removable tape, keeping
   tape off the flex and lens. Start with the level wedge.
3. **HC-SR04 and Echo shifter.** Seat the PCB in its hangers and fit both keys. Check the
   logic-side Echo voltage before connecting the Pi.
4. **XIAO and BNO055.** Snap the XIAO in with USB-C to the right (0.30 mm nominal
   clearance over the CAD plug). Seat the BNO055 chip down, plug forward.
5. **Battery and wires.** Bond the rails with the locking rack toward vehicle left,
   strap the pack across the deck with leads right, start at detent 3, and route the
   signal bundle around the right outside edge through the two clips.
6. **Bond last.** Test the adhesive on spare balsa first. Bond only the stationary glue
   lands, keep glue off every snap, latch and cable opening, and leave the nose-rail
   guides unglued. Re-check clearances through the full trim range after curing.

**Bench test with propulsion disabled.** Cycle every catch and plug with the harness
installed, check the loaded floor gap including the lowest loose wire, compare
empty-funnel sonar readings with a balloon held at the lip, weigh the installation,
and trim the suspended vehicle with the battery sled.

## Regenerate

Requires Python 3.11, CadQuery 2.8.0, PrusaSlicer 2.9.7, NumPy, trimesh, Shapely 2,
Matplotlib, VTK and Pillow.

```sh
cd mechanical/splitdeck-mount
python splitdeck.py --out ./build --slicer "/path/to/PrusaSlicer"
```

## Related pages

- [[Hardware and Wiring|Hardware-and-Wiring]] for what plugs into each board.
- [[Deployment and Operations|Deployment-and-Operations]] for assembly order on flight
  day.
