# Split-Deck mount

![Split-Deck mounting kit overview](mount-overview.png)

Print **splitdeck-dual-sonar-print-set.3mf** for the stock 45 mm camera layout (D) with dual HC-SR04 mounting. It includes the level camera wedge, snap-in board carriers, dual-sonar hangers/keys and top battery sled. **splitdeck-dual-sonar-alternates.3mf** holds the additional pieces for the 150 mm nose camera (E) and the optional 15° down wedge for D. Both layouts share the removable camera shoe. Choose the layout before bonding the Pi and Echo bases.

**Bring a longer IMU lead.** The modeled route from the plugged forward STEMMA QT socket to the four XIAO terminals measures 79.1–84.2 mm. Allowing 15 mm for handling requires at least **99.2 mm of usable wire**, measured between terminations. The reported 56 mm lead falls short. You also need two soft battery straps that fit the 1.7 × 8.3 mm slots, removable camera-head tape, suitable balsa-to-filament adhesive and the actual fitted plugs.

## Check the airframe first

Print both pages of **fit-template.pdf** at 100% / Actual Size on US Letter. Measure each 50 mm bar. The drawings show a top view through the deck. Align the nose, vehicle-right edge and three registration crosses each time you position the sheet. For the battery rails, lay sheet 2 print-side up on top of the aft panel. For every underside mount, place the printed face against the underside of the wood and read through the back. Both signal clips go on the vehicle’s right rail. Filled faces show D and dashed outlines show the changes for E. The battery rails are on the top of the aft panel. The drawing also shows rail clip contacts.

The supplied **114.3 mm** is the full outside platform width. The **44.45 mm** dimension is floor to panel underside. The photo-derived clear bays are approximately 108 × 101 mm forward and 98 × 101 mm aft. Measure both panels, the crossbar lower face, the rail sections and the loaded floor gap before bonding. Use the actual plugged hardware for the first fit.

## Install and service

1. **Front Pi cassette.** Remove the red Pi case. Set the board onto the pilots, component and GPIO side down, CSI forward, USB/HDMI left and microSD aft. Fit the two short-end retainers and the spring latch. Seat the cassette on the glue base. The open side takes pre-terminated leads. Fit the photographed headers and your actual low-profile plugs before marking the base. Open the CSI latch and free the ribbon before sliding the Pi. Press the spring, slide the cassette 5 mm aft and lower it 3.5 mm. Leave slack to make that motion with the power and GPIO leads attached. Support the airframe for GPIO service. With the cassette released, a full socket pull leaves only 4.46 mm to the nominal floor.
2. **Separate camera shoe.** Locate the rigid head in the shoe with thin removable tape behind the head. Keep tape off the flex and optical opening. For D, feed the free Pi end through the crossbar guide before closing the CSI latch. Slide the selected wedge into the cantilever and seat the shoe. The level wedge is the starting orientation. To change it, disconnect the ribbon, remove the shoe, release the detent at the rear notch and slide the wedge toward vehicle left. For E, move the Pi and Echo to their dashed footprints, use the nose-pad mount, and snap the two guides onto the twin rails with the ribbon inside their removable keepers. To release either keeper, spread its side fingers, slide the cap 6 mm forward, lift it 5 mm and move it left clear of the ribbon. Select a camera-compatible long ribbon assembly with the correct connector type and contacts. A stock flex camera may require a matching extension adapter. Include that adapter in the physical dry fit if used.
3. **HC-SR04 and Echo level shifter.** Point the twin cans forward. Seat the PCB in its two hangers and fit both lower keys. Its four-pin lead exits aft beneath the crossbar. Install the 15 × 13 mm Echo shifter in its own open foot. Keep the can openings and crystal clear. For removal, support the board, unplug the rear lead, release both keys, lower the board 4 mm and withdraw it forward. On E, first move the loose ribbon aside. After the 4 mm drop, move 3 mm forward and 16 mm toward vehicle right, then withdraw forward to clear the first nose-rail guide. Verify the shifter connection and the logic-side Echo voltage before connecting the Pi GPIO.
4. **Aft XIAO and BNO055.** Snap the XIAO into its carrier with USB-C pointing right, headers open underneath and both banks accessible. The CAD USB plug is 16 × 25 × 12 mm with 8 mm of outward pull and **0.30 mm** nominal overhead clearance. Compare your plug and solder heights with the model. Unplug the USB and harnesses, flex the opposite corner catches and lower the XIAO 4 mm for service. Use the bare Adafruit BNO055 Rev D, its chip facing down and its plugged JST-SH end pointing forward. Seat the round pilot, relieved pilot and orientation key, then close both catches. To plug or unplug with full finger room, release the catches, lower the IMU 7 mm, shift it 11 mm toward vehicle **left**, connect it and reverse the motion. Leave working slack. The carrier gives 12 mm end relief on both ends. The installed forward socket borders the lift guard, which limits straight pull while seated.
5. **Battery and wires.** Align both rails on top of the aft panel with the locking rack toward vehicle left. Use the empty sled to set their spacing, then remove it while bonding. Keep adhesive clear of the tracks and detents. Strap the pack across the deck, leads right. Start at X = −131.5 mm. Press the spring paddle outward, slide the sled, then release it into a detent. The five indexed centers are -141.5, -136.5, -131.5, -126.5, -120 mm. At the rearmost stop the nominal pack overhangs the aft panel by 9.0 mm. Check positive retention at each chosen position. The sled raises the nominal pack bottom to Z = +11.35 mm. Route the small inter-bay signal bundle around the **right outside edge** using the two open clips. Their modeled jacket is 2.5 mm diameter. Restrain its midpoint against the outside rail with tape, then check the actual inner edge against the 53 mm keep-out plus 2.5 mm. Restrain fan and battery leads separately at the frame. Use the open sides to lay in attached harnesses and leave enough free wire to remove each board.
6. **Bond after the dry fit.** Test the adhesive on spare balsa and the chosen print material. Remove the electronics and bond only the stationary glue lands. Keep adhesive away from the battery, snap features, cassette, camera shoe and openings for wiring. Leave both snap-on nose-rail guides and their removable ribbon keepers unglued. Allow the adhesive to cure, refit the electronics and repeat the loaded clearance checks through the full battery trim range.

## Nominal CAD and simulation

![Split-Deck D and E orthographic projections](orthographic-views.png)

![Split D aft bay BNO055 and XIAO placement](bno055-split-d-underside.png)

Coordinates are deck millimetres from the black lift fan center, X forward, Y right and Z up. Z = 0 is the underside of the deck and +6 mm is its nominal top. The right-handed STEP uses (X, −Y, Z). The Pi board center is (119, −16, −12.8) for D and (119, 0, −12.8) for E. XIAO datum (−72, 32, −9), BNO055 center (−72, −24, −8) and sonar face midpoint (184, 24, −15.5) are common. The shifter moves from (132, 24, −8) to (132, 32, −8).

| Layout | Lens in deck mm | Installed PETG | Floor gap | Gap outside R53 | PCB to crossbar | Ribbon path |
|---|---|---:|---:|---:|---:|---:|
| D0 | (188.50, -16.00, -20.50) | 28.86 g | 13.85 mm | 3.46 mm | 2.40 mm | 45.00 mm |
| D15 | (188.35, -16.00, -21.66) | 28.89 g | 13.85 mm | 3.46 mm | 2.40 mm | 45.00 mm |
| E0 | (282.00, 0.00, -16.00) | 29.71 g | 13.96 mm | 3.46 mm | 2.40 mm | 150.00 mm |

The camera ribbon has a nominal 5.25 mm centerline bend radius. Both routes use the full nominal ribbon length outside the CSI connector (45 mm for D and 150 mm for E). Seat the connector and check the free length from the CSI exit to the camera neck with the ribbon resting in its guides. The contacts should carry no tension. The 98.6° × 81.1° camera frustum clears the sonar in all three configurations. The stock camera clears both modeled ±15° sonar cones. The 150 mm nose build places its own camera hardware inside those cones, so use that sonar for diagnostics and check it against an empty funnel. Both builds also have fixed nose or riser structure in the nominal acoustic cones. D has fixed structure in the camera frustum. The earlier matched flight simulations used preliminary mount masses and produced zero scored releases in 50 fitted-layout episodes. The pack is centered laterally on this sled. The earlier dynamic mass and inertia estimates used a lighter preliminary battery mount. The static trim sweep in cad-checks.json moves the actual CAD sled and a 62 g pack through every detent. To estimate the resulting fore/aft center-of-gravity shift in mm, divide the listed first-moment change (g·mm) by your measured all-up mass (g). Start at the center mark and trim the suspended craft.

For the level camera survey, the study used funnel datum (275, 0, 92) mm. Subtract the measured funnel datum from the lens point and divide by 1000 to get translation in metres in this deck frame. This gives [−0.0865, −0.0160, −0.1125] for D level and [+0.0070, 0, −0.1080] for E level. Verify the installed pitch, sign and lever arm before marking any camera transform calibrated. Check BNO055 axis signs with known right yaw, pitch and roll motions using the firmware configuration that will be used at the bench.

**Physical test.** With propulsion disabled, cycle each catch and plug with the full harness installed. Check the fully loaded gap to the floor and guard with the craft resting on its feet, including the lowest loose wire. Compare empty-funnel sonar readings with a balloon held at the lip, and check the camera view of a goal in both conditions. Weigh the completed installation, slide the strapped battery to trim the suspended vehicle and inspect the glue joints for movement. The CAD checks cover modeled geometry and the sliced toolpaths. Snap force, wood deflection, glue strength, acoustic behavior and loaded balance require this bench test.

## Print and inspect

![Dual-sonar aft cradle and 23-part plate layout](dual-sonar-preview.png)

![First-layer toolpath verification at Z = 0.20 mm](first-layer-plate.png)

Use the supplied orientations, PETG, a 0.4 mm nozzle, 0.20 mm layers, three perimeters, 20% infill and supports off. The two 3MFs contain separate millimetre meshes with stock build-plate positions. Select the profile for your own printer and material. All modeled adhesion feet are permanent and included in the installed masses. Inspect the first layer and test each small latch before installing a board.

| Sliced plate | Parts | Longest perimeter span | Including bridge infill | Loose-extrusion warnings | Low-adhesion warnings |
|---|---:|---:|---:|---:|---:|
| splitdeck-dual-sonar-print-set.3mf | 23 | 2.924 mm | 2.924 mm | 0 | 0 |
| splitdeck-dual-sonar-alternates.3mf | 10 | 1.780 mm | 1.780 mm | 0 | 0 |

Running `splitdeck.py` or `dual_sonar.py` can also regenerate full color STEP assemblies (`splitdeck-mount.step` for D and `splitdeck-E.step` for E) containing the installed printed parts, nominal devices, cable routing and airframe references (omitted from Git to keep repository size small). Free lead ends and overmolds are fit proxies. In **cad-checks.json** and **dual-sonar-checks.json**, each layout includes installed collisions, clearance and service measurements. The slice pass also checks bridge infill. The per-object perimeter reports use the preceding layer's mesh section plus 0.20 mm lateral support and measure the longest contiguous unsupported span and individual move.

## Printed mass ledger

Full-solid B-rep volume times 1.27 g/cm³ PETG or 1.24 g/cm³ PLA. Includes fixed glue lands. Electronics, straps, adhesive and wire are extra. Infill, extrusion settings and the actual filament change the measured mass.

| Part | Volume cm³ | PETG g | PLA g | Plate |
|---|---:|---:|---:|---|
| battery-trim-left-rail | 1.26722 | 1.6094 | 1.5714 | Default |
| battery-trim-right-rail | 0.86585 | 1.0996 | 1.0737 | Default |
| battery-trim-sled | 6.58999 | 8.3693 | 8.1716 | Default |
| bno055-qt-cradle | 1.05784 | 1.3435 | 1.3117 | Default |
| camera-crossbar-guide | 0.42784 | 0.5434 | 0.5305 | Default |
| camera-deck-cantilever | 3.31562 | 4.2108 | 4.1114 | Default |
| camera-head-shoe | 0.23567 | 0.2993 | 0.2922 | Default |
| camera-nose-pad-mount | 1.43336 | 1.8204 | 1.7774 | Alternates |
| camera-rail-guide-1 | 1.14581 | 1.4552 | 1.4208 | Alternates |
| camera-rail-guide-2 | 1.14581 | 1.4552 | 1.4208 | Alternates |
| camera-snap-keeper-1 | 0.55915 | 0.7101 | 0.6933 | Alternates |
| camera-snap-keeper-2 | 0.55915 | 0.7101 | 0.6933 | Alternates |
| camera-wedge-0 | 0.43465 | 0.5520 | 0.5390 | Default |
| camera-wedge-15 | 0.45562 | 0.5786 | 0.5650 | Alternates |
| echo-foot | 0.39371 | 0.5000 | 0.4882 | Default |
| pi-cassette | 1.02925 | 1.3071 | 1.2763 | Default |
| pi-csi-end-retainer | 0.33169 | 0.4212 | 0.4113 | Default |
| pi-glue-base | 3.19999 | 4.0640 | 3.9680 | Default |
| pi-sd-end-retainer | 0.33169 | 0.4212 | 0.4113 | Default |
| pi-slide-latch | 0.06539 | 0.0830 | 0.0811 | Default |
| rail-wire-clip-aft | 0.40954 | 0.5201 | 0.5078 | Default |
| rail-wire-clip-front | 0.40954 | 0.5201 | 0.5078 | Default |
| sonar-hanger-inboard | 0.76970 | 0.9775 | 0.9544 | Default |
| sonar-hanger-outboard | 0.76970 | 0.9775 | 0.9544 | Default |
| sonar-lower-key-inboard | 0.17796 | 0.2260 | 0.2207 | Default |
| sonar-lower-key-outboard | 0.17796 | 0.2260 | 0.2207 | Default |
| xiao-aft-cradle | 0.46519 | 0.5908 | 0.5768 | Default |

## Regenerate

Use Python 3.11, CadQuery 2.8.0, PrusaSlicer 2.9.7, NumPy, trimesh and its polygon/3MF dependencies, Shapely 2, Matplotlib, VTK and Pillow. Run this command from the extracted kit directory.

```sh
python splitdeck.py --out ./build --slicer "/path/to/PrusaSlicer"
```

Airframe and optical datums come from the project positioning study in `output/positioning-study-20261206/sim3d/`. Board geometry is based on the [Pi mechanical drawing](https://datasheets.raspberrypi.com/rpizero2/raspberry-pi-zero-2-w-mechanical-drawing.pdf), [Seeed XIAO drawings](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/), [Adafruit BNO055 board files](https://learn.adafruit.com/adafruit-bno055-absolute-orientation-sensor/downloads) and [Frank-S01 camera drawing](https://cdn.shopify.com/s/files/1/0174/1800/files/120_version_Frank-S01-V1.0.pdf?v=1637837925).
