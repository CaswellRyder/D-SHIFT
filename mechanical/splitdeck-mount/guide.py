"""Produce the bench handoff from the same dimensions and checks as the print files."""
from pathlib import Path


def write_guide(out, data):
    states = data["states"]
    default = states["D0"]
    aft = default["aft_service"]
    battery = aft["battery"]
    imu = aft["bno055"]
    guide = default["camera_service"]
    usb = aft["xiao"]
    stations = ", ".join(f"{x:g}" for x in battery["trim_index_deck_x_mm"])
    route = imu["route_pin_lengths_mm"]
    paragraphs = [f"""# Split-Deck mount

Print **splitdeck-print-set.3mf** for the stock 45 mm camera layout (D). It includes the level camera wedge, snap-in board carriers and top battery sled. **splitdeck-alternates.3mf** holds the additional pieces for the 150 mm nose camera (E) and the optional 15° down wedge for D. Both layouts share the removable camera shoe. Choose the layout before bonding the Pi and Echo bases.

**Bring a longer IMU lead.** The modeled route from the plugged forward STEMMA QT socket to the four XIAO terminals measures {min(route.values()):.1f}–{max(route.values()):.1f} mm. Allowing {imu['wire_working_slack_mm']:g} mm for handling requires at least **{imu['minimum_wire_free_length_mm']:.1f} mm of usable wire**, measured between terminations. The reported 56 mm lead falls short. You also need two soft battery straps that fit the {battery['strap_slots_mm'][0]:g} × {battery['strap_slots_mm'][1]:g} mm slots, removable camera-head tape, suitable balsa-to-filament adhesive and the actual fitted plugs.

## Check the airframe first

Print both pages of **fit-template.pdf** at 100% / Actual Size on US Letter. Measure each 50 mm bar. The drawings show a top view through the deck. Align the nose, vehicle-right edge and three registration crosses each time you position the sheet. For the battery rails, lay sheet 2 print-side up on top of the aft panel. For every underside mount, place the printed face against the underside of the wood and read through the back. Both signal clips go on the vehicle’s right rail. Filled faces show D and dashed outlines show the changes for E. The battery rails are on the top of the aft panel. The drawing also shows rail clip contacts.

The supplied **114.3 mm** is the full outside platform width. The **44.45 mm** dimension is floor to panel underside. The photo-derived clear bays are approximately 108 × 101 mm forward and 98 × 101 mm aft. Measure both panels, the crossbar lower face, the rail sections and the loaded floor gap before bonding. Use the actual plugged hardware for the first fit.

## Install and service

1. **Front Pi cassette.** Remove the red Pi case. Set the board onto the pilots, component and GPIO side down, CSI forward, USB/HDMI left and microSD aft. Fit the two short-end retainers and the spring latch. Seat the cassette on the glue base. The open side takes pre-terminated leads. Fit the photographed headers and your actual low-profile plugs before marking the base. Open the CSI latch and free the ribbon before sliding the Pi. Press the spring, slide the cassette 5 mm aft and lower it 3.5 mm. Leave slack to make that motion with the power and GPIO leads attached. Support the airframe for GPIO service. With the cassette released, a full socket pull leaves only 4.46 mm to the nominal floor.
2. **Separate camera shoe.** Locate the rigid head in the shoe with thin removable tape behind the head. Keep tape off the flex and optical opening. For D, feed the free Pi end through the crossbar guide before closing the CSI latch. Slide the selected wedge into the cantilever and seat the shoe. The level wedge is the starting orientation. To change it, disconnect the ribbon, remove the shoe, release the detent at the rear notch and slide the wedge toward vehicle left. For E, move the Pi and Echo to their dashed footprints, use the nose-pad mount, and snap the two guides onto the twin rails with the ribbon inside their removable keepers. To release either keeper, spread its side fingers, slide the cap 6 mm forward, lift it 5 mm and move it left clear of the ribbon. Select a camera-compatible long ribbon assembly with the correct connector type and contacts. A stock flex camera may require a matching extension adapter. Include that adapter in the physical dry fit if used.
3. **HC-SR04 and Echo level shifter.** Point the twin cans forward. Seat the PCB in its two hangers and fit both lower keys. Its four-pin lead exits aft beneath the crossbar. Install the 15 × 13 mm Echo shifter in its own open foot. Keep the can openings and crystal clear. For removal, support the board, unplug the rear lead, release both keys, lower the board 4 mm and withdraw it forward. On E, first move the loose ribbon aside. After the 4 mm drop, move 3 mm forward and 16 mm toward vehicle right, then withdraw forward to clear the first nose-rail guide. Verify the shifter connection and the logic-side Echo voltage before connecting the Pi GPIO.
4. **Aft XIAO and BNO055.** Snap the XIAO into its carrier with USB-C pointing right, headers open underneath and both banks accessible. The CAD USB plug is 16 × 25 × 12 mm with {usb['usb_pull_mm']:g} mm of outward pull and **{usb['usb_deck_gap_mm']:.2f} mm** nominal overhead clearance. Compare your plug and solder heights with the model. Unplug the USB and harnesses, flex the opposite corner catches and lower the XIAO 4 mm for service. Use the bare Adafruit BNO055 Rev D, its chip facing down and its plugged JST-SH end pointing forward. Seat the round pilot, relieved pilot and orientation key, then close both catches. To plug or unplug with full finger room, release the catches, lower the IMU 7 mm, shift it 11 mm toward vehicle **left**, connect it and reverse the motion. Leave working slack. The carrier gives 12 mm end relief on both ends. The installed forward socket borders the lift guard, which limits straight pull while seated.
5. **Battery and wires.** Align both rails on top of the aft panel with the locking rack toward vehicle left. Use the empty sled to set their spacing, then remove it while bonding. Keep adhesive clear of the tracks and detents. Strap the pack across the deck, leads right. Start at X = −131.5 mm. Press the spring paddle outward, slide the sled, then release it into a detent. The five indexed centers are {stations} mm. At the rearmost stop the nominal pack overhangs the aft panel by {battery['rear_pack_overhang_mm']:.1f} mm. Check positive retention at each chosen position. The sled raises the nominal pack bottom to Z = +{battery['pack_bottom_z_mm']:.2f} mm. Route the small inter-bay signal bundle around the **right outside edge** using the two open clips. Their modeled jacket is 2.5 mm diameter. Restrain its midpoint against the outside rail with tape, then check the actual inner edge against the 53 mm keep-out plus 2.5 mm. Restrain fan and battery leads separately at the frame. Use the open sides to lay in attached harnesses and leave enough free wire to remove each board.
6. **Bond after the dry fit.** Test the adhesive on spare balsa and the chosen print material. Remove the electronics and bond only the stationary glue lands. Keep adhesive away from the battery, snap features, cassette, camera shoe and openings for wiring. Leave both snap-on nose-rail guides and their removable ribbon keepers unglued. Allow the adhesive to cure, refit the electronics and repeat the loaded clearance checks through the full battery trim range.

## Nominal CAD and simulation

Coordinates are deck millimetres from the black lift fan center, X forward, Y right and Z up. Z = 0 is the underside of the deck and +6 mm is its nominal top. The right-handed STEP uses (X, −Y, Z). The Pi board center is (119, −16, −12.8) for D and (119, 0, −12.8) for E. XIAO datum (−72, 32, −9), BNO055 center (−72, −24, −8) and sonar face midpoint (184, 24, −15.5) are common. The shifter moves from (132, 24, −8) to (132, 32, −8).

| Layout | Lens in deck mm | Installed PETG | Floor gap | Gap outside R53 | PCB to crossbar | Ribbon path |
|---|---|---:|---:|---:|---:|---:|"""]
    for label, state in states.items():
        coords = ", ".join(f"{n:.2f}" for n in state["lens_deck_mm"])
        ribbon = state["camera_service"]["ribbon"]
        paragraphs.append(f"| {label} | ({coords}) | {state['print_petg_g']:.2f} g | "
                          f"{state['floor_gap_mm']:.2f} mm | {state['r53_margin_mm']:.2f} mm | "
                          f"{state['sonar_pcb_crossbar_mm']:.2f} mm | {ribbon['arc_length_mm']:.2f} mm |")
    paragraphs.append(f"""
The camera ribbon has a nominal {guide['ribbon']['centerline_radius_mm']:.2f} mm centerline bend radius. Both routes use the full nominal ribbon length outside the CSI connector (45 mm for D and 150 mm for E). Seat the connector and check the free length from the CSI exit to the camera neck with the ribbon resting in its guides. The contacts should carry no tension. The 98.6° × 81.1° camera frustum clears the sonar in all three configurations. The stock camera clears both modeled ±15° sonar cones. The 150 mm nose build places its own camera hardware inside those cones, so use that sonar for diagnostics and check it against an empty funnel. Both builds also have fixed nose or riser structure in the nominal acoustic cones. D has fixed structure in the camera frustum. The earlier matched flight simulations used preliminary mount masses and produced zero scored releases in 50 fitted-layout episodes. The pack is centered laterally on this sled. The earlier dynamic mass and inertia estimates used a lighter preliminary battery mount. The static trim sweep in cad-checks.json moves the actual CAD sled and a 62 g pack through every detent. To estimate the resulting fore/aft center-of-gravity shift in mm, divide the listed first-moment change (g·mm) by your measured all-up mass (g). Start at the center mark and trim the suspended craft.

For the level camera survey, the study used funnel datum (275, 0, 92) mm. Subtract the measured funnel datum from the lens point and divide by 1000 to get translation in metres in this deck frame. This gives [−0.0865, −0.0160, −0.1125] for D level and [+0.0070, 0, −0.1080] for E level. Verify the installed pitch, sign and lever arm before marking any camera transform calibrated. Check BNO055 axis signs with known right yaw, pitch and roll motions using the firmware configuration that will be used at the bench.

**Physical test.** With propulsion disabled, cycle each catch and plug with the full harness installed. Check the fully loaded gap to the floor and guard with the craft resting on its feet, including the lowest loose wire. Compare empty-funnel sonar readings with a balloon held at the lip, and check the camera view of a goal in both conditions. Weigh the completed installation, slide the strapped battery to trim the suspended vehicle and inspect the glue joints for movement. The CAD checks cover modeled geometry and the sliced toolpaths. Snap force, wood deflection, glue strength, acoustic behavior and loaded balance require this bench test.

## Print and inspect

Use the supplied orientations, PETG, a 0.4 mm nozzle, 0.20 mm layers, three perimeters, 20% infill and supports off. The two 3MFs contain separate millimetre meshes with stock build-plate positions. Select the profile for your own printer and material. All modeled adhesion feet are permanent and included in the installed masses. Inspect the first layer and test each small latch before installing a board.

| Sliced plate | Parts | Longest perimeter span | Including bridge infill | Loose-extrusion warnings | Low-adhesion warnings |
|---|---:|---:|---:|---:|---:|""")
    for plate, result in data["prusa_2_9_7"].items():
        paragraphs.append(f"| {plate}.3mf | {len(data['plate_parts'][plate])} | {result['max_span_mm']:.3f} mm | "
                          f"{result['max_span_with_bridge_infill_mm']:.3f} mm | {result['loose_extrusion_warnings']} | {result['low_bed_adhesion_warnings']} |")
    paragraphs.append("""
The two color STEP files, **splitdeck-mount.step** (D) and **splitdeck-E.step** (E), contain the installed printed parts, nominal devices, cable routing and airframe references. Free lead ends and overmolds are fit proxies. In **cad-checks.json**, each layout includes installed collisions, clearance and service measurements. The slice pass also checks bridge infill. The per-object perimeter reports use the preceding layer's mesh section plus 0.20 mm lateral support and measure the longest contiguous unsupported span and individual move.

## Printed mass ledger

Full-solid B-rep volume times 1.27 g/cm³ PETG or 1.24 g/cm³ PLA. Includes fixed glue lands. Electronics, straps, adhesive and wire are extra. Infill, extrusion settings and the actual filament change the measured mass.

| Part | Volume cm³ | PETG g | PLA g | Plate |
|---|---:|---:|---:|---|""")
    for name, volume in sorted(data["volume_cm3"].items()):
        plate = "Default" if name in data["plate_parts"]["splitdeck-print-set"] else "Alternates"
        paragraphs.append(f"| {name} | {volume:.5f} | {volume*1.27:.4f} | {volume*1.24:.4f} | {plate} |")
    paragraphs.append("""
## Regenerate

Use Python 3.11, CadQuery 2.8.0, PrusaSlicer 2.9.7, NumPy, trimesh and its polygon/3MF dependencies, Shapely 2, Matplotlib, VTK and Pillow. Run this command from the extracted kit directory.

```sh
python splitdeck.py --out ./build --slicer "/path/to/PrusaSlicer"
```

Airframe and optical datums come from the project positioning study in `output/positioning-study-20261206/sim3d/`. Board geometry is based on the [Pi mechanical drawing](https://datasheets.raspberrypi.com/rpizero2/raspberry-pi-zero-2-w-mechanical-drawing.pdf), [Seeed XIAO drawings](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/), [Adafruit BNO055 board files](https://learn.adafruit.com/adafruit-bno055-absolute-orientation-sensor/downloads) and [Frank-S01 camera drawing](https://cdn.shopify.com/s/files/1/0174/1800/files/120_version_Frank-S01-V1.0.pdf?v=1637837925).
""")
    Path(out, "README.md").write_text("\n".join(paragraphs))
