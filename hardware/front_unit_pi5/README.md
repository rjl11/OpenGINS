# Front unit housing v2 (Raspberry Pi 5)

A closed 3D-printed box for the front camera unit on a Raspberry Pi 5 ([plans/front-camera-unit.md](../../plans/front-camera-unit.md), "tractor v2"). Inside are:
- the Pi 5 with the official Active Cooler;
- the Electrokit EKM002 power HAT (12 V in);
- the OV9281 camera, the TF-Luna and the TM171;
- a 30 mm fan.

The box has no vents; the fan stirs the air inside. The Pi stands on tall posts above the sensors (stacked). The lid carries the mounting ears and the box hangs below it, with the camera and the TF-Luna looking down. The bench box for the ROCK 4SE is [../front_unit/](../front_unit/README.md); both share the sensor dimensions in [../parts/sensors.scad](../parts/sensors.scad).

![assembly, lid lifted](img/assembly.png)

| | |
|---|---|
| ![open](img/open.png) | ![from below](img/bottom.png) |

## Files
- `dims.scad`: the Pi 5, the cooler, the HAT, the fan, the glands, the inserts and the clips, each with its source. Figures not dimensioned in a drawing or model are marked "estimate".
- `front_unit_pi5.scad`: the layout, the printed parts (`base`, `lid`, `plunger`, `insert_test`) and dummy models of the bought parts. Its echo prints the box size, the FPC route to both CAM connectors, the height check over the HAT and the camera–TF-Luna offset. Asserts stop the render if:
  - the FPC is too short;
  - there is no room for Dupont connectors;
  - the Ethernet cable can't run straight;
  - a gland nut doesn't fit;
  - the wall at the glands is over 4 mm;
  - the camera's FPC would touch the Pi's underside, the fan would sit under the Pi, or the TM171 doesn't fit beyond it.
- `check.sh`: every printed part against every bought part, and the bought parts against each other, for overlaps: 42 pairs, including a model of the camera FPC along its route and the TM171's Dupont housings with room for the wires to bend. The Dupont housings on the HAT's header pins aren't checked against the Pi, because there they belong.
- `export.sh`: `stl/*.stl` (each checked to be a clean solid) and `img/*.png`. It also writes `step/*.step`: STEP copies of the same parts for CAD programs, through [../tools/stl2step.py](../tools/stl2step.py). It needs OCP (`pip install cadquery-ocp`; set `PYTHON` to the Python that has it) and skips them without it. Each STEP is checked to be one valid solid. Flat faces come out whole and round ones faceted, as in the STL; edit the `.scad`, not the STEP.

OpenSCAD 2021.01. From Git Bash: `bash hardware/front_unit_pi5/check.sh`, then `bash hardware/front_unit_pi5/export.sh`.

## Layout
Stacked: the sensors are clipped to the floor, and the Pi 5 + cooler + HAT stand above them on four tall posts. (The first version, side by side and 65 mm tall, is in git at commit 5e3bc0a.)

Axes: z towards the lid; x and y are the Pi's own. x runs along the Pi's 85 mm edge from its power-button end (the x = 0 wall) to the gland wall. y runs from its USB-C / HDMI edge (the y = 0 wall). Outside, 156 × 76 × 89 mm with the lid, plus the corner bosses and a 22 mm ear at each end.

- **Pi 5 + cooler + HAT**, flat and not turned, on four 31 mm posts with M2.5 inserts. Its underside is 34 mm above the floor's underside.
  - The button end is 16 mm from the x = 0 wall. That wall has the plunger, and the gap takes the fan and the 12 V wires into the WAGO.
  - The USB-C edge is 8 mm from the y = 0 wall. That wall has a 14 × 8.5 mm cutout for the plug. The socket is 6.8 mm inside the wall, so the plug's overmould has to go about 10 mm into the box. Most straight plugs do, but angled ones don't.
  - The header edge is 6 mm from the +y wall: the Dupont wires from the sensors come up there.
- **Room above:** the lid is 50 mm above the Pi's top, as asked. Over the HAT's riser header that leaves 27 mm for Dupont housings and their wires to bend (14 + 10 needed). The asserts check both.
- **Sensors on the floor:**
  The three keep the same places relative to each other as in the side-by-side version (commit 5e3bc0a), turned −90° together in the box. So the camera-to-TF-Luna offset and the TM171's rotation relative to the camera carry over. Only the box's own mounting rotation on the vehicle changes.
  - **Camera:** under the Pi, lens down through the Ø22 focus hole, its FPC edge facing the y = 0 wall.
  - **TF-Luna:** beside the camera on the +x side, 6.5 mm away for its cable, lens face down on a pad. Its beam is 31.5 mm from the camera axis (box x; the camera's own y, as before).
  - **TM171:** beyond the Pi's RJ45 / USB end, beside the Ethernet plug, case up in a pocket on a 10 mm platform. Its x axis points along −y, with the header towards the plug. Its Dupont housings have room above, beside the plug.
- **Camera FPC (150 mm):**
  - The Pi 5's two CAM/DISP connectors are off the centre line, at Pi x 47–50 and 53–56, next to the HDMI edge, under the HAT's notch. The FPC enters them from above.
  - From the camera's connector it runs along −y under the Pi. It goes up in the 8 mm gap along the y = 0 wall and over the board edge, above the HAT's parts. There it takes **one 45° fold** to run along +x, then goes down through the notch into the connector.
  - The route is about 102 mm to one connector and 108 mm to the other, plus 20 mm of slack. `check.sh` checks a model of it (to the first connector) against everything.
  - Which connector Linux calls `cam0` is still to check on the unit; `flow` uses `dtoverlay=ov9281,cam0`. Use `cam1` in the overlay if the cable goes to the other.
- **Fan:** 30 × 30 × 10, standing in two rails in the gap at the button end, below the Pi. It slides in from the top and blows +x under the Pi, over the camera and the TF-Luna. Power it from the HAT's 5 V out terminal, which is at that end.
- **Cable glands** in the +x wall: two Ø18 holes 30 mm apart, the wall 3 mm thick there, engraved `LAN` and `12 V`.
  - **Ethernet:** the gland is on the RJ45's axis, so the cable runs straight in with no bend inside. The plug and boot get 38 mm, and the cable's minimum bend radius (`eth_bend_r`, 25 mm) only matters outside the box. Both are estimates; check them against your cable.
  - **12 V:** the thin pair runs over the HAT to its WAGO input at the button end, then comes down in the 16 mm gap and goes in.
- **Lid:** 4 mm thick, with a locating lip, held by 4 × M3 into inserts in the base's corner bosses. Its ears have M6 slots 12 mm long, along x.

## Clips
The camera, TF-Luna and TM171 take no screws:
- **Camera:** pins in its four holes, the four locating corners from v1, and two snap hooks over the PCB's long edges. The hooks sit off-centre, clear of the corners and of the TF-Luna's plug.
- **TF-Luna:** pins through its ears on the 10 mm standoffs, and a hook over each ear tip.
- **TM171:** two pins in diagonal corner holes, and two hooks over the 2 mm baseboard strips beside its core. The hooks rise from the floor through slots in the platform, so they have room to flex.

Press each part down until the hooks click. To take it out, bend the hooks back with a small screwdriver.

The hooks are PETG cantilevers: 1.8 mm thick, a 0.8 mm lip with a lead-in, and 0.1 mm clearance over the part. If one is too stiff or too loose, change `hook_t` / `hook_lip` in `dims.scad`.

## TM171 axes
`← TM171 +X` is engraved low on the gland wall; the arrow points along −y, towards the USB-C wall. The TM171 lies case up with its x along the arrow, the camera's FPC edge facing the same way. Relative to the camera this is the same as the side-by-side version; see [../front_unit/README.md](../front_unit/README.md), "TM171 axes", for the axes themselves.

## Fasteners and parts (BOM)
| What | Parts |
|---|---|
| Pi 5 → posts | 4 × M2.5 × 15 male-female standoffs, male thread ≥ 5 mm, through the Pi's holes into the M2.5 inserts on top of the posts. They replace the HAT's own female-female spacers. |
| HAT → standoffs | 4 × M2.5 screws (from the HAT's kit) |
| Lid → base | 4 × M3 × 10 into the M3 inserts in the corner bosses |
| Inserts | 4 × M2.5 (Ø3.5 × 5), 4 × M3 (Ø5.0 × 5) |
| Fan | 30 × 30 × 10 mm, 5 V, on the HAT's 5 V out terminal |
| Glands | 2 × cable gland for an Ø18 hole, 3 mm wall (thread and nut size to match; the model allows a nut up to 27 mm across and 8 thick) |
| Camera FPC | 15-to-22-pin, 150 mm |
| Mounting | 2 × M6 through the lid's ear slots |

Insert holes are the outside diameter − 0.3 mm, depth = length + 1: M2.5 Ø3.2 × 6, M3 Ø4.7 × 6, and M2 Ø2.9 × 5 on the coupon only. This is an estimate. **Print `insert_test.stl` first** (−0.2 / 0 / +0.2 mm per size), press an insert into each hole, and set `ins_m25` / `ins_m3` in `dims.scad` to the hole that holds best.

## Print (Bambu Lab P1S, PETG)
Same settings as v1 ([../front_unit/README.md](../front_unit/README.md), "Print"): "0.20mm Standard @BBL P1S", 4 wall loops, no supports, X-Y hole compensation 0.
- `base`: floor down. The hooks and pins print upright.
- `lid`: top down (the STL is already flipped); the ears lie on the plate.
- `plunger`: head down.
- `insert_test`: flat.

The base is 169 × 89 × 85 mm over its corner bosses, and with its ears the lid is 200 × 89 mm. They fit the 256 × 256 plate side by side. The Pi's posts are 7 mm across and 31 mm tall, flared at the floor; print them with the base, no supports.

## Assembly
1. Press the inserts: M2.5 in the tops of the four Pi posts, M3 in the four corner bosses.
2. Clip in the TM171 (header towards the Ethernet plug, `+X` with the arrow), the camera (FPC edge towards the y = 0 wall; focus it first with `flow`'s preview page) and the TF-Luna (connector towards the camera). Plug the FPC into the camera and the Dupont leads into the TM171 and the TF-Luna first: the Pi covers the camera and the TF-Luna afterwards.
3. Slide the fan into its rails, blowing towards the camera.
4. Fit the Active Cooler to the Pi, then screw the Pi down on the posts with the four M2.5 × 15 male-female standoffs. Lay the camera FPC along −y under the Pi and up the y = 0 wall.
5. Fold the FPC 45° above the board's edge and plug it into the CAM connector. Put the HAT on (riser header, 4 screws) with the FPC up through its notch, then lay the FPC flat over the HAT.
6. Push the plunger in through the x = 0 wall until its barb clicks past the inner boss.
7. Glands: Ethernet straight into the RJ45; the 12 V pair over the HAT to the WAGO input. Bring the sensors' Dupont leads up the +y gap to the HAT's riser header, and wire the fan to the HAT's 5 V out. Wiring: [../front_unit/README.md](../front_unit/README.md), "On a Raspberry Pi 5 instead".
8. Lid on with 4 × M3, then hang the box by the lid's ears.

To reach the sensors later, take the HAT and the Pi off (4 + 4 screws).

## Estimates to check before printing
- **Active Cooler:** where it sits on the Pi (`cooler`). Only its size is in Raspberry Pi's drawing. The model keeps the CAM connectors clear of it.
- **HAT:**
  - its WAGO terminals' height (`hat_wago_h`) and the riser header's pins above the HAT (`hat_pin_above`); neither is in Electrokit's model;
  - the depth of its notch, read off the drawing.
- **Gland nut size,** and the Ethernet plug + boot length (`gland_nut_*`, `eth_plug_l`).
- **The FPC's 22-pin end** is taken as 12 mm wide (`fpc_w_pi`), and the connectors as taking it from above, through the HAT's notch.
- **Insert holes:** use the coupon.
