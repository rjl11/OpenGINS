// Front unit housing v2 (Raspberry Pi 5 + EKM002 power HAT): every
// dimension of the bought parts, in mm, with its source. Figures not
// dimensioned in a drawing or model are marked "estimate".

$fn = 64;
eps = 0.01;

// Camera, TM171, TF-Luna: shared with hardware/front_unit/.
include <../parts/sensors.scad>

// ---------------------------------------------------------------- box
wall    = 3.0;    // walls; the cable glands want 4 mm at most (user, 2026-11-27)
floor_t = 3.0;    // floor, faces the ground
lid_t   = 4.0;    // the lid carries the mounting ears
fit     = 0.4;

// ---------------------------------------------------------------- Raspberry Pi 5
// Board frame as in Raspberry Pi's drawing and STEP model
// (external/raspberrypi/README.md): x along the 85 mm edge from the
// power-button end, y from the USB-C / HDMI edge, z from the board's
// underside. Ranges are [x], [y], [z] from the STEP model's bounding boxes.
pi_l = 85;  pi_w = 56;  pi_t = 1.31;
pi_holes  = [[3.5, 3.5], [61.5, 3.5], [3.5, 52.5], [61.5, 52.5]];
pi_hole_d = 2.7;
pi_usbc   = [[6.73, 15.67], [-1.20, 6.12], [0.34, 4.60]];
pi_hdmi   = [[[22.5, 29.1], [-0.6, 7.0], [0.5, 4.0]], [[35.9, 42.5], [-0.6, 7.0], [0.5, 4.0]]];  // micro-HDMI, from the drawing's 25.8 / 39.2 centres; sizes estimate
pi_button = [[0.35, 2.95], [16.15, 20.65], [0.89, 4.64]];   // on the x = 0 end, pressed towards +x
pi_header = [[7.10, 57.90], [49.96, 55.04], [1.34, 3.88]];
pi_header_pin_top = 9.88;
pi_rj45   = [[66.45, 88.05], [2.28, 18.22], [-0.66, 14.64]];
pi_usb    = [[[70.46, 88.00], [21.75, 36.25], [-0.17, 17.53]],
             [[70.33, 87.78], [39.75, 54.25], [-0.17, 17.36]]];
// The two 22-pin CAM/DISP connectors, off the board's centre line between the
// micro-HDMI and the RJ45. Which one the kernel calls cam0 is to check on the
// unit (`flow` uses dtoverlay=ov9281,cam0); the route is checked to both.
pi_cam    = [[[47.10, 50.16], [0.14, 16.85], [1.44, 5.29]],
             [[53.30, 56.36], [0.14, 16.85], [1.44, 5.29]]];
pi_under  = 1.2;   // parts below the board (USB-C shell), STEP model
// Active Cooler (its drawing): 63.5 x 42.5, 13.7 above the board. Where it
// sits on the board is an estimate (over the SoC, clear of the CAM connectors).
cooler    = [[1.5, 65.0], [6.5, 49.0], [pi_t, pi_t + 13.7]];

// ---------------------------------------------------------------- EKM002 power HAT
// external/electrokit/: 65 x 56 x 1.6, on the Pi's holes with its 15 mm
// M2.5 spacers (Electrokit's page). In the Pi's frame: x from 0.21 (its holes
// are 3.29 from its edge), y 0..56. Tallest part on its board 4.6 (STEP).
hat_x0   = 0.21;
hat_l    = 65;   hat_w = 56;   hat_t = 1.6;
hat_gap  = 15;                 // spacers: Pi top to HAT underside
hat_part_h = 4.6;
// WAGO 2060-452 terminals on its x = 0 edge (drawing): 12 V in at y 7.5-15.5,
// 5 V out at y 40.5-48.5. Their height is an estimate (not in the model).
hat_wago   = [[[0.21, 11.5], [7.5, 15.5]], [[0.21, 11.5], [40.5, 48.5]]];
hat_wago_h = 6.0;
// Notch on its y = 0 edge over the CAM connectors (drawing): x 47.5-57.5 of
// the HAT, about 16 deep (read off the drawing).
hat_notch  = [[hat_x0 + 47.5, hat_x0 + 57.5], [0, 16]];
// The riser header's pins above the HAT: estimate, standard 2.54 mm pins.
hat_pin_above = 6.0;

// Dupont connectors on those pins: housing + room for the wires to bend over
// (user, 2026-11-27: "enough height above 40 pin header on hat").
dupont_h = 14;  dupont_bend = 10;

// Room the user asked for above the Pi.
pi_room = 50;

// ---------------------------------------------------------------- 30 mm fan
fan_s = 30;  fan_t = 10;

// ---------------------------------------------------------------- cable glands
// Ø18 holes in one wall, the wall no thicker than 4 mm there (user,
// 2026-11-27). Nut inside: estimate (an M18 / PG11-size nut, 27 across, 8 thick).
gland_hole  = 18;
gland_nut_d = 27;
gland_nut_t = 8;
gland_pitch = 30;   // between the two glands
// Ethernet straight from its gland into the RJ45: plug + boot length, and
// the cable's minimum bend radius (4 x a 6 mm cable). Both estimates; set from
// the actual cable.
eth_plug_l = 38;
eth_plug   = [12, 13];   // plug + boot cross-section, estimate
eth_bend_r = 25;

// ---------------------------------------------------------------- heat-set inserts
// The user's inserts, outside diameter x length (2026-11-27): M2 3.2 x 4,
// M2.5 3.5 x 5, M3 5.0 x 5. Hole = outside diameter - 0.3 (estimate), depth =
// length + 1. stl/insert_test.stl tries -0.2 / 0 / +0.2; set the best here.
ins_m2  = [3.2 - 0.3, 4 + 1];
ins_m25 = [3.5 - 0.3, 5 + 1];
ins_m3  = [5.0 - 0.3, 5 + 1];
clear_m3 = 3.4;
slot_m6  = 6.6;

// ---------------------------------------------------------------- clips
// PETG snap hooks: arm thickness (the way it bends), width, lip over the part
// and its height, gap to the part's edge.
hook_t = 1.8;  hook_w = 5;  hook_lip = 0.8;  hook_lip_h = 1.6;  hook_gap = 0.2;
pin_d  = 1.8;  // locating pins in the parts' M2 holes (Ø2.1-2.2)

// ---------------------------------------------------------------- power-button plunger
plunger_d = 4.0;  plunger_hole = 4.4;  plunger_head_d = 8;  plunger_head_t = 2;
plunger_barb_d = 4.8;   // snaps through the hole, keeps it from falling out
plunger_gap = 0.5;      // to the button at rest

fpc_len   = 150;  fpc_slack = 20;
fpc_w_pi  = 12;    // the FPC's 22-pin end (0.5 mm pitch): estimate

// ---------------------------------------------------------------- Pi posts
pi_post_d = 7;     // the tall posts the Pi stands on, M2.5 insert at the top
