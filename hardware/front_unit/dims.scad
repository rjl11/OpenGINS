// Front unit housing: every dimension of the bought parts, in mm, with its
// source. Caliper readings by the user are dated; figures read off a
// drawing's proportions rather than a dimension are marked "estimate".

$fn = 64;
eps = 0.01;

// ---------------------------------------------------------------- box
wall      = 2.5;   // side walls
floor_t   = 3.0;   // floor, faces the ground
lid_t     = 3.0;
fit       = 0.4;   // clearance around a part in a pocket

// OV9281, TM171 and TF-Luna: shared with hardware/front_unit_pi5/.
include <../parts/sensors.scad>

// ---------------------------------------------------------------- ROCK 4SE
// Radxa ROCK 4SE product brief rev 1.8, p.5 (mechanical drawing, top view
// drawn as seen from below), and the V1.53 schematic p.5 (J8203 = camera).
// Board corner (0,0): the mounting-hole / uSD end, on the power edge
// (USB-C, HDMI, audio); x along the 85 mm edge towards the RJ45 / USB end,
// y across towards the 40-pin header. [x0, x1] / [y0, y1] ranges in mm.
rk_l = 85.0;  rk_w = 56.0;  rk_t = 1.6;
rk_hole_in = 3.5;  rk_hole_dx = 58.0;  rk_hole_dy = 49.0;
rk_usbc  = [[7.0, 14.3], [-1.1, 4.1], 3.3];    // x, y, height
rk_hdmi  = [[24.8, 39.3], [-1.2, 8.1], 6.5];   // full size, height estimate
rk_audio = [[49.9, 55.9], [-2.2, 12.0], 6.0];  // y1 and height estimate
rk_csi   = [[42.2, 47.8], [0.9, 22.0], 3.0];   // J8203 camera connector, height estimate
rk_rj45  = [[66.3, 86.8], [2.4, 18.2], 14.0];  // height: user, 2026-11-25
rk_usb   = [[[69.1, 86.8], [22.4, 35.7]], [[70.3, 86.8], [40.2, 54.0]]];
rk_usb_h = 16.0;                                // user, 2026-11-25
rk_overhang = 86.8 - rk_l;                      // RJ45 / USB past the board end
rk_header_y = 52.6;                             // 40-pin header centre line
rk_header_x = [6.6, 58.4];
// Underside: the RK3399 (centre 41.7, 27.3, ~21 mm square at 45 deg), the
// eMMC socket, the M.2 slot and the two LPDDR4 (bounding boxes from the
// drawing). The user: 5 mm clearance under the board is enough.
rk_under = 5.0;
// [x range, y range, 0 = box / 1 = diamond (square turned 45 deg, corners
// at the middle of each side of the range)]
rk_under_parts = [
    [[0.4, 14.7], [14.1, 32.7], 0],    // M.2 slot
    [[5.4, 23.9], [35.0, 48.5], 0],    // eMMC socket
    [[26.7, 56.7], [12.3, 42.3], 1],   // RK3399
    [[46.5, 68.4], [4.8, 25.3], 1],    // LPDDR4
    [[46.5, 68.4], [28.0, 49.9], 1],   // LPDDR4
];
// No heatsink and no fan for now (user, 2026-11-25: winter).

// ---------------------------------------------------------------- fasteners
// Screws thread straight into the plastic, no inserts (user, 2026-11-25).
// Pilot holes at about 0.85 x the thread size: a common rule for machine
// screws cut into PETG, not a vendor figure. stl/tap_test.stl tries each at
// -0.1 / nominal / +0.1 mm; set the one that grips without splitting here.
tap_m2   = 1.7;   // M2: camera, TM171, TF-Luna
tap_m25  = 2.1;   // M2.5: ROCK 4SE
tap_m3   = 2.5;   // M3: lid
tap_m5   = 4.2;   // M5: bracket
tap_m3_depth = 9;    // lid screws M3 x 10 (3 mm lid + 7 in the post)
tap_m5_depth = 12;   // bracket screws, up to 10 mm into the wall
clear_m3 = 3.4;
// Camera, TM171 and TF-Luna: "stake" = printed pins through their M2 holes
// (Ø2.1-2.2), tops melted over with a soldering iron (user, 2026-11-26: no
// M2 screws); "screw" = M2 pilot holes instead.
m2_fix    = "stake";
stake_d   = 1.8;   // pin, 0.3-0.4 mm under the holes
stake_len = 2.0;   // pin above the part, melted into a head
slot_m6  = 6.6;

fpc_len  = 150;   // camera FPC
fpc_slack = 20;   // asked for on top of the routed length
