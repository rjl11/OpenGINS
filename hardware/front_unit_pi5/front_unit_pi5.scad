// Front unit housing v2, stacked: Raspberry Pi 5 with the Active Cooler and
// the Electrokit EKM002 power HAT on tall posts above the OV9281 camera, the
// TF-Luna and the TM171. Closed box (no vents) with a 30 mm fan inside to stir
// the air; the lid carries the mounting ears and the box hangs below it, the
// camera looking down.
//
//   openscad -o stl/base.stl -D 'part="base"' front_unit_pi5.scad
//
// part = "base" | "lid" | "plunger" | "insert_test" | "assembly" | "open"
//        | "section" | "check" (with check_a / check_b, used by check.sh)
//
// Axes: z up, towards the lid (the floor faces the ground). x and y are the
// Pi's own: x along its 85 mm edge from the power-button end (the x = 0 wall)
// to the gland wall, y from its USB-C / HDMI edge (the y = 0 wall). The
// cavity's inner corner is the origin; the floor's underside is z = 0.

include <dims.scad>

part = "assembly";
check_a = "base";
check_b = "cam";

function mid(r) = (r[0] + r[1]) / 2;

// ================================================================ layout
// The Pi lies flat, not turned: its button end faces the x = 0 wall (plunger),
// its USB-C edge the y = 0 wall (cutout), its RJ45 / USB end the gland wall.
px0      = 16;                        // x = 0 wall to the Pi's button end: plunger, fan, WAGO wires
py0      = 8;                         // y = 0 wall to the Pi's USB-C edge: the camera FPC rises here
side_gap = 6;                         // Pi's header edge to the +y wall: Dupont wires go down here
pi_z     = 34;                        // Pi underside above the floor's underside
module on_pi() { translate([px0, py0, pi_z]) children(); }
function pib(p) = [px0 + p[0], py0 + p[1]];

pi_top   = pi_z + pi_t;
hat_z    = pi_top + hat_gap;          // HAT underside
hat_top  = hat_z + hat_t;
pin_top  = hat_top + hat_pin_above;   // riser header pins above the HAT
wall_h   = max(pi_top + pi_room, pin_top + dupont_h + dupont_bend);   // lid underside
rj45_face = px0 + pi_rj45[0][1];
inner_x  = rj45_face + eth_plug_l + gland_nut_t;
inner_y  = py0 + pi_w + side_gap;

// Fan: in the gap at the button end, on the floor below the Pi, blowing +x
// under the Pi over the camera and the TF-Luna.
rail_t   = 1.6;
fan_zone = fan_t + 0.4 + 2 * rail_t;
fan_x0   = -0.5;                      // the rails start inside the wall
fan_xa   = fan_x0 + rail_t + 0.2;     // fan body x
fan_y0   = 34.5;                      // clear of the plunger's boss

// Camera under the Pi, turned so its FPC edge faces the y = 0 wall; the
// TF-Luna beside it on the +x side, in the camera's frame as in v1.
cam_x    = 44;
cam_y    = 36;
module at_cam() { translate([cam_x, cam_y, 0]) rotate([0, 0, -90]) children(); }
lens_z   = 0.5;
cam_pcb_z = lens_z + cam_lens_drop;   // PCB underside (holder side)
tfl_pad  = 3;
tfl_cy   = cam_pcb / 2 + tfl_cable_gap + tfl_w / 2;   // TF-Luna centre, camera frame
module at_tfl() { at_cam() translate([0, tfl_cy, 0]) rotate([0, 0, 90]) children(); }

// TM171 beyond the Pi's RJ45 / USB end, beside the Ethernet plug. Its x axis
// points along -y, the camera's +x: the camera, TF-Luna and TM171 sit as in
// the side-by-side version, turned -90 deg together. Its header faces the
// plug, with room above for the Dupont wires.
tmp_h    = 10;                        // platform: tall enough for springy hooks
rim      = 1.6;
tmp_l    = tm_l + 2 * fit + 2 * rim;
tmp_w    = tm_w + 2 * fit + 2 * rim;
tm_c     = [123.5, inner_y - 2 - tmp_l / 2];
module at_tm() { translate([tm_c[0], tm_c[1], 0]) rotate([0, 0, -90]) children(); }
tm_board = floor_t + tmp_h;           // baseboard underside
tm_top   = tm_board + tm_base_t;

// Glands: both in the x = inner_x wall; Ethernet on the RJ45's axis.
eth_y    = py0 + mid(pi_rj45[1]);
gland_z  = pi_z + mid(pi_rj45[2]);
pwr_y    = eth_y + gland_pitch;

// Lid screws: M3 inserts in bosses outside the corners.
corner_r = 5.5;  corner_off = 4;
corners  = [for (x = [-corner_off, inner_x + corner_off], y = [-corner_off, inner_y + corner_off]) [x, y]];

// FPC: from the camera's connector edge along -y under the Pi, up in the gap
// along the y = 0 wall, over the board edge above the HAT's parts, one 45 deg
// fold to run along x, then down through the HAT's notch into the connector.
fpc_y    = 3;                         // its rise, from the y = 0 wall
fpc_z0   = cam_pcb_z + cam_pcb_t + cam_back_h;   // camera's connector top
fpc_lo   = fpc_z0 - 1;                // where it leaves the connector
fpc_over = hat_top + max(hat_part_h, hat_wago_h) + 1.5;
cam_edge_y = cam_y - cam_pcb / 2;     // camera's FPC edge
fpc_conn = 0;                         // pi_cam[] the dummy goes to
function fpc_route(c) = (cam_edge_y - fpc_y) + (fpc_over - fpc_lo) + (py0 + mid(c[1]) - fpc_y)
                        + abs(px0 + mid(c[0]) - cam_x) + (fpc_over - (pi_z + c[2][1]));

// ---------------------------------------------------------------- asserts
assert(wall <= 4, "gland wall over 4 mm");
assert(eth_y - gland_nut_d / 2 >= 0 && pwr_y + gland_nut_d / 2 <= inner_y
       && gland_z - gland_nut_d / 2 >= floor_t && gland_z + gland_nut_d / 2 <= wall_h, "a gland nut doesn't fit");
assert(gland_pitch >= gland_nut_d, "gland nuts overlap");
assert(wall_h >= pin_top + dupont_h + dupont_bend, "no room for Dupont connectors over the HAT");
assert(fan_x0 + fan_zone <= px0 - 1, "fan zone runs under the Pi");
assert(fpc_lo + 1 <= pi_z - pi_under, "camera FPC runs into the Pi's underside");
assert(tm_c[0] - tmp_w / 2 >= rj45_face && tm_c[1] + tmp_l / 2 <= inner_y, "TM171 doesn't fit beyond the Pi");
// The Ethernet cable runs straight: gland and RJ45 on one axis, the plug
// and boot fit between them, so no bend is needed inside (eth_bend_r).
assert(inner_x - gland_nut_t - rj45_face >= eth_plug_l, "no straight run for the Ethernet plug");

for (i = [0, 1]) {
    echo(str("FPC to CAM connector at Pi x ", mid(pi_cam[i][0]), ": ", fpc_route(pi_cam[i]), " mm + ", fpc_slack, " slack, have ", fpc_len));
    assert(fpc_route(pi_cam[i]) + fpc_slack <= fpc_len, "camera FPC too short");
}
echo(str("box inside ", inner_x, " x ", inner_y, " x ", wall_h - floor_t, ", outside ",
         inner_x + 2 * wall, " x ", inner_y + 2 * wall, " x ", wall_h + lid_t, " mm"));
echo(str("Pi top + 50 = ", pi_top + pi_room, ", header pins + Dupont + bend = ", pin_top + dupont_h + dupont_bend));
echo(str("camera axis to TF-Luna beam: ", tfl_cy - tfl_w / 2 + tfl_lens_off, " mm in x"));

// ================================================================ helpers
module rrect(size, r) { offset(r = r) offset(delta = -r) square(size); }
module footprint() {
    translate([-wall, -wall]) rrect([inner_x + 2 * wall, inner_y + 2 * wall], 3);
    for (c = corners) translate(c) circle(r = corner_r);
}
module insert_hole(ins) { translate([0, 0, -ins[1]]) cylinder(d = ins[0], h = ins[1] + eps); }
module slot(len, d) { hull() for (s = [-1, 1]) translate([s * len / 2, 0]) circle(d = d); }
module box(r) { translate([r[0][0], r[1][0], r[2][0]]) cube([r[0][1] - r[0][0], r[1][1] - r[1][0], r[2][1] - r[2][0]]); }

// Snap hook. The part's edge is the plane x = 0 with the part on the -x side;
// the arm stands from z0 to the part's top face ztop (+ lip), the lip with a
// lead-in reaches hook_lip over the part. Rotate about z to face other edges.
module hook(z0, ztop, w = hook_w) {
    translate([hook_gap, -w / 2, z0]) cube([hook_t, w, ztop - z0 + hook_lip_h]);
    translate([0, w / 2, ztop]) rotate([90, 0, 0]) linear_extrude(w)   // ztop includes 0.1 clearance
        polygon([[hook_gap + eps, 0], [-hook_lip, 0], [hook_gap + eps, hook_lip_h]]);
}
// Room for a hook's arm to flex where it passes through a platform or pad.
module hook_clear(z0, ztop, w = hook_w) {
    translate([hook_gap - 0.5, -w / 2 - 0.5, z0 + eps]) cube([hook_t + 1.5, w + 1, ztop - z0]);
}

// ================================================================ base
// TF-Luna in its own frame: body centre at the origin, its camera side at
// -x, lens row along y.
tfl_ear_x = -tfl_w / 2 + tfl_ear_off;
tfl_lens_x = -tfl_w / 2 + tfl_lens_off;
tfl_ear_top = floor_t + tfl_pad + tfl_ear_z + tfl_ear_t;
cam_hooks = [[-8.8, 1], [8.8, -1]];   // camera frame [x, side]: clear of the corners and the TF-Luna's plug

module base() {
    difference() {
        union() {
            difference() {
                linear_extrude(wall_h) footprint();
                translate([0, 0, floor_t]) cube([inner_x, inner_y, wall_h]);
            }
            // ---- camera: bosses with locating pins, webs, locating corners, hooks
            at_cam() {
                for (sx = [-1, 1], sy = [-1, 1]) translate([sx * cam_hole_pitch / 2, sy * cam_hole_pitch / 2, floor_t - eps]) {
                    cylinder(d = 6, h = cam_pcb_z - floor_t + eps);
                    cylinder(d = pin_d, h = cam_pcb_z - floor_t + cam_pcb_t - 0.2, $fn = 24);
                }
                for (sy = [-1, 1]) translate([-cam_hole_pitch / 2, sy * cam_hole_pitch / 2 - 0.8, floor_t - eps])
                    cube([cam_hole_pitch, 1.6, cam_pcb_z - floor_t - 2]);
                for (sx = [-1, 1], sy = [-1, 1]) translate([0, 0, floor_t - eps]) scale([sx, sy, 1]) {
                    h = cam_pcb / 2 + 0.3;
                    hz = cam_pcb_z + cam_corner_h - floor_t + eps;
                    translate([h, h - cam_corner_leg, 0]) cube([cam_corner_t, cam_corner_leg + cam_corner_t, hz]);
                    translate([h - cam_corner_leg, h, 0]) cube([cam_corner_leg + cam_corner_t, cam_corner_t, hz]);
                }
                for (k = cam_hooks) translate([k[0], k[1] * cam_pcb / 2, 0]) rotate([0, 0, k[1] * 90])
                    hook(floor_t - eps, cam_pcb_z + cam_pcb_t + 0.1, 4);
            }
            // ---- TM171: platform with a pocket, two locating pins, two hooks
            at_tm() {
                difference() {
                    union() {
                        translate([-tmp_l / 2, -tmp_w / 2, floor_t - eps]) cube([tmp_l, tmp_w, tmp_h + eps]);
                        translate([-tmp_l / 2, -tmp_w / 2, tm_board - eps]) difference() {
                            cube([tmp_l, tmp_w, 3]);
                            translate([rim, rim, -1]) cube([tmp_l - 2 * rim, tmp_w - 2 * rim, 5]);
                        }
                    }
                    for (s = [-1, 1]) translate([tm_case_off, s * tm_w / 2, 0]) rotate([0, 0, s * 90])
                        hook_clear(floor_t, tm_board + 4);
                }
                for (s = [-1, 1]) translate([tm_hole_off + s * tm_hole_dx / 2, s * tm_hole_dy / 2, tm_board - eps])
                    cylinder(d = pin_d, h = tm_base_t - 0.2 + eps, $fn = 24);
                for (s = [-1, 1]) translate([tm_case_off, s * tm_w / 2, 0]) rotate([0, 0, s * 90])
                    hook(floor_t - eps, tm_top + 0.1);
            }
            // ---- TF-Luna: pad, ear standoffs with pins, hooks over the ear tips
            at_tfl() {
                difference() {
                    translate([-tfl_w / 2 - 1, -tfl_l / 2 - 1, floor_t - eps]) cube([tfl_w + 2, tfl_l + 2, tfl_pad + eps]);
                    for (s = [-1, 1]) translate([tfl_ear_x, s * tfl_l / 2, 0]) rotate([0, 0, s * 90])
                        hook_clear(floor_t, floor_t + tfl_pad + 1);
                }
                for (s = [-1, 1]) translate([tfl_ear_x, s * tfl_hole_pitch / 2, floor_t + tfl_pad - eps]) {
                    difference() {
                        cylinder(d = 4.5, h = tfl_ear_z + eps);
                        translate([-tfl_w / 2 - 0.3 - tfl_ear_x, -s * tfl_hole_pitch / 2 - tfl_body_l / 2 - 0.3, -1])
                            cube([tfl_w + 0.6, tfl_body_l + 0.6, tfl_body_h + 2]);
                    }
                    cylinder(d = pin_d, h = tfl_ear_z + tfl_ear_t - 0.2, $fn = 24);
                }
                for (s = [-1, 1]) translate([tfl_ear_x, s * tfl_l / 2, 0]) rotate([0, 0, s * 90])
                    hook(floor_t - eps, tfl_ear_top + 0.1);
            }
            // ---- fan rails: U-channels on both sides, the fan slides in from the top
            // (each rail takes 1.5 mm of the fan's side; its front and back lips hold it)
            for (s = [0, 1]) translate([fan_x0, s == 0 ? fan_y0 - 3.2 : fan_y0 + fan_s - 1.5, floor_t - eps]) difference() {
                cube([fan_zone, 4.7, fan_s + eps]);
                translate([rail_t, s == 0 ? 3.0 : -1, -1]) cube([fan_t + 0.4, 2.7, fan_s + 2]);
            }
            // ---- Pi 5: tall posts with M2.5 inserts, flared at the floor
            for (h = pi_holes) translate([pib(h)[0], pib(h)[1], floor_t - eps]) {
                cylinder(d = pi_post_d, h = pi_z - floor_t + eps);
                cylinder(d1 = pi_post_d + 2, d2 = pi_post_d, h = 4);
            }
            // ---- plunger guide boss on the x = 0 wall
            translate([0, py0 + mid(pi_button[1]), pi_z + mid(pi_button[2])]) rotate([0, 90, 0]) cylinder(d = 9, h = 5);
        }
        // camera aperture and TF-Luna openings
        translate([cam_x, cam_y, -1]) cylinder(d = cam_focus_d, h = floor_t + 2);
        translate([cam_x, cam_y, -eps]) cylinder(r1 = cam_focus_d / 2 + (lens_z + eps) * tan(77), r2 = cam_focus_d / 2, h = lens_z + 2 * eps);
        at_tfl() for (s = [-1, 1]) translate([tfl_lens_x, s * tfl_lens_pitch / 2, -1]) cylinder(d = tfl_lens_d + 1, h = floor_t + tfl_pad + 2);
        // TM171 header pin relief
        at_tm() translate([tm_l / 2 - tm_pin_in - 2.5, -8, tm_board - 4]) cube([5, 16, 5]);
        // Pi posts: M2.5 inserts
        for (h = pi_holes) translate([pib(h)[0], pib(h)[1], pi_z]) insert_hole(ins_m25);
        // lid: M3 inserts in the corner bosses
        for (c = corners) translate([c[0], c[1], wall_h]) insert_hole(ins_m3);
        // USB-C, sized for the plug's overmould, in the y = 0 wall
        translate([px0 + mid(pi_usbc[0]) - 7, -wall - 1, pi_z + mid(pi_usbc[2]) - 4.25]) cube([14, wall + 2, 8.5]);
        // power-button plunger, through the x = 0 wall
        translate([-wall - 1, py0 + mid(pi_button[1]), pi_z + mid(pi_button[2])]) rotate([0, 90, 0]) cylinder(d = plunger_hole, h = wall + 7);
        // cable glands in the x = inner_x wall
        for (y = [eth_y, pwr_y]) translate([inner_x - 1, y, gland_z]) rotate([0, 90, 0]) cylinder(d = gland_hole, h = wall + 2);
        // gland names and the TM171's x axis, engraved outside on the gland wall
        for (g = [[eth_y, "LAN"], [pwr_y, "12 V"]]) translate([inner_x + wall - 0.6, g[0], gland_z + gland_hole / 2 + 6]) rotate([90, 0, 90])
            linear_extrude(1) text(g[1], size = 5, halign = "center", valign = "center");
        translate([inner_x + wall - 0.6, 44, 14]) rotate([90, 0, 90]) linear_extrude(1) {   // arrow to -y
            text("TM171 +X", size = 5, halign = "center", valign = "center");
            translate([-26, 0]) polygon([[0, -3], [-8, 0], [0, 3]]);
            translate([-26, -0.75]) square([6, 1.5]);
        }
    }
}

// ================================================================ lid
// Printed top down. Ears with M6 slots at both ends: the box hangs from them.
module lid() {
    difference() {
        union() {
            linear_extrude(lid_t) footprint();
            // ears, 2 mm thicker than the lid on the box side, flush with its top
            for (s = [0, 1]) translate([s == 0 ? -wall - 22 : inner_x + wall - 2, inner_y / 2 - 16, -2])
                linear_extrude(lid_t + 2) rrect([24, 32], 3);
            // locating lip inside the walls
            translate([0, 0, -3]) difference() {
                translate([fit, fit, 0]) cube([inner_x - 2 * fit, inner_y - 2 * fit, 3 + eps]);
                translate([fit + 1.6, fit + 1.6, -1]) cube([inner_x - 2 * fit - 3.2, inner_y - 2 * fit - 3.2, 5]);
            }
        }
        for (c = corners) translate([c[0], c[1], -5]) cylinder(d = clear_m3, h = 20);
        for (s = [0, 1]) translate([s == 0 ? -wall - 11 : inner_x + wall + 11, inner_y / 2, -3])
            linear_extrude(lid_t + 4) slot(12, slot_m6);
    }
}

// ================================================================ printed extras
// Power-button plunger: head outside, barb that snaps through the wall's hole.
plunger_len = wall + 5 + (px0 + pi_button[0][0] - 5) - plunger_gap;   // wall + boss, then to the button
module plunger() {
    cylinder(d = plunger_head_d, h = plunger_head_t);
    cylinder(d = plunger_d, h = plunger_head_t + plunger_len);
    translate([0, 0, plunger_head_t + wall + 5 + 0.6]) cylinder(d1 = plunger_barb_d, d2 = plunger_d, h = 1.5);
}

// Insert test: one row per size, holes at -0.2 / nominal / +0.2 mm.
module insert_test() {
    sizes = [ins_m2, ins_m25, ins_m3];
    names = ["M2", "M2.5", "M3"];
    difference() {
        cube([66, 3 * 14 + 4, 10]);
        for (i = [0 : 2], j = [0 : 2]) translate([22 + j * 16, 9 + i * 14, 10]) insert_hole([sizes[i][0] + (j - 1) * 0.2, sizes[i][1]]);
        for (i = [0 : 2]) translate([2, 9 + i * 14, 10 - 0.6]) linear_extrude(1) text(names[i], size = 3.5, valign = "center");
        for (j = [0 : 2]) translate([22 + j * 16, 1.2, 10 - 0.6]) linear_extrude(1) text(["-", "0", "+"][j], size = 3, halign = "center");
    }
}

// ================================================================ dummy parts
module cam() {
    at_cam() {
        difference() {
            translate([-cam_pcb / 2, -cam_pcb / 2, cam_pcb_z]) cube([cam_pcb, cam_pcb, cam_pcb_t]);
            for (sx = [-1, 1], sy = [-1, 1]) translate([sx * cam_hole_pitch / 2, sy * cam_hole_pitch / 2, cam_pcb_z - 1]) cylinder(d = 2.2, h = 4);
        }
        translate([-cam_holder / 2, -cam_holder / 2, cam_pcb_z - 10]) cube([cam_holder, cam_holder, 10]);
        translate([-2.5, -cam_holder_ear / 2, cam_pcb_z - 3]) cube([5, cam_holder_ear, 3]);
        translate([0, 0, lens_z]) cylinder(d = cam_lens_d, h = cam_pcb_z - 10 - lens_z);
        translate([cam_pcb / 2 - 6, -cam_fpc_w / 2 - 2, cam_pcb_z + cam_pcb_t]) cube([6, cam_fpc_w + 4, cam_back_h]);   // FPC connector, +x edge
    }
}

module tm171() {
    at_tm() translate([0, 0, tm_board]) {
        difference() {
            translate([-tm_l / 2, -tm_w / 2, 0]) cube([tm_l, tm_w, tm_base_t]);
            for (sx = [-1, 1], sy = [-1, 1]) translate([tm_hole_off + sx * tm_hole_dx / 2, sy * tm_hole_dy / 2, -1]) cylinder(d = 2.1, h = 4);
        }
        translate([tm_case_off - tm_case_l / 2, -tm_case_w / 2, 0]) cube([tm_case_l, tm_case_w, tm_h]);
        translate([-tm_l / 2, -tm_usb_y[1], tm_base_t]) cube([7, tm_usb_y[1] - tm_usb_y[0], 3.2]);
        for (i = [-2 : 2]) translate([tm_l / 2 - tm_pin_in, i * 2.54, -2.5]) cylinder(d = 0.9, h = tm_base_t + 2.5 + 8.5, $fn = 8);
    }
}

module tfluna() {
    at_tfl() {
        z = floor_t + tfl_pad;
        translate([-tfl_w / 2, -tfl_body_l / 2, z]) cube([tfl_w, tfl_body_l, tfl_body_h]);
        for (s = [-1, 1]) translate([tfl_ear_x, s * tfl_hole_pitch / 2, z + tfl_ear_z]) difference() {
            hull() {
                cylinder(r = 2.25, h = tfl_ear_t);
                translate([-2.25, -s * 2.5 - 0.5, 0]) cube([4.5, 1, tfl_ear_t]);
            }
            translate([0, 0, -1]) cylinder(d = 2.2, h = tfl_ear_t + 2);
        }
        for (s = [-1, 1]) translate([tfl_lens_x, s * tfl_lens_pitch / 2, z - tfl_rim_h]) cylinder(d = tfl_lens_d, h = tfl_rim_h + eps);
        translate([-tfl_w / 2 - 6, -6, z + 3]) cube([6, 12, 6]);   // its cable plug, camera side (estimate)
    }
}

// Pi 5 with the Active Cooler, the spacers and the EKM002 HAT, in the Pi's frame.
module pi5() {
    on_pi() {
        difference() {
            cube([pi_l, pi_w, pi_t]);
            for (h = pi_holes) translate([h[0], h[1], -1]) cylinder(d = pi_hole_d, h = 4);
        }
        for (r = [pi_usbc, pi_button, pi_header, pi_rj45, pi_hdmi[0], pi_hdmi[1], pi_usb[0], pi_usb[1], pi_cam[0], pi_cam[1]]) box(r);
        translate([7.1, 49.96, pi_t]) cube([50.8, 5.08, pi_header_pin_top - pi_t]);   // header pins
        difference() {
            box(cooler);
            translate([46, -1, 0]) cube([12, 19, 30]);   // the CAM connectors stay free
        }
        for (h = pi_holes) translate([h[0], h[1], pi_t]) cylinder(d = 5, h = hat_gap);   // spacers
        translate([hat_x0, 0, pi_t + hat_gap]) difference() {
            cube([hat_l, hat_w, hat_t]);
            translate([hat_notch[0][0] - hat_x0, -1, -1]) cube([hat_notch[0][1] - hat_notch[0][0], hat_notch[1][1] + 1, hat_t + 2]);
        }
        translate([hat_x0 + 4.9, 2.6, pi_t + hat_gap + hat_t]) cube([28, 28, hat_part_h]);   // regulator, inductor, capacitors (STEP)
        for (w = hat_wago) translate([w[0][0], w[1][0], pi_t + hat_gap + hat_t]) cube([w[0][1] - w[0][0], w[1][1] - w[1][0], hat_wago_h]);
        translate([7.1, 49.96, pi_t + hat_gap + hat_t]) cube([50.8, 5.08, hat_pin_above]);   // riser pins
    }
}

// Dupont housings on the HAT's header pins the sensors use (TM171: 4, 6, 8,
// 10; TF-Luna: 2, 7, 9, 29), up to the housing's top.
dupont_pins = [2, 4, 6, 7, 8, 9, 10, 29];
module dupont() {
    on_pi() for (n = dupont_pins) {
        px = 8.37 + floor((n - 1) / 2) * 2.54;
        py = (n % 2 == 0) ? 53.77 : 51.23;
        translate([px - 1.27, py - 1.27, pi_t + hat_gap + hat_t]) cube([2.54, 2.54, hat_pin_above + dupont_h]);
    }
}
// Dupont housings on the TM171's 5 pins, with room above for the wires to bend.
module tm_dupont() {
    at_tm() translate([tm_l / 2 - tm_pin_in - 1.27, -2.5 * 2.54, tm_top + 2.5])
        cube([2.54, 5 * 2.54, 8.5 - 2.5 + dupont_h + dupont_bend]);
}

module fan30() { translate([fan_xa, fan_y0, floor_t]) cube([fan_t, fan_s, fan_s]); }

// Gland nuts inside the wall and the Ethernet plug + boot straight in line.
module glands() {
    for (y = [eth_y, pwr_y]) translate([inner_x - gland_nut_t - 0.1, y, gland_z]) rotate([0, 90, 0]) cylinder(d = gland_nut_d, h = gland_nut_t);
    translate([rj45_face + 0.1, eth_y - eth_plug[0] / 2, gland_z - eth_plug[1] / 2]) cube([inner_x - gland_nut_t - rj45_face - 0.3, eth_plug[0], eth_plug[1]]);
}

// Camera FPC along its route (0.3 thick): 16 wide at the camera, 12 at the Pi.
module fpc() {
    c = pi_cam[fpc_conn];
    t = 0.3;
    xc = px0 + mid(c[0]);
    y0 = py0 + mid(c[1]) - fpc_w_pi / 2;
    translate([cam_x - cam_fpc_w / 2, fpc_y, fpc_lo]) cube([cam_fpc_w, cam_edge_y - 0.3 - fpc_y, t]);   // under the Pi
    translate([cam_x - cam_fpc_w / 2, fpc_y, fpc_lo]) cube([cam_fpc_w, t, fpc_over - fpc_lo]);          // up the y = 0 gap
    translate([cam_x - cam_fpc_w / 2, fpc_y, fpc_over]) cube([cam_fpc_w, y0 + fpc_w_pi - fpc_y, t]);    // over the edge to the fold
    translate([cam_x - cam_fpc_w / 2, y0, fpc_over]) cube([xc - cam_x + cam_fpc_w / 2, fpc_w_pi, t]);   // along x to the notch
    translate([xc - t / 2, y0, pi_z + c[2][1] + 0.3]) cube([t, fpc_w_pi, fpc_over + t - pi_z - c[2][1] - 0.3]);   // down
}

module plunger_placed() {
    translate([-wall - plunger_head_t - 0.2, py0 + mid(pi_button[1]), pi_z + mid(pi_button[2])]) rotate([0, 90, 0]) plunger();
}

lid_gap = 0.2;
module lid_placed() { translate([0, 0, wall_h + lid_gap]) lid(); }

// ================================================================ output
module named(n) {
    if (n == "base") base();
    else if (n == "lid") lid_placed();
    else if (n == "cam") cam();
    else if (n == "tm171") tm171();
    else if (n == "tfluna") tfluna();
    else if (n == "pi") pi5();
    else if (n == "dupont") dupont();
    else if (n == "tmdupont") tm_dupont();
    else if (n == "fan") fan30();
    else if (n == "glands") glands();
    else if (n == "fpc") fpc();
    else if (n == "plunger") plunger_placed();
}

module everything(lid_too = true) {
    color("SteelBlue") base();
    if (lid_too) color("LightSteelBlue") translate([0, 0, 40]) lid_placed();   // lifted off, to show the inside
    color("DimGray") cam();
    color("Silver") tm171();
    color("Black") tfluna();
    color("ForestGreen") pi5();
    color("Orange") { dupont(); tm_dupont(); }
    color("DarkSlateGray") fan30();
    color("Goldenrod", 0.6) glands();
    color("Gold") fpc();
    color("Red") plunger_placed();
}

// Cut through the camera's axis across x, looking from the button end: the
// FPC's whole route shows.
module half() { intersection() { children(); translate([cam_x, -50, -50]) cube([400, 400, 300]); } }

if (part == "base") base();
else if (part == "lid") translate([0, 0, lid_t]) mirror([0, 0, 1]) lid();   // print top down
else if (part == "plunger") plunger();
else if (part == "insert_test") insert_test();
else if (part == "assembly") everything(true);
else if (part == "open") everything(false);
else if (part == "section") {
    color("SteelBlue") half() base();
    color("DimGray") half() cam();
    color("Black") half() tfluna();
    color("ForestGreen") half() pi5();
    color("Gold") half() fpc();
    color("Silver") half() tm171();
}
else if (part == "check") intersection() { named(check_a); translate([0, 0, 0.02]) named(check_b); }
