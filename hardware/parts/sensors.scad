// Bought parts shared by the front unit housings (hardware/front_unit/,
// hardware/front_unit_pi5/): OV9281 camera, TM171, TF-Luna. Every
// dimension in mm with its source.

// ---------------------------------------------------------------- OV9281
// external/CAM-OV9281RAW-V2/CAM-OV9281RAW V2 User Manual V1.4.pdf, p.6,
// and "Lens drawing/Lens Mount.png", "Lens drawing/Lens.png".
cam_pcb        = 32.0;   // square PCB
cam_pcb_t      = 1.6;
cam_hole_pitch = 28.0;   // 4 holes on a 28 x 28 square
cam_holder     = 17.1;   // M12 holder body, square
cam_holder_ear = 24.2;   // over its two ears
cam_lens_d     = 14.0;   // lens front
// Lens front to the PCB's holder-side face, lens focused (calipers, 2026-11-25).
cam_lens_drop  = 25.0;
// FPC connector top to the PCB's holder-side face is 4 mm (calipers,
// 2026-11-25), so this much above the back.
cam_back_h     = 4.0 - cam_pcb_t;
cam_fpc_w      = 16.0;
cam_fov_half   = 74;     // 148 deg diagonal FoV
cam_focus_d    = 22.0;   // floor hole round the lens: room for fingers to turn it (user, 2026-11-26)
cam_corner_t   = 1.6;    // locating corners round the PCB: wall, legs, height above the PCB underside
cam_corner_leg = 5.0;
cam_corner_h   = 1.5;
tfl_cable_gap  = 6.5;    // camera PCB edge to TF-Luna body: its cable leaves on that side (user, 2026-11-26: 5 mm more)

// ---------------------------------------------------------------- TM171
// docs/datasheets/TransducerM_TM151_TM171_Datasheet_EN_V116-R.pdf, p.7,
// and SYD's STEP models of the core and the baseboard, combined by
// tm171_combine.py (external/syd_dynamics/TransducerM_TM171_Combined.*).
// Measured on the models; "offset" is towards the pin edge (+x).
tm_l      = 40.0;   // baseboard, along the TM171's x axis (pins at +x)
tm_w      = 34.0;
tm_h      = 12.6;   // baseboard + core
tm_base_t = 1.6;
tm_case_l = 26.0;   // aluminium core, along x
tm_case_w = 30.0;
tm_case_off = 0.7;  // core centre from the board centre
// Baseboard mounting holes, Ø2.1 (M2), at the board's corners.
tm_hole_dx  = 31.0;   // along x
tm_hole_dy  = 30.0;   // along y
tm_hole_off = 0.406;  // pattern centre from the board centre
tm_pin_in   = 2.44;   // 5 pins at 2.54, Ø1.2 holes, this far in from the +x edge
// USB-C on the top side at the -x edge, from y = -10.52 to -1.88 in the
// TM171's y (its y is the box's +y when it lies case up, x along the box),
// 3.2 high.
tm_usb_y  = [1.88, 10.52];   // magnitudes, on the -y side

// ---------------------------------------------------------------- TF-Luna
// docs/datasheets/SJ-PM-TF-Luna_A05_Product_Manual.pdf, p.11, fig. 3, and
// the user (2026-11-25): the ears are flush with the back (connector side).
tfl_l          = 35.0;   // over the ears
tfl_body_l     = 26.5;   // body, along the lens row
tfl_w          = 21.25;
tfl_body_h     = 12.0;   // front face to back
tfl_rim_h      = 1.5;    // lens rims proud of the front face (13.5 overall)
tfl_lens_d     = 10.5;
tfl_lens_pitch = 10.5;   // emitter and receiver side by side along l
tfl_lens_off   = 9.0;    // lens centres from one long edge (that edge faces the camera)
tfl_hole_pitch = 30.5;
tfl_ear_t      = 2.0;
tfl_ear_z      = tfl_body_h - tfl_ear_t;   // ear underside above the front face
tfl_ear_off    = tfl_lens_off;   // ear holes on the lens centreline (user, 2026-11-25)

