// HeadMouse case + glasses clip, OpenSCAD (https://openscad.org)
//
// Layout inside the box (bottom to top):
//   battery -> Kapton tape -> XIAO board (components up, USB-C facing the -X end) -> lid with button
// The clip is on the bottom of the box and grips the glasses temple arm, which runs along X.
//
// MEASURE BEFORE PRINTING: battery size, temple arm thickness and height (calipers).
// Print: PETG or PLA, 0.4 mm nozzle, 0.12-0.16 mm layers. Print box with the clip facing up
// (rotate 180 about X in the slicer) and supports only under the USB-C cutout, or print as-is with
// tree supports under the clip. Print the lid flat, top side down.
//
// Export each part: set PART below to "box", "lid", "test_clip" or "all", then F6 + F7 (STL).

PART = "all";

/* ---------- parts inside ---------- */
board_l = 21.0;     // XIAO length (USB-C end to antenna end)
board_w = 17.8;
board_t = 1.2;      // PCB thickness
comp_h  = 3.3;      // tallest part above PCB (USB-C connector)

bat_l = 20.0;       // battery length  (SparkFun PRT-13852: measure yours)
bat_w = 12.0;
bat_t = 4.5;        // include the protection board bulge

tape_t = 0.3;       // Kapton between battery and board
fit    = 0.3;       // clearance per side

/* ---------- walls ---------- */
wall  = 0.8;        // 2 perimeters at 0.4 mm
floor_t = 0.8;
lid_t = 0.8;
lid_rim_h = 1.2;    // rim that presses into the box
lid_fit = 0.15;

/* ---------- openings ---------- */
usb_w = 9.4;        // USB-C plug body is about 8.4 x 2.6
usb_h = 3.6;
btn_d = 2.6;        // Omron B3U-1000P actuator is 1.5 mm; hole lets a fingernail press it
btn_x = 15.0;       // button position on lid, measured from the USB end of the inside
btn_y = 0;          // from center line
led_d = 1.6;        // window over the XIAO LEDs (near the USB end); check position on your board
led_x = 4.0;
led_y = -5.0;

/* ---------- clip ---------- */
temple_t = 3.0;     // temple arm thickness (head side to outside), measure
temple_h = 6.0;     // temple arm height (top edge to bottom edge), measure
clip_grip = 0.15;   // make the channel this much tighter than the arm
clip_wall = 1.2;
clip_lip  = 0.7;    // how far the lips curl over the inner face of the arm
clip_len  = 18.0;   // length along the arm

/* ---------- derived ---------- */
in_l = max(board_l, bat_l) + 2 * fit;
in_w = max(board_w, bat_w) + 2 * fit;
in_h = bat_t + tape_t + board_t + comp_h + 0.4;
out_l = in_l + 2 * wall;
out_w = in_w + 2 * wall;
out_h = in_h + floor_t;            // lid sits on top, adds lid_t
pcb_z = floor_t + bat_t + tape_t;  // bottom of PCB

echo(str("Outside size with lid: ", out_l, " x ", out_w, " x ", out_h + lid_t, " mm, ",
         round(out_l * out_w * (out_h + lid_t) / 100) / 10, " cm3 (clip not included)"));

$fn = 40;

module box() {
  difference() {
    translate([-out_l / 2, -out_w / 2, 0]) cube([out_l, out_w, out_h]);
    // cavity
    translate([-in_l / 2, -in_w / 2, floor_t]) cube([in_l, in_w, in_h + 1]);
    // USB-C opening on the -X wall, centered on the connector
    translate([-out_l / 2 - 1, -usb_w / 2, pcb_z + board_t + comp_h / 2 - usb_h / 2])
      cube([wall + 2, usb_w, usb_h]);
  }
  // ledges the PCB rests on, so the board does not press on the battery
  for (s = [-1, 1])
    translate([-in_l / 2, s > 0 ? in_w / 2 - 1.0 : -in_w / 2, floor_t])
      cube([in_l, 1.0, bat_t + tape_t]);
  translate([0, 0, 0]) mirror([0, 0, 1]) clip();
}

module lid() {
  difference() {
    union() {
      translate([-out_l / 2, -out_w / 2, 0]) cube([out_l, out_w, lid_t]);
      // rim that fits inside the box opening
      difference() {
        translate([-in_l / 2 + lid_fit, -in_w / 2 + lid_fit, -lid_rim_h])
          cube([in_l - 2 * lid_fit, in_w - 2 * lid_fit, lid_rim_h]);
        translate([-in_l / 2 + lid_fit + wall, -in_w / 2 + lid_fit + wall, -lid_rim_h - 1])
          cube([in_l - 2 * lid_fit - 2 * wall, in_w - 2 * lid_fit - 2 * wall, lid_rim_h + 1]);
      }
    }
    // button hole
    translate([-in_l / 2 + btn_x, btn_y, -5]) cylinder(d = btn_d, h = 10);
    // LED window
    translate([-in_l / 2 + led_x, led_y, -5]) cylinder(d = led_d, h = 10);
  }
}

// C-shaped channel that snaps over the temple arm. Arm runs along X.
// Built pointing +Z from z=0; box() mirrors it to hang below the box floor.
module clip() {
  ch_w = temple_h - clip_grip;          // channel width (Y) = arm height
  ch_d = temple_t - clip_grip;          // channel depth (Z) = arm thickness
  ow = ch_w + 2 * clip_wall;
  difference() {
    translate([-clip_len / 2, -ow / 2, 0]) cube([clip_len, ow, ch_d + clip_wall]);
    // channel
    translate([-clip_len / 2 - 1, -ch_w / 2, 0]) cube([clip_len + 2, ch_w, ch_d]);
    // opening between the lips
    translate([-clip_len / 2 - 1, -ch_w / 2 + clip_lip, ch_d - 0.01])
      cube([clip_len + 2, ch_w - 2 * clip_lip, clip_wall + 1]);
  }
}

// Short clip on a small plate: print a few with different temple_t / temple_h to find the fit.
module test_clip() {
  translate([-clip_len / 2, -(temple_h + 2 * clip_wall) / 2, 0])
    cube([clip_len, temple_h + 2 * clip_wall, 1]);
  translate([0, 0, 1]) clip();
}

if (PART == "box") box();
else if (PART == "lid") lid();
else if (PART == "test_clip") test_clip();
else {
  box();
  translate([0, out_w + 5, 0]) lid();
  translate([0, -out_w - 10, 0]) test_clip();
}
