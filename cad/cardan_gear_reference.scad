// CardanGearLab OpenSCAD reference assembly.
//
// This file is a human-readable dimensional reference and visual cross-check.
// The watertight fabrication solids are generated only by
// generate_cardan_gear.py; this OpenSCAD model uses simplified trapezoidal
// tooth silhouettes for readability and is not the generator of record.

// Dimensions are millimetres; angles in OpenSCAD are degrees.
module_mm = 4.0;
ring_teeth = 32;
planet_teeth = 16;
ring_pitch_r = module_mm * ring_teeth / 2;      // 64
planet_pitch_r = module_mm * planet_teeth / 2;  // 32
orbit_r = ring_pitch_r - planet_pitch_r;        // 32, exactly planet_pitch_r

ring_tip_r = ring_pitch_r - module_mm;          // 60
ring_root_r = ring_pitch_r + 1.25 * module_mm;  // 69
ring_outer_r = ring_root_r + 10;                // 79 visual envelope
planet_tip_r = planet_pitch_r + module_mm;      // 36
planet_root_r = planet_pitch_r - 1.25 * module_mm; // 27

ring_h = 12;
planet_h = 9.5;
crank_h = 4;
base_h = 6;
center_post_r = 5;
crank_bore_r = 5.3;
planet_pin_r = 4;
planet_bore_r = 4.3;
pointer_r = 2;
pointer_h = 8;

// Crank pose used for visual inspection.  The exact planet rotation is -theta.
theta = 35;

function tooth_delta(a, pitch) = a - pitch * floor(a / pitch + 0.5);

// Simplified trapezoidal external planet tooth radius.
function planet_ref_r(a) =
  let(q = abs(tooth_delta(a, 360 / planet_teeth)))
    q <= 2.2 ? planet_tip_r :
    q <= 5.2 ? planet_tip_r - (planet_tip_r - planet_root_r) * (q - 2.2) / 3.0 :
               planet_root_r;

// Simplified trapezoidal internal ring boundary radius.
function ring_ref_r(a) =
  let(q = abs(tooth_delta(a, 360 / ring_teeth)))
    q <= 1.1 ? ring_tip_r :
    q <= 2.8 ? ring_tip_r + (ring_root_r - ring_tip_r) * (q - 1.1) / 1.7 :
               ring_root_r;

function planet_points() = [
  for (i = [0:planet_teeth * 16 - 1])
    let(a = 360 * i / (planet_teeth * 16), r = planet_ref_r(a))
    [r * cos(a), r * sin(a)]
];

function ring_points() = [
  for (i = [0:ring_teeth * 16 - 1])
    let(a = 360 * i / (ring_teeth * 16), r = ring_ref_r(a))
    [r * cos(a), r * sin(a)]
];

function crank_points() = [
  for (i = [0:191])
    let(a = 360 * i / 192)
    [orbit_r / 2 + 28 * cos(a), 14 * sin(a)]
];

module ring_gear_reference() {
  color([0.25, 0.48, 0.82])
  rotate([0, 0, 360 / ring_teeth / 2])
  linear_extrude(height = ring_h)
    difference() {
      circle(r = ring_outer_r, $fn = 256);
      polygon(points = ring_points());
    }
}

module planet_gear_reference() {
  color([0.92, 0.42, 0.18])
  linear_extrude(height = planet_h)
    difference() {
      polygon(points = planet_points());
      circle(r = planet_bore_r, $fn = 128);
    }
  // Pitch-circle pointer at local +X, radius exactly planet_pitch_r.
  color([0.95, 0.78, 0.15])
  translate([planet_pitch_r, 0, planet_h - 1])
    cylinder(r = pointer_r, h = pointer_h + 1, $fn = 72);
}

module crank_arm_reference() {
  color([0.30, 0.72, 0.48])
  linear_extrude(height = crank_h)
    difference() {
      polygon(points = crank_points());
      circle(r = crank_bore_r, $fn = 128);
    }
  color([0.18, 0.50, 0.34])
  translate([orbit_r, 0, crank_h - 0.8])
    cylinder(r = planet_pin_r, h = 11.6, $fn = 72);
  // Low shoulder that carries the planet bottom at its nominal z plane.
  color([0.22, 0.58, 0.40])
  translate([orbit_r, 0, crank_h - 0.8])
    cylinder(r = 6, h = 1.4, $fn = 72);
}

module base_reference() {
  fence_inner = ring_outer_r + 0.35;
  fence_outer = fence_inner + 2.8;
  half_extent = fence_outer + 3.85;
  color([0.62, 0.62, 0.66])
  translate([-half_extent, -half_extent, 0])
    cube([2 * half_extent, 2 * half_extent, base_h], center = false);
  color([0.50, 0.50, 0.54])
  translate([0, 0, base_h - 0.4])
    cylinder(r = center_post_r, h = 10.2 - (base_h - 0.4), $fn = 96);
  color([0.54, 0.54, 0.58])
  translate([0, 0, base_h - 0.2])
    linear_extrude(height = 1.6)
      difference() {
        circle(r = fence_outer, $fn = 192);
        circle(r = fence_inner, $fn = 192);
      }
}

module cardan_assembly_reference() {
  base_reference();
  translate([0, 0, 6])
    ring_gear_reference();

  // Crank arm rotates through theta about the central post.
  translate([0, 0, 6])
    rotate([0, 0, theta])
      crank_arm_reference();

  // Planet center orbits at radius r while the planet spins by exactly -theta.
  translate([orbit_r * cos(theta), orbit_r * sin(theta), 10.6])
    rotate([0, 0, -theta])
      planet_gear_reference();
}

// Show the assembly by default.  Use OpenSCAD variables or module calls to
// inspect individual reference parts.
cardan_assembly_reference();
