// StrandbeestLab parametric OpenSCAD reference model.
// Units are millimetres. This file uses only OpenSCAD core primitives and no external libraries.
// The checked-in binary STLs are emitted authoritatively by
// generate_strandbeest.py; this reference is provided for inspection,
// modification, and optional rendering in a locally installed OpenSCAD.

// Theo Jansen's dimensionless "holy numbers" at a uniform scale of 1 mm/unit.
a = 38.0;
b = 41.5;
c = 39.3;
d = 40.1;
e = 55.8;
f = 39.4;
g = 36.7;
h = 65.7;
i_len = 49.0;
j = 50.0;
k = 61.9;
l = 7.8;
m = 15.0;

// Shared manufacturing dimensions.  The radial running clearance is 0.32 mm,
// and adjacent z tiers retain a 0.40 mm air gap.
pin_nominal_d = 5.0;
pin_radial_clearance = 0.32;
bore_d = pin_nominal_d + 2.0 * pin_radial_clearance;
link_thickness = 2.4;
link_boss_r = 5.8;
tier_pitch = 2.8;
base_thickness = 4.0;
base_to_tier0_gap = 0.6;
crank_wheel_r = 22.5;
bed_x = 180;
bed_y = 180;

// Tier order used by the collision audit.  The crank wheel plus ten binary
// bars occupy eleven unique horizontal motion-plane tiers.
tier_crank_m = 0;
tier_j = 1;
tier_b = 2;
tier_e = 3;
tier_d = 4;
tier_k = 5;
tier_c = 6;
tier_f = 7;
tier_g = 8;
tier_i = 9;
tier_h = 10;

function tier_bottom(tier) = base_thickness + base_to_tier0_gap + tier * tier_pitch;

// Frame and tabletop-stand placement.  O is the crank axle; Y=(-a,-l) is the
// fixed frame pivot.  The horizontal plate coordinates match the Python model.
origin_x = 120.0;
origin_y = 108.0;
base_width = 150.0;
base_height = 160.0;
Y = [-a, -l];

echo("StrandbeestLab reference: exact scaled Jansen holy numbers");
echo("a,b,c,d,e,f,g,h,i,j,k,l,m", a,b,c,d,e,f,g,h,i_len,j,k,l,m);
echo("fixed pivot OY", sqrt(a*a + l*l));
echo("bed budget", bed_x, bed_y);

// OpenSCAD trigonometric functions use degrees, matching this theta input.
function zpos(theta) = [m * cos(theta), m * sin(theta)];

// Intersect circles center p radius r and center q radius s.  sign=+1 chooses
// the first perpendicular branch; sign=-1 chooses the opposite branch.  Branch
// signs are fixed for the continuous Jansen assembly: X=-, W=+, V=+, U=-, T=-.
function circle_intersection(p, r, q, s, sign) =
  let(
    dx = q[0] - p[0],
    dy = q[1] - p[1],
    dist = sqrt(dx * dx + dy * dy),
    along = (r * r - s * s + dist * dist) / (2.0 * dist),
    height = sqrt(max(0.0, r * r - along * along)),
    xm = p[0] + along * dx / dist,
    ym = p[1] + along * dy / dist,
    ox = -dy / dist * height,
    oy = dx / dist * height
  )
  [xm + sign * ox, ym + sign * oy];

function xpos(theta) = circle_intersection(zpos(theta), j, Y, b, -1);
function wpos(theta) = circle_intersection(zpos(theta), k, Y, c, 1);
function vpos(theta) = circle_intersection(Y, d, xpos(theta), e, 1);
function upos(theta) = circle_intersection(vpos(theta), f, wpos(theta), g, -1);
function tpos(theta) = circle_intersection(upos(theta), h, wpos(theta), i_len, -1);

module capsule2d(span, radius) {
  hull() {
    circle(r=radius, $fn=48);
    translate([span, 0, 0]) circle(r=radius, $fn=48);
  }
}

module binary_link(span) {
  difference() {
    linear_extrude(height=link_thickness, convexity=4)
      capsule2d(span, link_boss_r);
    translate([0, 0, -0.05])
      cylinder(h=link_thickness + 0.1, d=bore_d, $fn=64);
    translate([span, 0, -0.05])
      cylinder(h=link_thickness + 0.1, d=bore_d, $fn=64);
  }
}

module crank_wheel() {
  difference() {
    cylinder(h=link_thickness, r=crank_wheel_r, $fn=96);
    translate([0, 0, -0.05])
      cylinder(h=link_thickness + 0.1, d=bore_d, $fn=64);
    translate([m, 0, -0.05])
      cylinder(h=link_thickness + 0.1, d=bore_d, $fn=64);
  }
}

module rounded_rectangle2d(width, height, radius) {
  hull() {
    translate([radius, radius, 0]) circle(r=radius, $fn=32);
    translate([width - radius, radius, 0]) circle(r=radius, $fn=32);
    translate([width - radius, height - radius, 0]) circle(r=radius, $fn=32);
    translate([radius, height - radius, 0]) circle(r=radius, $fn=32);
  }
}

// Dense-sample minimum foot height and horizontal foot span at scale 1.  These
// values match dimensions.json and are used only to position the recessed
// stance datum groove; they do not alter the exact linkage proportions.
foot_min_y = -91.83388643814993;
foot_min_x = -71.52154413180659;
foot_max_x = -3.6131423308729715;
groove_width = 0.9;
groove_depth = 0.45;
groove_margin = 5.0;
groove_y = origin_y + foot_min_y;
groove_xmin = origin_x + foot_min_x - groove_margin;
groove_xmax = origin_x + foot_max_x + groove_margin;

module tabletop_stand() {
  difference() {
    linear_extrude(height=base_thickness, convexity=6)
      rounded_rectangle2d(base_width, base_height, 8.0);
    translate([origin_x, origin_y, -0.05])
      cylinder(h=base_thickness + 0.1, d=bore_d, $fn=64);
    translate([origin_x - a, origin_y - l, -0.05])
      cylinder(h=base_thickness + 0.1, d=bore_d, $fn=64);
    translate([groove_xmin, groove_y - groove_width / 2.0, base_thickness - groove_depth])
      cube([groove_xmax - groove_xmin, groove_width, groove_depth + 0.1], center=false);
  }
}

module bar_between(p, q, span, tier) {
  translate([origin_x + p[0], origin_y + p[1], tier_bottom(tier)])
    rotate([0, 0, atan2(q[1] - p[1], q[0] - p[0])])
      binary_link(span);
}

module assembly_pose(theta=38.0) {
  O = [0, 0];
  Z = zpos(theta);
  X = xpos(theta);
  W = wpos(theta);
  V = vpos(theta);
  U = upos(theta);
  T = tpos(theta);

  tabletop_stand();
  translate([origin_x, origin_y, tier_bottom(tier_crank_m)])
    rotate([0, 0, theta])
      crank_wheel();
  bar_between(Z, X, j, tier_j);
  bar_between(Y, X, b, tier_b);
  bar_between(X, V, e, tier_e);
  bar_between(Y, V, d, tier_d);
  bar_between(Z, W, k, tier_k);
  bar_between(Y, W, c, tier_c);
  bar_between(V, U, f, tier_f);
  bar_between(W, U, g, tier_g);
  bar_between(W, T, i_len, tier_i);
  bar_between(U, T, h, tier_h);
}

module links_print_plate() {
  translate([10, 12, 0]) binary_link(h);
  translate([94, 12, 0]) binary_link(k);
  translate([10, 28, 0]) binary_link(e);
  translate([94, 28, 0]) binary_link(j);
  translate([10, 44, 0]) binary_link(i_len);
  translate([94, 44, 0]) binary_link(b);
  translate([10, 60, 0]) binary_link(d);
  translate([94, 60, 0]) binary_link(f);
  translate([10, 76, 0]) binary_link(c);
  translate([94, 76, 0]) binary_link(g);
}

module slotted_pin(shaft_top=10.0) {
  z_slot = shaft_top - 5.0;
  z_top = shaft_top + 2.0;
  difference() {
    union() {
      cylinder(h=1.2, d=8.4, $fn=72);
      translate([0, 0, 1.2])
        cylinder(h=max(0.1, z_slot - 1.2), d=pin_nominal_d, $fn=72);
      translate([0, 0, z_slot])
        cylinder(h=shaft_top - 0.6 - z_slot, d=pin_nominal_d, $fn=72);
      translate([0, 0, shaft_top - 0.6])
        cylinder(h=0.25, d1=pin_nominal_d, d2=pin_nominal_d - 0.36, $fn=72);
      translate([0, 0, shaft_top - 0.35])
        cylinder(h=1.1, d=pin_nominal_d - 0.36, $fn=72);
      translate([0, 0, shaft_top + 0.75])
        cylinder(h=0.67, d1=pin_nominal_d - 0.36, d2=pin_nominal_d + 0.90, $fn=72);
      translate([0, 0, shaft_top + 1.42])
        cylinder(h=0.18, d1=pin_nominal_d + 0.90, d2=pin_nominal_d - 0.30, $fn=72);
      translate([0, 0, z_top - 0.4])
        cylinder(h=0.4, d1=pin_nominal_d - 0.30, d2=pin_nominal_d - 1.40, $fn=72);
    }
    translate([0, 0, z_slot - 1.4])
      cylinder(h=z_top - z_slot + 1.5, r=0.9, $fn=48);
    for (quadrant = [0:3]) {
      rotate([0, 0, quadrant * 90])
        translate([-0.2, -1.0, z_slot])
          cube([5.0, 2.0, z_top - z_slot + 0.2], center=false);
      rotate([0, 0, quadrant * 90 + 80])
        translate([-0.2, -1.0, z_slot])
          cube([5.0, 2.0, z_top - z_slot + 0.2], center=false);
    }
  }
}

module spacer_collar(height_mm) {
  difference() {
    cylinder(h=height_mm, d=8.1, $fn=64);
    translate([0, 0, -0.05])
      cylinder(h=height_mm + 0.1, d=5.7, $fn=64);
  }
}

module pins_print_plate() {
  translate([12, 12, 0]) slotted_pin(10.0);   // fixed O axle
  translate([24, 12, 0]) slotted_pin(25.0);   // fixed Y frame
  translate([36, 12, 0]) slotted_pin(17.5);   // crank pin Z
  translate([48, 12, 0]) slotted_pin(10.0);   // X
  translate([60, 12, 0]) slotted_pin(15.0);   // W
  translate([72, 12, 0]) slotted_pin(15.0);   // V
  translate([84, 12, 0]) slotted_pin(12.0);   // U
  translate([96, 12, 0]) slotted_pin(10.0);   // T
  translate([108, 12, 0]) slotted_pin(15.0);  // spare long
  translate([120, 12, 0]) slotted_pin(10.0);  // spare short

  // Exact spacer assortment positions matching generate_strandbeest.py:
  // ten 0.4 mm shims, five 3.2 mm spacers, and two each of the other sizes.
  for (idx = [0:9]) translate([12 + idx * 12, 30, 0]) spacer_collar(0.4);
  translate([132, 30, 0]) spacer_collar(3.2);
  translate([144, 30, 0]) spacer_collar(3.2);
  for (idx = [0:2]) translate([12 + idx * 12, 46, 0]) spacer_collar(3.2);
  translate([48, 46, 0]) spacer_collar(6.0);
  translate([60, 46, 0]) spacer_collar(6.0);
  translate([72, 46, 0]) spacer_collar(8.8);
  translate([84, 46, 0]) spacer_collar(8.8);
  translate([96, 46, 0]) spacer_collar(6.2);
  translate([108, 46, 0]) spacer_collar(6.2);
  translate([120, 46, 0]) spacer_collar(0.6);
  translate([132, 46, 0]) spacer_collar(0.6);
}

module crank_printable() {
  translate([30, 30, 0]) crank_wheel();
}

// Render one artifact at a time. Override with, for example:
//   openscad -D 'part="links"' -o links.stl strandbeest_reference.scad
// Valid values are assembly, stand, links, crank, and pins.
part = "assembly";

if (part == "assembly") {
  assembly_pose(38.0);
} else if (part == "stand") {
  tabletop_stand();
} else if (part == "links") {
  links_print_plate();
} else if (part == "crank") {
  crank_printable();
} else if (part == "pins") {
  pins_print_plate();
} else {
  echo("unknown part selector; expected assembly, stand, links, crank, or pins", part);
}
