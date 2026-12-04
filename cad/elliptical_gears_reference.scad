// EllipticalGearLab - OpenSCAD reference model
// Units: millimetres.  Angles in OpenSCAD trigonometric functions are degrees.
// This is a dependency-free parametric reference; the Python generator is the
// authoritative producer of the committed binary STL meshes.

a = 35.0;                  // semi-major axis
e = 0.32;                  // eccentricity
tooth_count = 25;          // odd count for half-pitch focal symmetry
gear_thickness = 8.0;
samples = 240;             // increase for a smoother reference render
tooth_addendum = 0.65;
tooth_dedendum = 1.15;
tooth_width_fraction = 0.34;
tooth_transition_fraction = 0.10;
post_radius = 5.0;
radial_axle_clearance = 0.35;
bore_radius = post_radius + radial_axle_clearance;
plate_length = 136.0;
plate_width = 82.0;
plate_thickness = 5.0;
post_height = 11.0;

pi = 3.141592653589793;
b = a * sqrt(1 - e * e);
// Approximate perimeter by the same fixed Simpson rule used in the Python
// implementation.  For e=0.32 this is accurate well beyond FDM tolerance.
function elliptic_integrand_cos_deg(x) = sqrt(1 - e*e*pow(cos(x), 2));
function list_sum(xs, i=0) = i >= len(xs) ? 0 : xs[i] + list_sum(xs, i+1);
function simpson_arc_u_deg(u, panels=128) =
    let(h = u / panels)
    a * (pi / 180) * (h / 3) * (
        elliptic_integrand_cos_deg(0) + elliptic_integrand_cos_deg(u)
        + 4 * list_sum([for (i = [1:2:panels-1]) elliptic_integrand_cos_deg(i*h)])
        + 2 * list_sum([for (i = [2:2:panels-2]) elliptic_integrand_cos_deg(i*h)])
    );
perimeter = 2 * simpson_arc_u_deg(180);
circular_pitch = perimeter / tooth_count;

function focal_radius(beta) = a * (1 - e*e) / (1 - e*cos(beta));
function positive_angle(x) = x < 0 ? x + 360 : x;
function eccentric_from_focal_beta(beta) =
    let(r = focal_radius(beta),
        x = r * cos(beta),
        y = r * sin(beta))
    positive_angle(atan2(y / b, (x - a*e) / a));
function arc_from_focal_beta(beta) = simpson_arc_u_deg(eccentric_from_focal_beta(beta));

function smoothstep(t) = let(x=min(1,max(0,t))) x*x*(3-2*x);
function fractional(x) = x - floor(x);
function tooth_offset_arc(s) =
    let(q = fractional(s / circular_pitch),
        d = min(q, 1-q),
        hw = 0.5 * tooth_width_fraction,
        tr = tooth_transition_fraction)
    d <= hw ? tooth_addendum :
    d >= hw + tr ? -tooth_dedendum :
    tooth_addendum + (-tooth_dedendum - tooth_addendum) * smoothstep((d-hw)/tr);

function outline_point(i) =
    let(beta = 360 * i / samples,
        rr = focal_radius(beta) + tooth_offset_arc(arc_from_focal_beta(beta)))
    [rr * cos(beta), rr * sin(beta)];

module elliptical_gear() {
    difference() {
        linear_extrude(height=gear_thickness, convexity=10)
            polygon(points=[for (i=[0:samples-1]) outline_point(i)]);
        translate([0,0,-0.1])
            cylinder(h=gear_thickness+0.2, r=bore_radius, $fn=96);
    }
}

module base_plate() {
    translate([0,0,plate_thickness/2])
        cube([plate_length, plate_width, plate_thickness], center=true);
    for (x = [-a, a])
        translate([x,0,plate_thickness])
            cylinder(h=post_height, r=post_radius, $fn=96);
}

// Reference layout.  Export individual parts separately for printing.
module layout_reference() {
    color("tomato") elliptical_gear();
    color("orange") translate([0,95,0]) elliptical_gear();
    color("dimgray") translate([0,-105,0]) base_plate();
}

layout_reference();
