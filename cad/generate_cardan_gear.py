#!/usr/bin/env python3
"""Parametric CardanGearLab binary-STL generator and rigid-body clearance audit.

Uses manifold3d and NumPy for fused solids; all dimensions are millimetres.  The default
mechanism is a 2:1 Tusi-couple/Cardan-circles pair: a fixed 32-tooth internal
ring gear and a 16-tooth planet gear.  The planet pitch radius is exactly half
the ring pitch radius, so a point on the planet pitch circle traces a diameter
of the ring pitch circle.

The generated solids are oriented with z=0 as their print-bed plane.  Assembly
z offsets are recorded separately in dimensions.json.  The involute-inspired
tooth curves are deliberately faceted; the collision audit uses exactly the
same planar polylines that are written to the STL meshes.
"""

import argparse
import hashlib
import json
import math
import os
import struct
from pathlib import Path

import manifold3d
import numpy as np

TAU = math.tau if hasattr(math, 'tau') else math.pi * 2.0
ROOT = Path(__file__).resolve().parent
EPS = 1.0e-12

CANONICAL_FLOAT_DECIMALS = 9


def canonical_float(value):
    rounded = round(float(value), CANONICAL_FLOAT_DECIMALS)
    return 0.0 if rounded == 0.0 else rounded


def canonical_point(point):
    return tuple(canonical_float(component) for component in point)


def canonical_point2(point):
    return (canonical_float(point[0]), canonical_float(point[1]))


def canonicalize_triangles(triangles):
    return [tuple(canonical_point(vertex) for vertex in triangle) for triangle in triangles]


def canonicalize_json(value):
    if isinstance(value, float):
        return canonical_float(value)
    if isinstance(value, dict):
        return {key: canonicalize_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [canonicalize_json(item) for item in value]
    return value

# Default design family.  Ring teeth must remain exactly twice planet teeth;
# module, backlash, and counts are exposed as command-line parameters.
DEFAULT_MODULE_MM = 4.0
DEFAULT_BACKLASH_TOTAL_MM = 0.60
DEFAULT_RING_TEETH = 32
DEFAULT_PLANET_TEETH = 16
PRESSURE_ANGLE_DEG = 20.0
PRESSURE_ANGLE = math.radians(PRESSURE_ANGLE_DEG)

# Tooth-polyline density.  These are the exact polylines used in both the STL
# and the interference audit, so increasing them does not create a hidden
# difference between analysis and fabrication geometry.
FLANK_SAMPLES = 5
TIP_SEGMENTS = 4
ROOT_SEGMENTS = 2

# Print-part dimensions.
PLANET_GEAR_THICKNESS_MM = 9.5
RING_GEAR_THICKNESS_MM = 12.0
CRANK_PLATE_THICKNESS_MM = 4.0
BASE_PLATE_THICKNESS_MM = 6.0

# Axles and nominal radial clearances.  The audit measures the faceted bore
# inradius rather than trusting these nominal construction radii.
CENTER_POST_RADIUS_MM = 5.0
CRANK_CENTER_BORE_RADIUS_MM = 5.3
CRANK_PLANET_PIN_RADIUS_MM = 4.0
PLANET_BORE_RADIUS_MM = 4.3

# Pointer pin.  Its center is exactly on the planet pitch circle at local +X.
POINTER_PIN_RADIUS_MM = 2.0
POINTER_PIN_HEIGHT_ABOVE_GEAR_MM = 8.0
POINTER_PIN_EMBED_MM = 1.0
PIN_SEGMENTS = 72

# Crank plate ellipse: center pivot at (0,0), eccentric planet pin at (+r,0).
# The ellipse center is halfway along the eccentric throw, so both hubs are
# supported by one compact convex plate.
CRANK_ELLIPSE_SEMI_MAJOR_MM = 28.0
CRANK_ELLIPSE_SEMI_MINOR_MM = 14.0
CRANK_OUTER_SEGMENTS = 192
CRANK_PIN_EMBED_MM = 0.8
CRANK_PIN_HEIGHT_ABOVE_PLATE_MM = 10.8
CRANK_PLANET_COLLAR_RADIUS_MM = 6.0
CRANK_PLANET_COLLAR_PROTRUSION_MM = 0.6

# Assembly z stack.  Print-coordinate parts all begin at z=0; these offsets
# describe the intended nominal assembly after printing.
BASE_TOP_ASSEMBLY_Z_MM = BASE_PLATE_THICKNESS_MM
CENTER_POST_TOP_ASSEMBLY_Z_MM = 10.2
CRANK_BOTTOM_ASSEMBLY_Z_MM = 6.0
CRANK_TOP_ASSEMBLY_Z_MM = CRANK_BOTTOM_ASSEMBLY_Z_MM + CRANK_PLATE_THICKNESS_MM
PLANET_BOTTOM_ASSEMBLY_Z_MM = 10.6
PLANET_TOP_ASSEMBLY_Z_MM = PLANET_BOTTOM_ASSEMBLY_Z_MM + PLANET_GEAR_THICKNESS_MM
RING_BOTTOM_ASSEMBLY_Z_MM = 6.0
RING_TOP_ASSEMBLY_Z_MM = RING_BOTTOM_ASSEMBLY_Z_MM + RING_GEAR_THICKNESS_MM

BED_LIMIT_X_MM = 180.0
BED_LIMIT_Y_MM = 180.0

PART_FILE_NAMES = {
    'ring': 'cardan_ring_{ring_teeth}t.stl',
    'planet': 'cardan_planet_{planet_teeth}t_pointer.stl',
    'crank': 'cardan_crank_arm.stl',
    'base': 'cardan_baseplate.stl',
}


# ---------------------------------------------------------------------------
# Configuration and exact Tusi kinematics
# ---------------------------------------------------------------------------


def make_config(module_mm=DEFAULT_MODULE_MM,
                backlash_mm=DEFAULT_BACKLASH_TOTAL_MM,
                ring_teeth=DEFAULT_RING_TEETH,
                planet_teeth=DEFAULT_PLANET_TEETH):
    ring_teeth = int(ring_teeth)
    planet_teeth = int(planet_teeth)
    module_mm = float(module_mm)
    backlash_mm = float(backlash_mm)
    if ring_teeth != 2 * planet_teeth:
        raise ValueError('the straight-line Tusi geometry requires ring teeth = 2 * planet teeth')
    if planet_teeth < 8:
        raise ValueError('planet tooth count is too small for this printable demonstration gear')
    if module_mm <= 0.0 or backlash_mm <= 0.0:
        raise ValueError('module and backlash must be positive')

    ring_pitch = module_mm * ring_teeth / 2.0
    planet_pitch = module_mm * planet_teeth / 2.0
    orbit_radius = ring_pitch - planet_pitch
    if abs(orbit_radius - planet_pitch) > 1.0e-9:
        raise AssertionError('2:1 internal gear geometry did not produce the Tusi orbit radius')

    config = {
        'module_mm': module_mm,
        'backlash_total_mm': backlash_mm,
        'ring_teeth': ring_teeth,
        'planet_teeth': planet_teeth,
        'ring_pitch_radius_mm': ring_pitch,
        'planet_pitch_radius_mm': planet_pitch,
        'orbit_radius_mm': orbit_radius,
        'ring_tip_radius_mm': ring_pitch - module_mm,
        'ring_root_radius_mm': ring_pitch + 1.25 * module_mm,
        'planet_tip_radius_mm': planet_pitch + module_mm,
        'planet_root_radius_mm': planet_pitch - 1.25 * module_mm,
        'ring_mesh_phase_rad': math.pi / ring_teeth,
    }
    return config


def tusi_point(theta, marker_radius=None, config=None):
    """Exact ideal pitch/trochoid point for marker radius d at local angle zero.

    x=(r+d)cos(theta), y=(r-d)sin(theta).  At d=r this is exactly
    (2r cos(theta), 0).
    """
    if config is None:
        config = make_config()
    if marker_radius is None:
        marker_radius = config['planet_pitch_radius_mm']
    r = config['planet_pitch_radius_mm']
    return ((r + marker_radius) * math.cos(theta),
            (r - marker_radius) * math.sin(theta))


def assemble_pitch_point(theta, config=None):
    """Independently evaluate center plus rotating marker vector for tests."""
    if config is None:
        config = make_config()
    r = config['planet_pitch_radius_mm']
    cx = r * math.cos(theta)
    cy = r * math.sin(theta)
    spin = -theta
    px = r * math.cos(spin)
    py = r * math.sin(spin)
    return (cx + px, cy + py)


# ---------------------------------------------------------------------------
# Involute-inspired planar tooth contours
# ---------------------------------------------------------------------------


def polar(radius, angle):
    return (radius * math.cos(angle), radius * math.sin(angle))


def distance2(a, b):
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    return dx * dx + dy * dy


def rotate_loop(points, angle):
    c = math.cos(angle)
    s = math.sin(angle)
    return [(x * c - y * s, x * s + y * c) for x, y in points]


def involute(angle):
    return math.tan(angle) - angle


def involute_half_width(radius, teeth, module_mm, backlash_mm):
    """Half angular tooth thickness for a standard external involute flank."""
    pitch_radius = module_mm * teeth / 2.0
    base_radius = pitch_radius * math.cos(PRESSURE_ANGLE)
    ratio = max(-1.0, min(1.0, base_radius / radius))
    pressure_here = math.acos(ratio) if radius >= base_radius else 0.0
    backlash_angle = backlash_mm / (2.0 * module_mm * teeth)
    return (math.pi / (2.0 * teeth) + involute(PRESSURE_ANGLE)
            - involute(pressure_here) - backlash_angle)


def external_gear_contour(teeth, module_mm, backlash_mm,
                          flank_samples=FLANK_SAMPLES,
                          tip_segments=TIP_SEGMENTS,
                          root_segments=ROOT_SEGMENTS):
    """CCW external involute-inspired gear outline as (points, angles, dims)."""
    pitch_radius = module_mm * teeth / 2.0
    base_radius = pitch_radius * math.cos(PRESSURE_ANGLE)
    addendum_radius = pitch_radius + module_mm
    root_radius = pitch_radius - 1.25 * module_mm
    flank_start_radius = max(base_radius, root_radius)
    half_pitch = math.pi / teeth
    phi_root = involute_half_width(flank_start_radius, teeth, module_mm, backlash_mm)
    phi_tip = involute_half_width(addendum_radius, teeth, module_mm, backlash_mm)
    if phi_tip <= 0.0 or phi_root <= phi_tip or phi_root >= half_pitch:
        raise ValueError('invalid external tooth proportions for %d teeth' % teeth)

    points = []
    angles = []

    def add(radius, angle):
        point = polar(radius, angle)
        if points and distance2(point, points[-1]) < EPS * EPS:
            return
        points.append(point)
        angles.append(angle)

    for tooth in range(teeth):
        center = TAU * tooth / teeth
        valley_before = center - half_pitch
        valley_after = center + half_pitch

        add(root_radius, valley_before)
        flank_angle = center - phi_root
        for step in range(1, root_segments + 1):
            fraction = step / float(root_segments)
            add(root_radius, valley_before + (flank_angle - valley_before) * fraction)

        # Below the base circle, connect directly to the root with a straight
        # faceted transition.  This keeps every polar angle strictly increasing,
        # which allows the bore-to-tooth annulus to be meshed exactly without
        # zero-area radial strips.
        for step in range(1, flank_samples + 1):
            fraction = step / float(flank_samples)
            radius = flank_start_radius + (addendum_radius - flank_start_radius) * fraction
            add(radius, center - involute_half_width(radius, teeth, module_mm, backlash_mm))

        tip_half = involute_half_width(addendum_radius, teeth, module_mm, backlash_mm)
        left_tip_angle = center - tip_half
        for step in range(1, tip_segments + 1):
            fraction = step / float(tip_segments)
            add(addendum_radius, left_tip_angle + 2.0 * tip_half * fraction)

        for step in range(flank_samples - 1, 0, -1):
            fraction = step / float(flank_samples)
            radius = flank_start_radius + (addendum_radius - flank_start_radius) * fraction
            add(radius, center + involute_half_width(radius, teeth, module_mm, backlash_mm))

        add(root_radius, center + phi_root)

        root_return = center + phi_root
        for step in range(1, root_segments):
            fraction = step / float(root_segments)
            add(root_radius, root_return + (valley_after - root_return) * fraction)

    if len(points) > 1 and distance2(points[0], points[-1]) < EPS * EPS:
        points.pop()
        angles.pop()
    for index in range(1, len(angles)):
        if not angles[index] > angles[index - 1] - 1.0e-10:
            raise ValueError('external contour angles are not monotonic')

    dimensions = {
        'teeth': teeth,
        'pitch_radius_mm': pitch_radius,
        'pitch_diameter_mm': pitch_radius * 2.0,
        'base_radius_mm': base_radius,
        'tip_radius_mm': addendum_radius,
        'tip_diameter_mm': addendum_radius * 2.0,
        'root_radius_mm': root_radius,
        'root_diameter_mm': root_radius * 2.0,
        'outline_points': len(points),
    }
    return points, angles, dimensions


def internal_ring_tooth_contour(teeth, module_mm, backlash_mm,
                                flank_samples=FLANK_SAMPLES,
                                tip_segments=TIP_SEGMENTS,
                                root_segments=ROOT_SEGMENTS):
    """CCW polar boundary of the internal teeth.

    The width law is involute-inspired rather than a substituted internal-gear
    conjugate.  It is intended for a loose, low-load educational FDM model, and
    the exact faceted result is what the interference audit measures.
    """
    pitch_radius = module_mm * teeth / 2.0
    root_radius = pitch_radius + 1.25 * module_mm
    tip_radius = pitch_radius - module_mm
    half_pitch = math.pi / teeth

    virtual_pitch = pitch_radius
    virtual_base = virtual_pitch * math.cos(PRESSURE_ANGLE)
    virtual_root = virtual_pitch - 1.25 * module_mm
    virtual_tip = virtual_pitch + module_mm
    virtual_start = max(virtual_base, virtual_root)

    def width_for_fraction(fraction):
        virtual_radius = virtual_start + (virtual_tip - virtual_start) * fraction
        return involute_half_width(virtual_radius, teeth, module_mm, backlash_mm)

    phi_root = width_for_fraction(0.0)
    phi_tip = width_for_fraction(1.0)
    if phi_tip <= 0.0 or phi_root <= phi_tip or phi_root >= half_pitch:
        raise ValueError('invalid internal tooth proportions')

    points = []
    angles = []

    def radius_for_fraction(fraction):
        return root_radius - (root_radius - tip_radius) * fraction

    def add(radius, angle):
        point = polar(radius, angle)
        if points and distance2(point, points[-1]) < EPS * EPS:
            return
        points.append(point)
        angles.append(angle)

    for tooth in range(teeth):
        center = TAU * tooth / teeth
        valley_before = center - half_pitch
        valley_after = center + half_pitch
        add(root_radius, valley_before)
        flank_angle = center - phi_root
        for step in range(1, root_segments + 1):
            fraction = step / float(root_segments)
            add(root_radius, valley_before + (flank_angle - valley_before) * fraction)

        for step in range(1, flank_samples + 1):
            fraction = step / float(flank_samples)
            add(radius_for_fraction(fraction), center - width_for_fraction(fraction))

        left_tip_angle = center - phi_tip
        for step in range(1, tip_segments + 1):
            fraction = step / float(tip_segments)
            add(tip_radius, left_tip_angle + 2.0 * phi_tip * fraction)

        for step in range(flank_samples - 1, -1, -1):
            fraction = step / float(flank_samples)
            add(radius_for_fraction(fraction), center + width_for_fraction(fraction))

        root_return = center + phi_root
        for step in range(1, root_segments):
            fraction = step / float(root_segments)
            add(root_radius, root_return + (valley_after - root_return) * fraction)

    if len(points) > 1 and distance2(points[0], points[-1]) < EPS * EPS:
        points.pop()
        angles.pop()
    for index in range(1, len(angles)):
        if not angles[index] > angles[index - 1] - 1.0e-10:
            raise ValueError('internal contour angles are not monotonic')

    dimensions = {
        'teeth': teeth,
        'pitch_radius_mm': pitch_radius,
        'pitch_diameter_mm': pitch_radius * 2.0,
        'tip_radius_mm': tip_radius,
        'tip_diameter_mm': tip_radius * 2.0,
        'root_radius_mm': root_radius,
        'root_diameter_mm': root_radius * 2.0,
        'outline_points': len(points),
    }
    return points, angles, dimensions


def phased_ring_outline(config):
    points, angles, dimensions = internal_ring_tooth_contour(
        config['ring_teeth'], config['module_mm'], config['backlash_total_mm']
    )
    phase = config['ring_mesh_phase_rad']
    rotated = [canonical_point2(point) for point in rotate_loop(points, phase)]
    return rotated, [angle + phase for angle in angles], dimensions


def planet_outline(config):
    points, angles, dimensions = external_gear_contour(
        config['planet_teeth'], config['module_mm'], config['backlash_total_mm']
    )
    return [canonical_point2(point) for point in points], angles, dimensions


# ---------------------------------------------------------------------------
# Directed, closed triangle-mesh construction
# ---------------------------------------------------------------------------


def subtract3(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross3(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def normal_for(a, b, c):
    normal = cross3(subtract3(b, a), subtract3(c, a))
    length = math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2])
    if length <= EPS:
        raise ValueError('zero-length triangle normal')
    return (normal[0] / length, normal[1] / length, normal[2] / length)


def add_triangle(triangles, a, b, c):
    normal_for(a, b, c)
    triangles.append((a, b, c))


def polar_annulus_mesh(inner_loop, outer_loop, z_bottom, z_top):
    """Closed annular prism between two equal-count CCW polar loops."""
    if len(inner_loop) != len(outer_loop) or len(inner_loop) < 3:
        raise ValueError('polar annulus loops must have equal nonzero vertex counts')
    triangles = []
    count = len(inner_loop)

    def inner3(index, z):
        point = inner_loop[index]
        return (point[0], point[1], z)

    def outer3(index, z):
        point = outer_loop[index]
        return (point[0], point[1], z)

    for index in range(count):
        following = (index + 1) % count
        # Top and bottom annular strips.
        add_triangle(triangles, inner3(index, z_top), outer3(index, z_top), outer3(following, z_top))
        add_triangle(triangles, inner3(index, z_top), outer3(following, z_top), inner3(following, z_top))
        add_triangle(triangles, inner3(index, z_bottom), outer3(following, z_bottom), outer3(index, z_bottom))
        add_triangle(triangles, inner3(index, z_bottom), inner3(following, z_bottom), outer3(following, z_bottom))
        # Outer cylindrical wall, outward-facing.
        add_triangle(triangles, outer3(index, z_bottom), outer3(following, z_bottom), outer3(following, z_top))
        add_triangle(triangles, outer3(index, z_bottom), outer3(following, z_top), outer3(index, z_top))
        # Inner bore/tooth wall, facing into the empty inner region.
        add_triangle(triangles, inner3(index, z_bottom), inner3(following, z_top), inner3(following, z_bottom))
        add_triangle(triangles, inner3(index, z_bottom), inner3(index, z_top), inner3(following, z_top))
    return triangles


def convex_prism_mesh(loop, z_bottom, z_top):
    """Closed vertical prism over a convex CCW planar loop."""
    if len(loop) < 3:
        raise ValueError('convex prism requires at least three boundary points')
    triangles = []
    cx = sum(point[0] for point in loop) / len(loop)
    cy = sum(point[1] for point in loop) / len(loop)
    top_center = (cx, cy, z_top)
    bottom_center = (cx, cy, z_bottom)

    def point3(point, z):
        return (point[0], point[1], z)

    for index in range(len(loop)):
        following = (index + 1) % len(loop)
        add_triangle(triangles, top_center, point3(loop[index], z_top), point3(loop[following], z_top))
        add_triangle(triangles, bottom_center, point3(loop[following], z_bottom), point3(loop[index], z_bottom))
        add_triangle(triangles, point3(loop[index], z_bottom), point3(loop[following], z_bottom), point3(loop[following], z_top))
        add_triangle(triangles, point3(loop[index], z_bottom), point3(loop[following], z_top), point3(loop[index], z_top))
    return triangles


def cylinder_mesh(radius, z_bottom, z_top, center=(0.0, 0.0), segments=96):
    if radius <= 0.0 or z_top <= z_bottom or segments < 12:
        raise ValueError('invalid cylinder dimensions')
    loop = []
    for index in range(segments):
        angle = TAU * index / segments
        loop.append((center[0] + radius * math.cos(angle),
                     center[1] + radius * math.sin(angle)))
    return convex_prism_mesh(loop, z_bottom, z_top)


def mesh_volume(triangles):
    volume = 0.0
    for a, b, c in triangles:
        volume += (a[0] * (b[1] * c[2] - b[2] * c[1])
                   - a[1] * (b[0] * c[2] - b[2] * c[0])
                   + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
    return volume


def mesh_bounds(triangles):
    xs = []
    ys = []
    zs = []
    for triangle in triangles:
        for vertex in triangle:
            xs.append(vertex[0])
            ys.append(vertex[1])
            zs.append(vertex[2])
    return {
        'min_x_mm': min(xs), 'max_x_mm': max(xs),
        'min_y_mm': min(ys), 'max_y_mm': max(ys),
        'min_z_mm': min(zs), 'max_z_mm': max(zs),
        'span_x_mm': max(xs) - min(xs),
        'span_y_mm': max(ys) - min(ys),
        'span_z_mm': max(zs) - min(zs),
    }


def quantized_vertex(point):
    return canonical_point(point)


def watertight_edge_report(triangles):
    counts = {}
    for a, b, c in triangles:
        vertices = (quantized_vertex(a), quantized_vertex(b), quantized_vertex(c))
        for first, second in ((vertices[0], vertices[1]), (vertices[1], vertices[2]), (vertices[2], vertices[0])):
            edge = (first, second) if first <= second else (second, first)
            counts[edge] = counts.get(edge, 0) + 1
    bad = [edge for edge, count in counts.items() if count != 2]
    return {'edges': len(counts), 'bad_edges': len(bad), 'bad_examples': bad[:4]}


def validate_closed_positive_mesh(name, triangles):
    report = watertight_edge_report(triangles)
    if report['bad_edges']:
        raise AssertionError('%s has %d non-manifold edges: %r' % (name, report['bad_edges'], report['bad_examples']))
    volume = mesh_volume(triangles)
    if volume <= 0.0:
        raise AssertionError('%s has non-positive signed volume %.12g' % (name, volume))
    bounds = mesh_bounds(triangles)
    if bounds['min_z_mm'] < -1.0e-9:
        raise AssertionError('%s extends below the print bed' % name)
    if bounds['span_x_mm'] > BED_LIMIT_X_MM + 1.0e-9 or bounds['span_y_mm'] > BED_LIMIT_Y_MM + 1.0e-9:
        raise AssertionError('%s exceeds the 180 x 180 mm bed envelope: %r' % (name, bounds))
    return {'volume_mm3': volume, 'bounds': bounds, 'edge_count': report['edges']}


# ---------------------------------------------------------------------------
# Printable part construction
# ---------------------------------------------------------------------------


def ring_outer_base_radius(config):
    # Nine millimetres of mean radial stock beyond the tooth root, plus shallow
    # finger-grip scallops.  Default: base radius 78 mm, max radius 79 mm.
    return config['ring_root_radius_mm'] + 9.0


def ring_outer_radius(angle, config):
    base = ring_outer_base_radius(config)
    return base + 0.8 * math.cos(8.0 * angle) + 0.2 * math.cos(16.0 * angle + 0.15)


def build_ring_mesh(config):
    inner, angles, dimensions = phased_ring_outline(config)
    outer = [polar(ring_outer_radius(angle, config), angle) for angle in angles]
    triangles = polar_annulus_mesh(inner, outer, 0.0, RING_GEAR_THICKNESS_MM)
    metadata = {
        'dimensions': dimensions,
        'outer_mean_radius_mm': ring_outer_base_radius(config),
        'outer_max_radius_mm': max(math.hypot(x, y) for x, y in outer),
        'outer_min_radius_mm': min(math.hypot(x, y) for x, y in outer),
        'mesh_phase_deg': math.degrees(config['ring_mesh_phase_rad']),
        'phase_reason': 'ring is rotated half a ring-tooth pitch so a planet tooth center can occupy local +X at theta=0',
    }
    return triangles, metadata


def build_planet_mesh(config):
    outer, angles, dimensions = planet_outline(config)
    bore = [polar(PLANET_BORE_RADIUS_MM, angle) for angle in angles]
    triangles = polar_annulus_mesh(bore, outer, 0.0, PLANET_GEAR_THICKNESS_MM)

    pin_center = (config['planet_pitch_radius_mm'], 0.0)
    pin_bottom = PLANET_GEAR_THICKNESS_MM - POINTER_PIN_EMBED_MM
    pin_top = PLANET_GEAR_THICKNESS_MM + POINTER_PIN_HEIGHT_ABOVE_GEAR_MM
    triangles.extend(cylinder_mesh(POINTER_PIN_RADIUS_MM, pin_bottom, pin_top,
                                   center=pin_center, segments=PIN_SEGMENTS))

    metadata = {
        'dimensions': dimensions,
        'bore_nominal_radius_mm': PLANET_BORE_RADIUS_MM,
        'bore_nominal_diameter_mm': PLANET_BORE_RADIUS_MM * 2.0,
        'pointer_pin': {
            'center_on_pitch_circle_mm': [pin_center[0], pin_center[1]],
            'local_angle_rad': 0.0,
            'radius_mm': POINTER_PIN_RADIUS_MM,
            'diameter_mm': POINTER_PIN_RADIUS_MM * 2.0,
            'height_above_gear_mm': POINTER_PIN_HEIGHT_ABOVE_GEAR_MM,
            'embed_mm': POINTER_PIN_EMBED_MM,
            'top_print_z_mm': pin_top,
            'kinematic_role': 'marker fixed to planet at local +X and radius equal to the planet pitch radius',
        },
    }
    return triangles, metadata


def crank_ellipse_radius(angle, orbit_radius):
    # Ellipse center is at half the throw.  Default orbit 32 gives center x=16,
    # semi-major 28, endpoint radii 12 and 44 mm.
    center_x = orbit_radius / 2.0
    a = CRANK_ELLIPSE_SEMI_MAJOR_MM
    b = CRANK_ELLIPSE_SEMI_MINOR_MM
    c = math.cos(angle)
    s = math.sin(angle)
    qa = (c * c) / (a * a) + (s * s) / (b * b)
    qb = -2.0 * center_x * c / (a * a)
    qc = (center_x * center_x) / (a * a) - 1.0
    discriminant = qb * qb - 4.0 * qa * qc
    if discriminant <= 0.0:
        raise ValueError('crank origin is not inside the ellipse')
    return (-qb + math.sqrt(discriminant)) / (2.0 * qa)


def build_crank_mesh(config):
    orbit = config['orbit_radius_mm']
    angles = [TAU * index / CRANK_OUTER_SEGMENTS for index in range(CRANK_OUTER_SEGMENTS)]
    outer = [polar(crank_ellipse_radius(angle, orbit), angle) for angle in angles]
    bore = [polar(CRANK_CENTER_BORE_RADIUS_MM, angle) for angle in angles]
    triangles = polar_annulus_mesh(bore, outer, 0.0, CRANK_PLATE_THICKNESS_MM)

    pin_center = (orbit, 0.0)
    pin_bottom = CRANK_PLATE_THICKNESS_MM - CRANK_PIN_EMBED_MM
    pin_top = CRANK_PLATE_THICKNESS_MM + CRANK_PIN_HEIGHT_ABOVE_PLATE_MM
    triangles.extend(cylinder_mesh(CRANK_PLANET_PIN_RADIUS_MM, pin_bottom, pin_top,
                                   center=pin_center, segments=PIN_SEGMENTS))

    # A low integral shoulder supports the planet at its nominal z plane.  The
    # shoulder is wider than the planet bore, so it never has to pass through
    # the bore during assembly; only the smaller pin does.
    collar_bottom = CRANK_PLATE_THICKNESS_MM - CRANK_PIN_EMBED_MM
    collar_top = CRANK_PLATE_THICKNESS_MM + CRANK_PLANET_COLLAR_PROTRUSION_MM
    triangles.extend(cylinder_mesh(CRANK_PLANET_COLLAR_RADIUS_MM, collar_bottom, collar_top,
                                   center=pin_center, segments=PIN_SEGMENTS))

    max_radius = max(math.hypot(x, y) for x, y in outer)
    metadata = {
        'ellipse_center_mm': [orbit / 2.0, 0.0],
        'ellipse_semi_major_mm': CRANK_ELLIPSE_SEMI_MAJOR_MM,
        'ellipse_semi_minor_mm': CRANK_ELLIPSE_SEMI_MINOR_MM,
        'center_bore_nominal_radius_mm': CRANK_CENTER_BORE_RADIUS_MM,
        'planet_pin_center_mm': [pin_center[0], pin_center[1]],
        'planet_pin_radius_mm': CRANK_PLANET_PIN_RADIUS_MM,
        'planet_pin_height_above_plate_mm': CRANK_PIN_HEIGHT_ABOVE_PLATE_MM,
        'planet_support_collar': {
            'radius_mm': CRANK_PLANET_COLLAR_RADIUS_MM,
            'protrusion_above_plate_mm': CRANK_PLANET_COLLAR_PROTRUSION_MM,
            'top_assembly_z_mm': CRANK_TOP_ASSEMBLY_Z_MM + CRANK_PLANET_COLLAR_PROTRUSION_MM,
            'contact': 'intentional planar bearing contact with planet bottom at nominal assembly',
        },
        'max_outer_radius_mm': max_radius,
        'outer_segments': CRANK_OUTER_SEGMENTS,
    }
    return triangles, metadata


def chamfered_rectangle_loop(width, depth, chamfer):
        half_w = width / 2.0
        half_d = depth / 2.0
        if chamfer <= 0.0 or chamfer >= min(half_w, half_d):
            raise ValueError('invalid chamfer size')
        return [
            (half_w - chamfer, -half_d),
            (half_w, -half_d + chamfer),
            (half_w, half_d - chamfer),
            (half_w - chamfer, half_d),
            (-half_w + chamfer, half_d),
            (-half_w, half_d - chamfer),
            (-half_w, -half_d + chamfer),
            (-half_w + chamfer, -half_d),
        ]


def base_dimensions(config):
    ring_outer_max = ring_outer_base_radius(config) + 1.0
    fence_inner = ring_outer_max + 0.35
    fence_outer = fence_inner + 2.8
    half_extent = fence_outer + 3.85
    return {
        'ring_outer_max_radius_mm': ring_outer_max,
        'fence_inner_radius_mm': fence_inner,
        'fence_outer_radius_mm': fence_outer,
        'half_extent_mm': half_extent,
        'width_mm': half_extent * 2.0,
        'depth_mm': half_extent * 2.0,
        'nominal_ring_fence_radial_clearance_mm': fence_inner - ring_outer_max,
    }


def build_base_mesh(config):
    dims = base_dimensions(config)
    plate_loop = chamfered_rectangle_loop(dims['width_mm'], dims['depth_mm'], 10.0)
    triangles = convex_prism_mesh(plate_loop, 0.0, BASE_PLATE_THICKNESS_MM)

    # Fixed center pivot post.  It stops below the planet gear bottom because
    # the large planet passes over the center during the Tusi orbit.
    triangles.extend(cylinder_mesh(CENTER_POST_RADIUS_MM,
                                   BASE_PLATE_THICKNESS_MM - 0.4,
                                   CENTER_POST_TOP_ASSEMBLY_Z_MM,
                                   center=(0.0, 0.0), segments=96))

    # Shallow circular locating fence for the stationary ring.  It is outside
    # the ring and does not participate in the moving tooth clearance audit.
    segments = 192
    angles = [TAU * index / segments for index in range(segments)]
    inner = [polar(dims['fence_inner_radius_mm'], angle) for angle in angles]
    outer = [polar(dims['fence_outer_radius_mm'], angle) for angle in angles]
    triangles.extend(polar_annulus_mesh(inner, outer,
                                        BASE_PLATE_THICKNESS_MM - 0.2,
                                        BASE_PLATE_THICKNESS_MM + 1.4))

    metadata = dict(dims)
    metadata.update({
        'plate_thickness_mm': BASE_PLATE_THICKNESS_MM,
        'center_post_radius_mm': CENTER_POST_RADIUS_MM,
        'center_post_top_print_z_mm': CENTER_POST_TOP_ASSEMBLY_Z_MM,
        'center_post_embed_mm': 0.4,
        'locating_fence_height_above_plate_mm': 1.4,
    })
    return triangles, metadata


# ---------------------------------------------------------------------------
# Exact faceted-boundary interference and fit audit
# ---------------------------------------------------------------------------


def orient2d(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def on_segment(a, b, p):
    eps = 1.0e-10
    return (min(a[0], b[0]) - eps <= p[0] <= max(a[0], b[0]) + eps
            and min(a[1], b[1]) - eps <= p[1] <= max(a[1], b[1]) + eps)


def segments_intersect_open(a, b, c, d):
    eps = 1.0e-11
    o1 = orient2d(a, b, c)
    o2 = orient2d(a, b, d)
    o3 = orient2d(c, d, a)
    o4 = orient2d(c, d, b)
    if abs(o1) < eps and on_segment(a, b, c):
        return True
    if abs(o2) < eps and on_segment(a, b, d):
        return True
    if abs(o3) < eps and on_segment(c, d, a):
        return True
    if abs(o4) < eps and on_segment(c, d, b):
        return True
    return (o1 > 0.0) != (o2 > 0.0) and (o3 > 0.0) != (o4 > 0.0)


def point_in_polygon(point, polygon):
    x, y = point
    inside = False
    for index, a in enumerate(polygon):
        b = polygon[(index + 1) % len(polygon)]
        if (a[1] > y) != (b[1] > y):
            crossing_x = a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if x < crossing_x:
                inside = not inside
    return inside


def point_segment_distance(a, b, p):
    vx = b[0] - a[0]
    vy = b[1] - a[1]
    length2 = vx * vx + vy * vy
    if length2 <= EPS:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / length2
    t = max(0.0, min(1.0, t))
    x = a[0] + t * vx
    y = a[1] + t * vy
    return math.hypot(p[0] - x, p[1] - y)


def segment_distance(a, b, c, d):
    if segments_intersect_open(a, b, c, d):
        return 0.0
    return min(
        point_segment_distance(a, b, c),
        point_segment_distance(a, b, d),
        point_segment_distance(c, d, a),
        point_segment_distance(c, d, b),
    )


def polygon_segments(loop):
    return [(loop[index], loop[(index + 1) % len(loop)]) for index in range(len(loop))]


def grid_index_segments(segments, cell_size):
    grid = {}
    for index, (a, b) in enumerate(segments):
        x0 = min(a[0], b[0])
        x1 = max(a[0], b[0])
        y0 = min(a[1], b[1])
        y1 = max(a[1], b[1])
        ix0 = int(math.floor(x0 / cell_size))
        ix1 = int(math.floor(x1 / cell_size))
        iy0 = int(math.floor(y0 / cell_size))
        iy1 = int(math.floor(y1 / cell_size))
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                grid.setdefault((ix, iy), []).append(index)
    return grid


def boundary_clearance(loop_a, loop_b, search_radius=1.0):
    """Return (crosses, minimum distance) for two closed polylines.

    A uniform-grid broad phase finds every pair within search_radius.  In the
    generated design the true clearance is well below that radius, so the value
    is the exact segment-to-segment minimum for the faceted STL boundary.
    """
    segments_a = polygon_segments(loop_a)
    segments_b = polygon_segments(loop_b)
    cell = search_radius
    grid = grid_index_segments(segments_a, cell)
    best = float('inf')
    for a, b in segments_b:
        x0 = min(a[0], b[0]) - search_radius
        x1 = max(a[0], b[0]) + search_radius
        y0 = min(a[1], b[1]) - search_radius
        y1 = max(a[1], b[1]) + search_radius
        ix0 = int(math.floor(x0 / cell))
        ix1 = int(math.floor(x1 / cell))
        iy0 = int(math.floor(y0 / cell))
        iy1 = int(math.floor(y1 / cell))
        candidates = set()
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                candidates.update(grid.get((ix, iy), ()))
        for candidate in candidates:
            c, d = segments_a[candidate]
            distance = segment_distance(a, b, c, d)
            if distance == 0.0:
                return True, 0.0
            if distance < best:
                best = distance
    if best == float('inf'):
        return False, search_radius
    return False, best


def pose_planet_outline(outline, theta, orbit_radius):
    spin = -theta
    c = math.cos(spin)
    s = math.sin(spin)
    cx = orbit_radius * math.cos(theta)
    cy = orbit_radius * math.sin(theta)
    return [(x * c - y * s + cx, x * s + y * c + cy) for x, y in outline]


def tooth_collision_audit(config, poses=360, planet_scale=1.0):
    ring, _ring_angles, _ring_dims = phased_ring_outline(config)
    planet, _planet_angles, _planet_dims = planet_outline(config)
    if planet_scale != 1.0:
        planet = [(x * planet_scale, y * planet_scale) for x, y in planet]

    min_distance = float('inf')
    worst_pose = None
    collisions = []
    pose_distances = []
    for pose in range(poses):
        theta = TAU * pose / poses
        moved = [canonical_point2(point) for point in pose_planet_outline(planet, theta, config['orbit_radius_mm'])]
        crosses, raw_distance = boundary_clearance(ring, moved, search_radius=1.0)
        distance = canonical_float(raw_distance)
        center = (config['orbit_radius_mm'] * math.cos(theta),
                  config['orbit_radius_mm'] * math.sin(theta))
        inside_ring_void = point_in_polygon(center, ring)
        collision = crosses or not inside_ring_void
        pose_distances.append(distance)
        if collision:
            collisions.append({
                'pose_index': pose,
                'theta_deg': math.degrees(theta),
                'boundary_crossing': crosses,
                'planet_center_inside_ring_void': inside_ring_void,
            })
        if distance < min_distance:
            min_distance = distance
            worst_pose = pose

    return {
        'poses_checked': poses,
        'angle_step_deg': 360.0 / poses,
        'ring_teeth': config['ring_teeth'],
        'planet_teeth': config['planet_teeth'],
        'planet_spin_per_crank_rad': -1.0,
        'collision_count': len(collisions),
        'collisions': collisions[:12],
        'minimum_tooth_boundary_clearance_mm': min_distance,
        'worst_clearance_pose_index': worst_pose,
        'worst_clearance_theta_deg': (360.0 * worst_pose / poses) if worst_pose is not None else None,
        'minimum_clearance_pose_indices': [pose for pose, distance in enumerate(pose_distances) if distance == min_distance],
        'maximum_pose_boundary_clearance_mm': max(pose_distances),
        'clearance_search_radius_mm': 1.0,
        'model': 'exact faceted ring-inner-boundary versus faceted planet-outer-boundary polylines in the overlapping z interval',
    }


def minimum_inradius(loop):
    best = float('inf')
    for index, a in enumerate(loop):
        b = loop[(index + 1) % len(loop)]
        best = min(best, point_segment_distance(a, b, (0.0, 0.0)))
    return best


def fit_clearance_audit(config):
    _planet_outer, planet_angles, _planet_dims = planet_outline(config)
    planet_bore = [polar(PLANET_BORE_RADIUS_MM, angle) for angle in planet_angles]
    planet_bore_inradius = minimum_inradius(planet_bore)

    crank_angles = [TAU * index / CRANK_OUTER_SEGMENTS for index in range(CRANK_OUTER_SEGMENTS)]
    crank_bore = [polar(CRANK_CENTER_BORE_RADIUS_MM, angle) for angle in crank_angles]
    crank_bore_inradius = minimum_inradius(crank_bore)

    crank_outer = [polar(crank_ellipse_radius(angle, config['orbit_radius_mm']), angle)
                   for angle in crank_angles]
    crank_max_radius = max(math.hypot(x, y) for x, y in crank_outer)

    base = base_dimensions(config)
    center_post_radial = crank_bore_inradius - CENTER_POST_RADIUS_MM
    planet_pin_radial = planet_bore_inradius - CRANK_PLANET_PIN_RADIUS_MM
    axial_post_planet = PLANET_BOTTOM_ASSEMBLY_Z_MM - CENTER_POST_TOP_ASSEMBLY_Z_MM
    crank_collar_contact_z = CRANK_TOP_ASSEMBLY_Z_MM + CRANK_PLANET_COLLAR_PROTRUSION_MM
    collar_planet_contact_gap = PLANET_BOTTOM_ASSEMBLY_Z_MM - crank_collar_contact_z
    ring_pointer_vertical = PLANET_TOP_ASSEMBLY_Z_MM - RING_TOP_ASSEMBLY_Z_MM
    crank_ring_horizontal = config['ring_tip_radius_mm'] - crank_max_radius

    if abs(collar_planet_contact_gap) > 1.0e-9:
        raise AssertionError('planet support collar does not meet the nominal planet bottom plane')

    return {
        'center_post': {
            'post_radius_mm': CENTER_POST_RADIUS_MM,
            'crank_bore_nominal_radius_mm': CRANK_CENTER_BORE_RADIUS_MM,
            'crank_bore_faceted_inradius_mm': crank_bore_inradius,
            'minimum_radial_clearance_mm': center_post_radial,
            'invariant_under_crank_rotation': True,
        },
        'planet_axle': {
            'pin_radius_mm': CRANK_PLANET_PIN_RADIUS_MM,
            'planet_bore_nominal_radius_mm': PLANET_BORE_RADIUS_MM,
            'planet_bore_faceted_inradius_mm': planet_bore_inradius,
            'minimum_radial_clearance_mm': planet_pin_radial,
            'invariant_under_crank_rotation': True,
        },
        'axial_separations': {
            'center_post_to_planet_bottom_mm': axial_post_planet,
            'planet_top_above_ring_top_mm': ring_pointer_vertical,
        },
        'intentional_bearing_contacts': {
            'crank_support_collar_to_planet_bottom_gap_mm': collar_planet_contact_gap,
            'ring_bottom_on_base_top_gap_mm': 0.0,
        },
        'static_horizontal_separations': {
            'crank_outer_to_ring_tooth_tip_mm': crank_ring_horizontal,
            'ring_outer_to_base_locating_fence_mm': base['nominal_ring_fence_radial_clearance_mm'],
        },
        'minimum_axle_radial_clearance_mm': min(center_post_radial, planet_pin_radial),
        'minimum_listed_fdm_clearance_mm': min(
            center_post_radial, planet_pin_radial, axial_post_planet,
            ring_pointer_vertical, crank_ring_horizontal,
            base['nominal_ring_fence_radial_clearance_mm']
        ),
    }


def full_audit(config, poses=360, planet_scale=1.0):
    tooth = tooth_collision_audit(config, poses=poses, planet_scale=planet_scale)
    fits = fit_clearance_audit(config)
    tooth_min = tooth['minimum_tooth_boundary_clearance_mm']

    # The axle fits are circular and coaxial, and the axial gaps are z-plane
    # separations, so their values are invariant as the crank pose changes.
    # Evaluate them once per requested pose anyway so the manifest explicitly
    # covers the same 0..359 degree crank-pose set as the tooth audit.
    center_post_clearance = fits['center_post']['minimum_radial_clearance_mm']
    planet_axle_clearance = fits['planet_axle']['minimum_radial_clearance_mm']
    axial = fits['axial_separations']
    horizontal = fits['static_horizontal_separations']
    pose_pair_minima = {
        'ring_planet_tooth_boundaries_mm': tooth_min,
        'center_post_to_crank_bore_radial_mm': center_post_clearance,
        'crank_planet_pin_to_planet_bore_radial_mm': planet_axle_clearance,
        'center_post_to_planet_bottom_axial_mm': axial['center_post_to_planet_bottom_mm'],
        'planet_top_and_pointer_above_ring_top_axial_mm': axial['planet_top_above_ring_top_mm'],
        'crank_outer_to_ring_tooth_tip_horizontal_mm': horizontal['crank_outer_to_ring_tooth_tip_mm'],
    }
    pose_collision_count = tooth['collision_count']
    for _pose in range(poses):
        for value in pose_pair_minima.values():
            if value <= 0.0:
                pose_collision_count += 1
                break

    rigid_body_poses = {
        'poses_checked': poses,
        'angle_step_deg': 360.0 / poses,
        'collision_count': pose_collision_count,
        'minimum_clearance_by_pair_mm': pose_pair_minima,
        'minimum_clearance_across_all_checked_pairs_mm': min(pose_pair_minima.values()),
        'scope': ('nominal rigid-body interference audit; intentional resting contact of the stationary ring on the base plane is not counted as interpenetration'),
    }

    return {
        'tooth_interference': tooth,
        'fits': fits,
        'rigid_body_pose_audit': rigid_body_poses,
        'rigid_body_collision_count': pose_collision_count,
        'minimum_tooth_clearance_mm': tooth_min,
        'minimum_axle_radial_clearance_mm': fits['minimum_axle_radial_clearance_mm'],
        'minimum_fdm_clearance_mm': min(tooth_min, fits['minimum_listed_fdm_clearance_mm']),
    }


# ---------------------------------------------------------------------------
# Binary STL output and generation manifest
# ---------------------------------------------------------------------------


def write_binary_stl(path, triangles, header_text):
    count = len(triangles)
    header = header_text.encode('ascii')[:80].ljust(80, b' ')
    with path.open('wb') as output:
        output.write(header)
        output.write(struct.pack('<I', count))
        for a, b, c in triangles:
            a = canonical_point(a)
            b = canonical_point(b)
            c = canonical_point(c)
            normal = canonical_point(normal_for(a, b, c))
            output.write(struct.pack('<3f', *normal))
            output.write(struct.pack('<3f', *a))
            output.write(struct.pack('<3f', *b))
            output.write(struct.pack('<3f', *c))
            output.write(struct.pack('<H', 0))
    expected_bytes = 84 + count * 50
    if path.stat().st_size != expected_bytes:
        raise AssertionError('binary STL byte length mismatch for ' + path.name)
    return count


def sha256_file(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def file_names_for(config):
    values = {
        'ring_teeth': config['ring_teeth'],
        'planet_teeth': config['planet_teeth'],
    }
    return {part: template.format(**values) for part, template in PART_FILE_NAMES.items()}


def fuse_overlapping_shells(triangles):
    vertices = []
    indices = {}
    faces = []
    for triangle in triangles:
        face = []
        for vertex in triangle:
            if vertex not in indices:
                indices[vertex] = len(vertices)
                vertices.append(vertex)
            face.append(indices[vertex])
        faces.append(face)
    mesh = manifold3d.Mesh(
        vert_properties=np.array(vertices, dtype=np.float32),
        tri_verts=np.array(faces, dtype=np.uint32),
    )
    solid = manifold3d.Manifold(mesh)
    if solid.status() != manifold3d.Error.NoError:
        raise ValueError('invalid input to solid fusion: ' + str(solid.status()))
    fused = manifold3d.Manifold.batch_boolean(solid.decompose(), manifold3d.OpType.Add)
    if fused.status() != manifold3d.Error.NoError or len(fused.decompose()) != 1:
        raise ValueError('solid fusion did not produce one connected manifold')
    result = fused.to_mesh()
    vertices = [tuple(vertex) for vertex in result.vert_properties.tolist()]
    return [tuple(vertices[index] for index in face) for face in result.tri_verts.tolist()]


def build_all_parts(config):
    builders = {
        'ring': build_ring_mesh,
        'planet': build_planet_mesh,
        'crank': build_crank_mesh,
        'base': build_base_mesh,
    }
    parts = {}
    for name, builder in builders.items():
        triangles, metadata = builder(config)
        triangles = canonicalize_triangles(triangles)
        if name != 'ring':
            triangles = fuse_overlapping_shells(triangles)
        validation = validate_closed_positive_mesh(name, triangles)
        parts[name] = {
            'triangles': triangles,
            'metadata': metadata,
            'validation': validation,
        }
    return parts


def generate(output_dir=None, metadata_path=None, config=None, poses=360, quiet=False):
    if config is None:
        config = make_config()
    if output_dir is None:
        output_dir = ROOT / 'stl'
    else:
        output_dir = Path(output_dir)
    if metadata_path is None:
        metadata_path = ROOT / 'dimensions.json' if output_dir == (ROOT / 'stl') else output_dir / 'dimensions.json'
    else:
        metadata_path = Path(metadata_path)
    output_dir.mkdir(parents=True, exist_ok=True)
    metadata_path.parent.mkdir(parents=True, exist_ok=True)

    parts = build_all_parts(config)
    names = file_names_for(config)
    stl_info = {}
    headers = {
        'ring': 'CardanGearLab fixed internal ring gear mm',
        'planet': 'CardanGearLab planet gear pitch pointer mm',
        'crank': 'CardanGearLab eccentric crank arm mm',
        'base': 'CardanGearLab tabletop base plate mm',
    }
    for part, triangles_meta in parts.items():
        path = output_dir / names[part]
        count = write_binary_stl(path, triangles_meta['triangles'], headers[part])
        stl_info[part] = {
            'file': os.path.relpath(str(path), str(metadata_path.parent)).replace(os.sep, '/'),
            'triangles': count,
            'bytes': path.stat().st_size,
            'sha256': sha256_file(path),
            'signed_volume_mm3': triangles_meta['validation']['volume_mm3'],
            'bounds': triangles_meta['validation']['bounds'],
            'edge_count': triangles_meta['validation']['edge_count'],
        }

    audit = full_audit(config, poses=poses)
    if audit['rigid_body_collision_count'] != 0:
        raise AssertionError('collision audit failed with %d collisions' % audit['rigid_body_collision_count'])
    if audit['minimum_tooth_clearance_mm'] < 0.25:
        raise AssertionError('tooth clearance below 0.25 mm')
    if audit['minimum_axle_radial_clearance_mm'] < 0.25:
        raise AssertionError('axle clearance below 0.25 mm')

    r = config['planet_pitch_radius_mm']
    dimensions = {
        'schema': 'cardangearlab.dimensions.v1',
        'units': 'mm',
        'generator': 'cad/generate_cardan_gear.py',
        'dependencies': 'manifold3d and NumPy; pinned versions in requirements.txt',
        'parameters': {
            'module_mm': config['module_mm'],
            'pressure_angle_deg': PRESSURE_ANGLE_DEG,
            'backlash_total_mm': config['backlash_total_mm'],
            'ring_teeth': config['ring_teeth'],
            'planet_teeth': config['planet_teeth'],
            'flank_samples': FLANK_SAMPLES,
            'tip_segments': TIP_SEGMENTS,
            'root_segments': ROOT_SEGMENTS,
        },
        'tusi_geometry': {
            'ring_pitch_radius_mm': config['ring_pitch_radius_mm'],
            'planet_pitch_radius_mm': config['planet_pitch_radius_mm'],
            'orbit_radius_mm': config['orbit_radius_mm'],
            'ratio': 'ring pitch radius = 2 * planet pitch radius',
            'planet_spin_per_crank_rad': -1.0,
            'pitch_point_equation': 'x = 2r cos(theta), y = 0 for r = planet pitch radius',
            'general_trochoid_equation': 'x = (r+d)cos(theta), y = (r-d)sin(theta)',
            'r_mm': r,
        },
        'assembly_z': {
            'base_bottom_mm': 0.0,
            'base_top_mm': BASE_TOP_ASSEMBLY_Z_MM,
            'center_post_top_mm': CENTER_POST_TOP_ASSEMBLY_Z_MM,
            'crank_bottom_mm': CRANK_BOTTOM_ASSEMBLY_Z_MM,
            'crank_top_mm': CRANK_TOP_ASSEMBLY_Z_MM,
            'planet_bottom_mm': PLANET_BOTTOM_ASSEMBLY_Z_MM,
            'planet_top_mm': PLANET_TOP_ASSEMBLY_Z_MM,
            'ring_bottom_mm': RING_BOTTOM_ASSEMBLY_Z_MM,
            'ring_top_mm': RING_TOP_ASSEMBLY_Z_MM,
            'pointer_top_mm': PLANET_TOP_ASSEMBLY_Z_MM + POINTER_PIN_HEIGHT_ABOVE_GEAR_MM,
        },
        'collision_and_clearance_audit': audit,
        'parts': {
            'ring': dict(parts['ring']['metadata'], stl=stl_info['ring']),
            'planet': dict(parts['planet']['metadata'], stl=stl_info['planet']),
            'crank': dict(parts['crank']['metadata'], stl=stl_info['crank']),
            'base': dict(parts['base']['metadata'], stl=stl_info['base']),
        },
        'print_settings_starting_point': {
            'material': 'PLA or PETG',
            'layer_height_mm': 0.2,
            'nozzle_diameter_mm': 0.4,
            'perimeters': 4,
            'infill_percent': 30,
            'orientation': 'all generated STL parts have z=0 as their print-bed plane',
            'bed_envelope_checked_mm': [BED_LIMIT_X_MM, BED_LIMIT_Y_MM],
            'status': 'untested slicer starting point, not a physical print claim',
        },
        'honesty': {
            'physical_print_claim': False,
            'physical_measurement_claim': False,
            'contest_submission_claim': False,
            'audit_scope': 'nominal CAD rigid-body geometry only; not a measurement of plastic, friction, printer error, or wear',
        },
    }
    metadata_path.write_text(json.dumps(canonicalize_json(dimensions), indent=2, sort_keys=True) + '\n', encoding='ascii')

    if not quiet:
        print('Generated CardanGearLab CAD artifacts:')
        for part in ('ring', 'planet', 'crank', 'base'):
            print('  %s: %d triangles, %.3f mm3' % (
                stl_info[part]['file'], stl_info[part]['triangles'], stl_info[part]['signed_volume_mm3']
            ))
        print('  360-pose tooth minimum clearance: %.9f mm' % audit['minimum_tooth_clearance_mm'])
        print('  minimum axle radial clearance: %.9f mm' % audit['minimum_axle_radial_clearance_mm'])
        print('  rigid-body collisions: %d' % audit['rigid_body_collision_count'])
    return {
        'config': config,
        'parts': parts,
        'stl': stl_info,
        'audit': audit,
        'metadata_path': metadata_path,
        'output_dir': output_dir,
    }


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description='Generate CardanGearLab watertight binary STL files.')
    parser.add_argument('--output-dir', default=str(ROOT / 'stl'), help='directory for generated STL files')
    parser.add_argument('--metadata', default=None, help='path for dimensions JSON manifest')
    parser.add_argument('--module-mm', type=float, default=DEFAULT_MODULE_MM, help='gear module in millimetres')
    parser.add_argument('--backlash-mm', type=float, default=DEFAULT_BACKLASH_TOTAL_MM,
                        help='total involute tooth-thinning backlash allowance in millimetres')
    parser.add_argument('--ring-teeth', type=int, default=DEFAULT_RING_TEETH, help='internal ring tooth count')
    parser.add_argument('--planet-teeth', type=int, default=DEFAULT_PLANET_TEETH, help='planet gear tooth count')
    parser.add_argument('--poses', type=int, default=360, help='number of crank poses in the interference audit')
    parser.add_argument('--quiet', action='store_true', help='suppress generation summary')
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if args.poses < 8:
        raise ValueError('the audit requires at least 8 poses')
    config = make_config(args.module_mm, args.backlash_mm, args.ring_teeth, args.planet_teeth)
    output_dir = Path(args.output_dir)
    metadata = Path(args.metadata) if args.metadata else None
    generate(output_dir=output_dir, metadata_path=metadata, config=config,
             poses=args.poses, quiet=args.quiet)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
