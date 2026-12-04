#!/usr/bin/env python3
"""Generate watertight binary STL artifacts for StrandbeestLab.

StrandbeestLab is a zero-dependency, local-only CAD kit for a desktop
single-leg Theo Jansen walking-linkage demonstrator.  The generator uses only
the Python standard library, millimetre units, and deterministic floating-point
construction order.

The checked-in print artifacts are flat print plates.  A separate assembly-
preview STL places the crank wheel and ten pin-jointed bars in their intended
horizontal z tiers so the rigid-body clearance audit describes the nominal
assembly rather than the packed print layout.
"""

import itertools
import json
import math
import struct
from pathlib import Path

TAU = math.tau if hasattr(math, 'tau') else math.pi * 2.0
ROOT = Path(__file__).resolve().parent

# Theo Jansen's published dimensionless linkage proportions, often called the
# "holy numbers".  The kit uses a uniform scale of exactly 1.0 mm per Jansen
# unit; therefore every ratio is preserved exactly while remaining small enough
# for a 180 x 180 mm print bed.
JANSEN_HOLY_NUMBERS = (
    ('a', 38.0),
    ('b', 41.5),
    ('c', 39.3),
    ('d', 40.1),
    ('e', 55.8),
    ('f', 39.4),
    ('g', 36.7),
    ('h', 65.7),
    ('i', 49.0),
    ('j', 50.0),
    ('k', 61.9),
    ('l', 7.8),
    ('m', 15.0),
)
SCALE_MM_PER_JANSEN_UNIT = 1.0
JANSEN = dict((key, value * SCALE_MM_PER_JANSEN_UNIT) for key, value in JANSEN_HOLY_NUMBERS)
FIXED_PIVOT_DISTANCE_MM = math.hypot(JANSEN['a'], JANSEN['l'])
SOLVER_POSES = 360
GAIT_SAMPLES = 3600
ASSEMBLY_PREVIEW_THETA_DEG = 38.0

# Pin and FDM clearance dimensions.  The radial pin/bore clearance is 0.32 mm,
# deliberately stricter than the required 0.30 mm minimum.  Bore polygons are
# circumradius-compensated so their flats are tangent to the ideal bore circle.
PIN_SHAFT_RADIUS_MM = 2.5
PIN_NOMINAL_DIAMETER_MM = 2.0 * PIN_SHAFT_RADIUS_MM
PIN_RADIAL_CLEARANCE_MM = 0.32
PIN_DIAMETRAL_CLEARANCE_MM = 2.0 * PIN_RADIAL_CLEARANCE_MM
IDEAL_BORE_RADIUS_MM = PIN_SHAFT_RADIUS_MM + PIN_RADIAL_CLEARANCE_MM
IDEAL_BORE_DIAMETER_MM = 2.0 * IDEAL_BORE_RADIUS_MM
BORE_SEGMENTS = 64
INSCRIBED_BORE_COMPENSATION = 1.0 / math.cos(math.pi / BORE_SEGMENTS)
BORE_POLYGON_RADIUS_MM = IDEAL_BORE_RADIUS_MM * INSCRIBED_BORE_COMPENSATION
SNAP_RIDGE_RADIUS_MM = 2.95

LINK_THICKNESS_MM = 2.4
LINK_BOSS_RADIUS_MM = 5.8
LINK_CAP_SEGMENTS = 32
BASE_THICKNESS_MM = 4.0
PIN_ANGULAR_SEGMENTS = 72
CRANK_WHEEL_RADIUS_MM = 22.5
CRANK_WHEEL_SEGMENTS = 96

# Horizontal z-tier stack.  Every one of the eleven moving rigid bodies (the
# crank wheel plus ten binary bars) receives a unique tier.  Adjacent tier
# planes are separated by 2.8 mm, leaving a printable 0.40 mm air gap between
# 2.4 mm thick bodies.  That 0.40 mm gap exceeds the required 0.30 mm FDM
# clearance even when horizontal silhouettes overlap.
TIER_PITCH_MM = 2.8
BASE_TO_TIER0_GAP_MM = 0.60
MINIMUM_REQUIRED_CLEARANCE_MM = 0.30
TIER_ORDER = {
    'crank_wheel_m': 0,
    'link_j_zx': 1,
    'link_b_yx': 2,
    'link_e_xv': 3,
    'link_d_yv': 4,
    'link_k_zw': 5,
    'link_c_yw': 6,
    'link_f_vu': 7,
    'link_g_wu': 8,
    'link_i_wt': 9,
    'link_h_ut': 10,
}

# The tabletop display stand is a flat horizontal plate in the demonstrator's
# horizontal motion plane.  The mechanism origin O is placed so the complete
# joint envelope, including conservative end-boss radius, remains inside the
# plate outline.  Y is the fixed frame pivot at (-a, -l) relative to O.
BASE_WIDTH_MM = 150.0
BASE_HEIGHT_MM = 160.0
BASE_CORNER_RADIUS_MM = 8.0
ORIGIN_O_ON_PLATE = (120.0, 108.0)
STANCE_GROOVE_WIDTH_MM = 0.9
STANCE_GROOVE_DEPTH_MM = 0.45
STANCE_GROOVE_MARGIN_MM = 5.0

# Binary-bar topology in the nomenclature used throughout the kit.  The fixed
# offsets a and l locate frame pivot Y relative to crank axle O; the remaining
# letters are moving bars, with m embodied by the crank wheel.
BAR_DEFINITIONS = (
    {'name': 'link_j_zx', 'letter': 'j', 'start': 'Z', 'end': 'X', 'tier': 1},
    {'name': 'link_b_yx', 'letter': 'b', 'start': 'Y', 'end': 'X', 'tier': 2},
    {'name': 'link_e_xv', 'letter': 'e', 'start': 'X', 'end': 'V', 'tier': 3},
    {'name': 'link_d_yv', 'letter': 'd', 'start': 'Y', 'end': 'V', 'tier': 4},
    {'name': 'link_k_zw', 'letter': 'k', 'start': 'Z', 'end': 'W', 'tier': 5},
    {'name': 'link_c_yw', 'letter': 'c', 'start': 'Y', 'end': 'W', 'tier': 6},
    {'name': 'link_f_vu', 'letter': 'f', 'start': 'V', 'end': 'U', 'tier': 7},
    {'name': 'link_g_wu', 'letter': 'g', 'start': 'W', 'end': 'U', 'tier': 8},
    {'name': 'link_i_wt', 'letter': 'i', 'start': 'W', 'end': 'T', 'tier': 9},
    {'name': 'link_h_ut', 'letter': 'h', 'start': 'U', 'end': 'T', 'tier': 10},
)

def signed_area(points):
    total = 0.0
    for index, point in enumerate(points):
        following = points[(index + 1) % len(points)]
        total += point[0] * following[1] - following[0] * point[1]
    return total * 0.5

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
    if length <= 0.0:
        raise ValueError('zero-length triangle normal')
    return (normal[0] / length, normal[1] / length, normal[2] / length)



# The planar triangulator below is a compact adaptation of the ear slicing
# method popularized by the ISC-licensed mapbox earcut library.  It is included
# here so the generator remains self-contained and uses only the Python standard
# library.  The input loops produced above are clean, non-intersecting, and
# oriented: outer CCW, holes clockwise.
class TriNode(object):
    __slots__ = ('index', 'x', 'y', 'prev', 'next', 'steiner')

    def __init__(self, index, x, y):
        self.index = index
        self.x = x
        self.y = y
        self.prev = None
        self.next = None
        self.steiner = False


def insert_node(index, x, y, last):
    node = TriNode(index, x, y)
    if last is None:
        node.prev = node
        node.next = node
    else:
        node.next = last.next
        node.prev = last
        last.next.prev = node
        last.next = node
    return node


def remove_node(node):
    node.next.prev = node.prev
    node.prev.next = node.next


def linked_ring(points, start, end):
    if end - start < 3:
        return None
    last = None
    # Loops are authored in the required orientation already: the outer plate
    # boundary is CCW and pivot bore loops are clockwise.  Preserve that ordering.
    for index in range(start, end):
        point = points[index]
        last = insert_node(index, point[0], point[1], last)
    if last is not None and same_node_point(last, last.next):
        remove_node(last)
        last = last.next
    return last


def ear_area(p, q, r):
    # Negative for a counter-clockwise triangle; this is the orientation
    # convention used by the ear slicing recurrence below.
    return (q.y - p.y) * (r.x - q.x) - (q.x - p.x) * (r.y - q.y)


def same_node_point(a, b):
    return a.x == b.x and a.y == b.y


def filter_points(start, end=None):
    if start is None:
        return start
    if end is None:
        end = start
    node = start
    again = True
    while again or node != end:
        again = False
        if (not node.steiner and (same_node_point(node, node.next) or ear_area(node.prev, node, node.next) == 0.0)):
            remove_node(node)
            node = end = node.prev
            if node == node.next:
                return None
            again = True
        else:
            node = node.next
    return end


def point_in_ear_triangle(ax, ay, bx, by, cx, cy, px, py):
    return (
        (cx - px) * (ay - py) - (ax - px) * (cy - py) >= 0.0
        and (ax - px) * (by - py) - (bx - px) * (ay - py) >= 0.0
        and (bx - px) * (cy - py) - (cx - px) * (by - py) >= 0.0
    )


def is_ear(node):
    a = node.prev
    b = node
    c = node.next
    if ear_area(a, b, c) >= 0.0:
        return False
    scan = node.next.next
    while scan != node.prev:
        if (point_in_ear_triangle(a.x, a.y, b.x, b.y, c.x, c.y, scan.x, scan.y)
                and ear_area(scan.prev, scan, scan.next) >= 0.0):
            return False
        scan = scan.next
    return True


def earcut_linked(start, triangles, pass_number=0):
    if start is None:
        return
    ear = start
    stop = ear
    while ear.prev != ear.next:
        previous = ear.prev
        following = ear.next
        if is_ear(ear):
            triangles.append((previous.index, ear.index, following.index))
            remove_node(ear)
            ear = following.next
            stop = following.next
            continue
        ear = following
        if ear == stop:
            if pass_number == 0:
                earcut_linked(filter_points(ear), triangles, 1)
            elif pass_number == 1:
                ear = cure_local_intersections(ear, triangles)
                earcut_linked(ear, triangles, 2)
            elif pass_number == 2:
                split_earcut(ear, triangles)
            break


def segments_intersect(p1, q1, p2, q2):
    if (same_node_point(p1, q1) and same_node_point(p2, q2)) or (same_node_point(p1, q2) and same_node_point(p2, q1)):
        return True
    return ((ear_area(p1, q1, p2) > 0.0) != (ear_area(p1, q1, q2) > 0.0)
            and (ear_area(p2, q2, p1) > 0.0) != (ear_area(p2, q2, q1) > 0.0))


def locally_inside(a, b):
    if ear_area(a.prev, a, a.next) < 0.0:
        return ear_area(a, b, a.next) >= 0.0 and ear_area(a, a.prev, b) >= 0.0
    return ear_area(a, b, a.prev) < 0.0 or ear_area(a, a.next, b) < 0.0


def cure_local_intersections(start, triangles):
    node = start
    first = True
    while first or node != start:
        first = False
        a = node.prev
        b = node.next.next
        if (not same_node_point(a, b) and segments_intersect(a, node, node.next, b)
                and locally_inside(a, b) and locally_inside(b, a)):
            triangles.append((a.index, node.index, b.index))
            remove_node(node)
            remove_node(node.next)
            node = start = b
        node = node.next
    return node


def intersects_polygon(a, b):
    node = a
    first = True
    while first or node != a:
        first = False
        if (node.index != a.index and node.next.index != a.index
                and node.index != b.index and node.next.index != b.index
                and segments_intersect(node, node.next, a, b)):
            return True
        node = node.next
    return False


def middle_inside(a, b):
    node = a
    first = True
    inside = False
    px = (a.x + b.x) * 0.5
    py = (a.y + b.y) * 0.5
    while first or node != a:
        first = False
        if ((node.y > py) != (node.next.y > py)
                and px < (node.next.x - node.x) * (py - node.y) / (node.next.y - node.y) + node.x):
            inside = not inside
        node = node.next
    return inside


def valid_diagonal(a, b):
    return (a.next.index != b.index and a.prev.index != b.index
            and not intersects_polygon(a, b)
            and locally_inside(a, b) and locally_inside(b, a) and middle_inside(a, b))


def split_polygon(a, b):
    a2 = TriNode(a.index, a.x, a.y)
    b2 = TriNode(b.index, b.x, b.y)
    an = a.next
    bp = b.prev
    a.next = b
    b.prev = a
    a2.next = an
    an.prev = a2
    b2.next = a2
    a2.prev = b2
    bp.next = b2
    b2.prev = bp
    return b2


def split_earcut(start, triangles):
    a = start
    first_a = True
    while first_a or a != start:
        first_a = False
        b = a.next.next
        while b != a.prev:
            if a.index != b.index and valid_diagonal(a, b):
                c = split_polygon(a, b)
                a = filter_points(a, a.next)
                c = filter_points(c, c.next)
                earcut_linked(a, triangles)
                earcut_linked(c, triangles)
                return
            b = b.next
        a = a.next


def leftmost_node(start):
    node = start
    leftmost = start
    first = True
    while first or node != start:
        first = False
        if node.x < leftmost.x:
            leftmost = node
        node = node.next
    return leftmost


def find_hole_bridge(hole, outer_node):
    node = outer_node
    first = True
    hx = hole.x
    hy = hole.y
    qx = -float('inf')
    bridge = None
    while first or node != outer_node:
        first = False
        if hy <= node.y and hy >= node.next.y and node.next.y - node.y != 0.0:
            x = node.x + (hy - node.y) * (node.next.x - node.x) / (node.next.y - node.y)
            if x <= hx and x > qx:
                qx = x
                if x == hx:
                    if hy == node.y:
                        return node
                    if hy == node.next.y:
                        return node.next
                bridge = node if node.x < node.next.x else node.next
        node = node.next

    if bridge is None:
        return None
    if hx == qx:
        return bridge.prev

    stop = bridge
    mx = bridge.x
    my = bridge.y
    tangent_min = float('inf')
    node = bridge.next
    while node != stop:
        hx_or_qx = hx if hy < my else qx
        qx_or_hx = qx if hy < my else hx
        if (hx >= node.x and node.x >= mx
                and point_in_ear_triangle(hx_or_qx, hy, mx, my, qx_or_hx, hy, node.x, node.y)):
            tangent = abs(hy - node.y) / (hx - node.x)
            if (tangent < tangent_min or (tangent == tangent_min and node.x > bridge.x)) and locally_inside(node, hole):
                bridge = node
                tangent_min = tangent
        node = node.next
    return bridge


def eliminate_hole(hole, outer_node):
    bridge = find_hole_bridge(hole, outer_node)
    if bridge is not None:
        linked = split_polygon(bridge, hole)
        filter_points(linked, linked.next)


def eliminate_holes(points, hole_indices, outer_node):
    queue = []
    for position, start in enumerate(hole_indices):
        end = hole_indices[position + 1] if position + 1 < len(hole_indices) else len(points)
        hole_ring = linked_ring(points, start, end)
        if hole_ring == hole_ring.next:
            hole_ring.steiner = True
        queue.append(leftmost_node(hole_ring))
    queue.sort(key=lambda node: node.x)
    for hole in queue:
        eliminate_hole(hole, outer_node)
        outer_node = filter_points(outer_node, outer_node.next)
    return outer_node


def triangulate_face_with_holes(outer, holes):
    """Triangulate the oriented planar face without artificial overlapping slits."""
    points = list(outer)
    hole_indices = []
    for hole in holes:
        hole_indices.append(len(points))
        points.extend(hole['points'])
    outer_node = linked_ring(points, 0, len(outer))
    if outer_node is None:
        raise ValueError('outer plate loop cannot be linked for triangulation')
    if hole_indices:
        outer_node = eliminate_holes(points, hole_indices, outer_node)
    raw = []
    earcut_linked(outer_node, raw)
    if len(raw) != len(points) + 2 * len(hole_indices) - 2:
        raise ValueError('unexpected planar triangle count %d' % len(raw))

    expected_area = signed_area(outer) + sum(signed_area(hole['points']) for hole in holes)
    checked = []
    triangle_area = 0.0
    for a_index, b_index, c_index in raw:
        triangle_points = [points[a_index], points[b_index], points[c_index]]
        area = signed_area(triangle_points)
        if area < 0.0:
            b_index, c_index = c_index, b_index
            area = -area
        if area <= 1.0e-12:
            raise ValueError('ear triangulation emitted a degenerate planar triangle')
        triangle_area += area
        checked.append((a_index, b_index, c_index))
    if abs(triangle_area - expected_area) > max(1.0e-7, abs(expected_area) * 1.0e-9):
        raise ValueError('planar triangulation area mismatch: expected %.12f got %.12f' % (expected_area, triangle_area))
    return points, checked, expected_area

def add_triangle(triangles, a, b, c):
    normal = normal_for(a, b, c)
    if sum(component * component for component in normal) <= 0.0:
        raise ValueError('degenerate triangle')
    triangles.append((a, b, c))


def extrude_triangulated_face(planar_points, surface_triangles, outer, holes, thickness):
    triangles = []
    half = thickness / 2.0

    def point3(point, z):
        return (point[0], point[1], z)

    for a_index, b_index, c_index in surface_triangles:
        a2 = planar_points[a_index]
        b2 = planar_points[b_index]
        c2 = planar_points[c_index]
        add_triangle(triangles, point3(a2, half), point3(b2, half), point3(c2, half))
        add_triangle(triangles, point3(a2, -half), point3(c2, -half), point3(b2, -half))

    def add_side_wall(loop):
        count = len(loop)
        for index in range(count):
            following = (index + 1) % count
            b0 = point3(loop[index], -half)
            b1 = point3(loop[following], -half)
            t0 = point3(loop[index], half)
            t1 = point3(loop[following], half)
            add_triangle(triangles, b0, b1, t1)
            add_triangle(triangles, b0, t1, t0)

    # The outer loop is CCW.  Hole loops are already clockwise, so the same
    # local ordering correctly points their normals into the empty bore.
    add_side_wall(outer)
    for hole in holes:
        add_side_wall(hole['points'])
    return triangles



def write_binary_stl(path, triangles, header_text):
    count = len(triangles)
    header = header_text.encode('ascii')[:80].ljust(80, b' ')
    with path.open('wb') as output:
        output.write(header)
        output.write(struct.pack('<I', count))
        for a, b, c in triangles:
            normal = normal_for(a, b, c)
            output.write(struct.pack('<3f', *normal))
            output.write(struct.pack('<3f', *a))
            output.write(struct.pack('<3f', *b))
            output.write(struct.pack('<3f', *c))
            output.write(struct.pack('<H', 0))
    expected_bytes = 84 + count * 50
    if path.stat().st_size != expected_bytes:
        raise AssertionError('binary STL byte length mismatch for ' + path.name)
    return count


def mesh_volume(triangles):
    volume = 0.0
    for a, b, c in triangles:
        volume += (a[0] * (b[1] * c[2] - b[2] * c[1])
                   - a[1] * (b[0] * c[2] - b[2] * c[0])
                   + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
    return volume



# ---------------------------------------------------------------------------
# Kit-specific planar profiles and solids
# ---------------------------------------------------------------------------


def distance_2d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def compensated_hole(center, segments=BORE_SEGMENTS, start_angle=0.0):
    """Clockwise regular-polygon bore whose flats are tangent to the ideal circle."""
    points = []
    for index in range(segments):
        angle = start_angle - TAU * index / segments
        points.append((
            center[0] + BORE_POLYGON_RADIUS_MM * math.cos(angle),
            center[1] + BORE_POLYGON_RADIUS_MM * math.sin(angle),
        ))
    if signed_area(points) >= 0.0:
        raise ValueError('bore loop is not clockwise')
    return {
        'points': points,
        'center': center,
        'ideal_diameter_mm': IDEAL_BORE_DIAMETER_MM,
        'polygon_radius_mm': BORE_POLYGON_RADIUS_MM,
        'segments': segments,
    }


def capsule_outline(length, radius, cap_segments=LINK_CAP_SEGMENTS):
    """CCW stadium boundary for a two-hole link, centers at (0,0) and (L,0)."""
    if length <= radius * 1.5:
        raise ValueError('link is too short for its end bosses')
    points = []
    # Left semicircle: top-left around the left side to bottom-left.
    for step in range(cap_segments + 1):
        angle = math.pi / 2.0 + math.pi * step / cap_segments
        points.append((radius * math.cos(angle), radius * math.sin(angle)))
    # Right semicircle: bottom-right around the right side to top-right.
    for step in range(cap_segments + 1):
        angle = 3.0 * math.pi / 2.0 + math.pi * step / cap_segments
        points.append((length + radius * math.cos(angle), radius * math.sin(angle)))
    if signed_area(points) <= 0.0:
        raise ValueError('capsule outline is not counter-clockwise')
    return points


def rounded_rectangle(width, height, radius, corner_segments=8):
    """CCW rounded rectangle in the positive XY quadrant with lower-left at (0,0)."""
    if radius <= 0.0 or radius * 2.0 >= min(width, height):
        raise ValueError('invalid rounded-rectangle corner radius')
    half_pi = math.pi / 2.0
    corners = [
        (width - radius, radius, -half_pi),
        (width - radius, height - radius, 0.0),
        (radius, height - radius, half_pi),
        (radius, radius, math.pi),
    ]
    points = []
    for center_x, center_y, start_angle in corners:
        for step in range(corner_segments + 1):
            angle = start_angle + half_pi * step / corner_segments
            point = (center_x + radius * math.cos(angle), center_y + radius * math.sin(angle))
            if points and distance_2d(point, points[-1]) < 1.0e-12:
                continue
            points.append(point)
    if signed_area(points) <= 0.0:
        raise ValueError('rounded rectangle is not counter-clockwise')
    return points


def translate_triangles(triangles, offset):
    ox, oy, oz = offset
    return [
        (
            (a[0] + ox, a[1] + oy, a[2] + oz),
            (b[0] + ox, b[1] + oy, b[2] + oz),
            (c[0] + ox, c[1] + oy, c[2] + oz),
        )
        for a, b, c in triangles
    ]


def rotate_translate_triangles(triangles, angle_deg, offset):
    angle = math.radians(angle_deg)
    ca = math.cos(angle)
    sa = math.sin(angle)
    ox, oy, oz = offset
    result = []
    for a, b, c in triangles:
        transformed = []
        for point in (a, b, c):
            x = point[0] * ca - point[1] * sa + ox
            y = point[0] * sa + point[1] * ca + oy
            transformed.append((x, y, point[2] + oz))
        result.append(tuple(transformed))
    return result


def extrude_face_at_zero(outer, holes, thickness):
    planar_points, surface_triangles, planar_area = triangulate_face_with_holes(outer, holes)
    triangles = extrude_triangulated_face(planar_points, surface_triangles, outer, holes, thickness)
    # The kernel extrudes about z=0; shift the solid so its print face is z=0.
    triangles = translate_triangles(triangles, (0.0, 0.0, thickness / 2.0))
    return triangles, planar_area, len(surface_triangles), len(planar_points)


def add_planar_face(triangles, planar_points, surface_triangles, z, upward):
    for a_index, b_index, c_index in surface_triangles:
        a2 = planar_points[a_index]
        b2 = planar_points[b_index]
        c2 = planar_points[c_index]
        a = (a2[0], a2[1], z)
        b = (b2[0], b2[1], z)
        c = (c2[0], c2[1], z)
        if upward:
            add_triangle(triangles, a, b, c)
        else:
            add_triangle(triangles, a, c, b)


def add_side_wall_range(triangles, loop, z_bottom, z_top):
    count = len(loop)
    for index in range(count):
        following = (index + 1) % count
        b0 = (loop[index][0], loop[index][1], z_bottom)
        b1 = (loop[following][0], loop[following][1], z_bottom)
        t0 = (loop[index][0], loop[index][1], z_top)
        t1 = (loop[following][0], loop[following][1], z_top)
        add_triangle(triangles, b0, b1, t1)
        add_triangle(triangles, b0, t1, t0)





# ---------------------------------------------------------------------------
# Kit-specific solids, kinematics, and clearance auditing
# ---------------------------------------------------------------------------


def slotted_pin_mesh(shaft_top, segments=PIN_ANGULAR_SEGMENTS):
    """Build one slotted snap-fit pin as a single manifold shell.

    Four 70-degree flexure fingers are separated by four 20-degree axial slots.
    The slots terminate in a horizontal floor inside the shaft and connect to a
    central relief bore.  The cylindrical grid shares exact boundary edges, so
    the solid is watertight without relying on overlapping Boolean shells.

    The coordinate system is print-oriented: the flange face lies at z=0 and
    the shaft rises upward.  During assembly a pin may be flipped so its narrow
    snap tip enters the bores first and the flange remains as the retaining cap.
    """
    if segments % 36 != 0:
        raise ValueError('pin angular segment count must align with the 10-degree slot grid')
    if shaft_top < 10.0:
        raise ValueError('shaft_top is too short for the snap-pin flexure profile')
    z_slot = shaft_top - 5.0
    z_relief = z_slot - 1.4
    z_top = shaft_top + 2.0
    r_inner = 0.9
    r_shaft = PIN_SHAFT_RADIUS_MM
    r_flange = 4.2
    profile = [
        (z_slot, r_shaft),
        (shaft_top - 0.6, r_shaft),
        (shaft_top - 0.35, 2.32),
        (shaft_top + 0.75, 2.32),
        (shaft_top + 1.42, SNAP_RIDGE_RADIUS_MM),
        (z_top - 0.4, 2.35),
        (z_top, 1.8),
    ]
    units = []
    for index in range(segments):
        angle = TAU * index / segments
        units.append((math.cos(angle), math.sin(angle)))

    def point(radius, z, index):
        return (radius * units[index][0], radius * units[index][1], z)

    def material_segment(index):
        # Segment index spans index -> index+1.  Each 90-degree quadrant has
        # a 10-degree slot, a 70-degree finger, then another 10-degree slot.
        degrees = ((index + 0.5) * 360.0 / segments) % 90.0
        return 10.0 <= degrees < 80.0

    def boundary_kind(index):
        degrees = (index * 360.0 / segments) % 90.0
        if abs(degrees - 10.0) < 1.0e-8:
            return 'start'
        if abs(degrees - 80.0) < 1.0e-8:
            return 'end'
        return None

    def radius_at(z):
        for index in range(len(profile) - 1):
            z0, r0 = profile[index]
            z1, r1 = profile[index + 1]
            if abs(z - z0) < 1.0e-12:
                return r0
            if abs(z - z1) < 1.0e-12:
                return r1
            if z0 < z < z1:
                return r0 + (r1 - r0) * (z - z0) / (z1 - z0)
        raise ValueError('pin profile interpolation outside slotted region')

    triangles = []

    # Bottom flange cap, oriented downward.
    center_bottom = (0.0, 0.0, 0.0)
    for index in range(segments):
        following = (index + 1) % segments
        add_triangle(triangles, center_bottom, point(r_flange, 0.0, following), point(r_flange, 0.0, index))

    # Outer flange cylinder.
    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(r_flange, 0.0, index)
        p01 = point(r_flange, 0.0, following)
        p10 = point(r_flange, 1.2, index)
        p11 = point(r_flange, 1.2, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

    # Exposed upward flange shoulder from the flange radius to the shank.
    for index in range(segments):
        following = (index + 1) % segments
        inner_i = point(r_shaft, 1.2, index)
        inner_j = point(r_shaft, 1.2, following)
        outer_i = point(r_flange, 1.2, index)
        outer_j = point(r_flange, 1.2, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    # Full cylindrical precision shank below the slot floor.
    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(r_shaft, 1.2, index)
        p01 = point(r_shaft, 1.2, following)
        p10 = point(r_shaft, z_slot, index)
        p11 = point(r_shaft, z_slot, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

    # Full circular central relief bore below the slot floor.  Its normals
    # point inward toward the empty bore.
    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(r_inner, z_relief, index)
        p01 = point(r_inner, z_relief, following)
        p10 = point(r_inner, z_slot, index)
        p11 = point(r_inner, z_slot, following)
        add_triangle(triangles, p00, p11, p01)
        add_triangle(triangles, p00, p10, p11)

    # Relief bore floor disk, facing upward into the empty bore.
    center_relief = (0.0, 0.0, z_relief)
    for index in range(segments):
        following = (index + 1) % segments
        add_triangle(triangles, center_relief, point(r_inner, z_relief, index), point(r_inner, z_relief, following))

    # Outer surfaces of the four independent snap fingers.
    for level in range(len(profile) - 1):
        z0, r0 = profile[level]
        z1, r1 = profile[level + 1]
        for index in range(segments):
            if not material_segment(index):
                continue
            following = (index + 1) % segments
            p00 = point(r0, z0, index)
            p01 = point(r0, z0, following)
            p10 = point(r1, z1, index)
            p11 = point(r1, z1, following)
            add_triangle(triangles, p00, p01, p11)
            add_triangle(triangles, p00, p11, p10)

    # Inner relief-bore surfaces of the snap fingers.
    for level in range(len(profile) - 1):
        z0, _r0 = profile[level]
        z1, _r1 = profile[level + 1]
        for index in range(segments):
            if not material_segment(index):
                continue
            following = (index + 1) % segments
            p00 = point(r_inner, z0, index)
            p01 = point(r_inner, z0, following)
            p10 = point(r_inner, z1, index)
            p11 = point(r_inner, z1, following)
            add_triangle(triangles, p00, p11, p01)
            add_triangle(triangles, p00, p10, p11)

    # Flat annular top surfaces of the separated fingers.
    r_top_outer = profile[-1][1]
    for index in range(segments):
        if not material_segment(index):
            continue
        following = (index + 1) % segments
        inner_i = point(r_inner, z_top, index)
        inner_j = point(r_inner, z_top, following)
        outer_i = point(r_top_outer, z_top, index)
        outer_j = point(r_top_outer, z_top, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    # Horizontal floors at the bottom of the axial slots.
    r_slot_outer = profile[0][1]
    for index in range(segments):
        if material_segment(index):
            continue
        following = (index + 1) % segments
        inner_i = point(r_inner, z_slot, index)
        inner_j = point(r_inner, z_slot, following)
        outer_i = point(r_slot_outer, z_slot, index)
        outer_j = point(r_slot_outer, z_slot, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    # Radial vertical slot walls.  Start and end boundaries are wound in
    # opposite directions so their normals face into the empty slots.
    z_levels = [z for z, _radius in profile]
    for index in range(segments):
        kind = boundary_kind(index)
        if kind is None:
            continue
        for level in range(len(z_levels) - 1):
            z0 = z_levels[level]
            z1 = z_levels[level + 1]
            r_outer0 = radius_at(z0)
            r_outer1 = radius_at(z1)
            inner_bottom = point(r_inner, z0, index)
            inner_top = point(r_inner, z1, index)
            outer_bottom = point(r_outer0, z0, index)
            outer_top = point(r_outer1, z1, index)
            if kind == 'start':
                add_triangle(triangles, inner_bottom, outer_bottom, outer_top)
                add_triangle(triangles, inner_bottom, outer_top, inner_top)
            else:
                add_triangle(triangles, inner_bottom, outer_top, outer_bottom)
                add_triangle(triangles, inner_bottom, inner_top, outer_top)

    return {
        'triangles': triangles,
        'shaft_top_z_mm': shaft_top,
        'overall_height_mm': z_top,
        'slot_floor_z_mm': z_slot,
        'relief_floor_z_mm': z_relief,
        'central_relief_bore_diameter_mm': r_inner * 2.0,
        'snap_ridge_max_diameter_mm': SNAP_RIDGE_RADIUS_MM * 2.0,
        'slot_count': 4,
        'slot_width_deg': 20.0,
        'finger_width_deg': 70.0,
    }


def annular_spacer_mesh(outer_radius, inner_radius, height, segments=64):
    """Build a flat annular tier-spacing collar as one manifold shell."""
    if outer_radius <= inner_radius or inner_radius <= 0.0 or height <= 0.0:
        raise ValueError('invalid annular spacer dimensions')
    units = []
    for index in range(segments):
        angle = TAU * index / segments
        units.append((math.cos(angle), math.sin(angle)))

    def point(radius, z, index):
        return (radius * units[index][0], radius * units[index][1], z)

    triangles = []
    for index in range(segments):
        following = (index + 1) % segments
        # Outer cylindrical wall, normals outward.
        p00 = point(outer_radius, 0.0, index)
        p01 = point(outer_radius, 0.0, following)
        p10 = point(outer_radius, height, index)
        p11 = point(outer_radius, height, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

        # Inner cylindrical wall, normals into the empty shaft bore.
        q00 = point(inner_radius, 0.0, index)
        q01 = point(inner_radius, 0.0, following)
        q10 = point(inner_radius, height, index)
        q11 = point(inner_radius, height, following)
        add_triangle(triangles, q00, q11, q01)
        add_triangle(triangles, q00, q10, q11)

        # Top annulus, normal upward.
        add_triangle(triangles, q10, p10, p11)
        add_triangle(triangles, q10, p11, q11)

        # Bottom annulus, normal downward.
        add_triangle(triangles, q00, p01, p00)
        add_triangle(triangles, q00, q01, p01)
    return triangles


def transformed_point(point, angle_deg, offset):
    angle = math.radians(angle_deg)
    ca = math.cos(angle)
    sa = math.sin(angle)
    return (
        point[0] * ca - point[1] * sa + offset[0],
        point[0] * sa + point[1] * ca + offset[1],
    )




# ---------------------------------------------------------------------------
# Exact Jansen kinematics, gait metrics, and z-tier clearance auditing
# ---------------------------------------------------------------------------


def circle_intersections(center_a, radius_a, center_b, radius_b):
    """Return both circle intersections using a deterministic stable construction."""
    dx = center_b[0] - center_a[0]
    dy = center_b[1] - center_a[1]
    distance = math.hypot(dx, dy)
    if distance <= 1.0e-12:
        raise ValueError('concentric circle intersection is not a point solution')
    external_margin = radius_a + radius_b - distance
    internal_margin = distance - abs(radius_a - radius_b)
    if external_margin < -1.0e-9 or internal_margin < -1.0e-9:
        raise ValueError('link assembly impossible: circles do not intersect')
    along = (radius_a * radius_a - radius_b * radius_b + distance * distance) / (2.0 * distance)
    height_sq = radius_a * radius_a - along * along
    if height_sq < -1.0e-9:
        raise ValueError('negative circle-intersection discriminant')
    height = math.sqrt(max(0.0, height_sq))
    mid_x = center_a[0] + along * dx / distance
    mid_y = center_a[1] + along * dy / distance
    offset_x = -dy / distance * height
    offset_y = dx / distance * height
    return [
        (mid_x + offset_x, mid_y + offset_y),
        (mid_x - offset_x, mid_y - offset_y),
    ]


def circle_assembly_margin(center_a, radius_a, center_b, radius_b):
    """Positive distance to either tangency branch of a two-circle constraint."""
    distance = distance_2d(center_a, center_b)
    return min(radius_a + radius_b - distance, distance - abs(radius_a - radius_b))


def select_branch(candidates, branch):
    if branch == 'max_y':
        return max(candidates, key=lambda point: point[1])
    if branch == 'min_y':
        return min(candidates, key=lambda point: point[1])
    if branch == 'min_x':
        return min(candidates, key=lambda point: point[0])
    if branch == 'max_x':
        return max(candidates, key=lambda point: point[0])
    raise ValueError('unknown circle-intersection branch ' + branch)


def jansen_pose(theta_deg):
    """Solve all joint positions for one crank angle in mechanism coordinates.

    O is the crank axle at (0,0); Y is the fixed frame pivot at (-a,-l); Z is
    the crank pin.  X is the upper Z/Y intersection, W the lower Z/Y
    intersection, V and U the left branches, and T the lower foot branch.  These
    are the branches that produce Jansen's flat-bottomed walking locus.
    """
    theta = math.radians(theta_deg)
    O = (0.0, 0.0)
    Y = (-JANSEN['a'], -JANSEN['l'])
    Z = (JANSEN['m'] * math.cos(theta), JANSEN['m'] * math.sin(theta))
    X = select_branch(circle_intersections(Z, JANSEN['j'], Y, JANSEN['b']), 'max_y')
    W = select_branch(circle_intersections(Z, JANSEN['k'], Y, JANSEN['c']), 'min_y')
    V = select_branch(circle_intersections(Y, JANSEN['d'], X, JANSEN['e']), 'min_x')
    U = select_branch(circle_intersections(V, JANSEN['f'], W, JANSEN['g']), 'min_x')
    T = select_branch(circle_intersections(U, JANSEN['h'], W, JANSEN['i']), 'min_y')
    pose = {
        'theta_deg': theta_deg,
        'O': O,
        'Y': Y,
        'Z': Z,
        'X': X,
        'W': W,
        'V': V,
        'U': U,
        'T': T,
    }

    checks = [
        ('m', distance_2d(O, Z), JANSEN['m']),
        ('j', distance_2d(Z, X), JANSEN['j']),
        ('b', distance_2d(Y, X), JANSEN['b']),
        ('k', distance_2d(Z, W), JANSEN['k']),
        ('c', distance_2d(Y, W), JANSEN['c']),
        ('d', distance_2d(Y, V), JANSEN['d']),
        ('e', distance_2d(X, V), JANSEN['e']),
        ('f', distance_2d(V, U), JANSEN['f']),
        ('g', distance_2d(W, U), JANSEN['g']),
        ('h', distance_2d(U, T), JANSEN['h']),
        ('i', distance_2d(W, T), JANSEN['i']),
    ]
    pose['max_link_length_error_mm'] = max(abs(measured - nominal) for _letter, measured, nominal in checks)
    pose['link_length_checks'] = checks
    pose['min_circle_assembly_margin_mm'] = min(
        circle_assembly_margin(Z, JANSEN['j'], Y, JANSEN['b']),
        circle_assembly_margin(Z, JANSEN['k'], Y, JANSEN['c']),
        circle_assembly_margin(Y, JANSEN['d'], X, JANSEN['e']),
        circle_assembly_margin(V, JANSEN['f'], W, JANSEN['g']),
        circle_assembly_margin(U, JANSEN['h'], W, JANSEN['i']),
    )
    return pose


def edge_vector(a, b):
    return (b[0] - a[0], b[1] - a[1])


def vector_add(a, b):
    return (a[0] + b[0], a[1] + b[1])


def loop_closure_mm(points):
    """Floating-point vector sum around a closed positional loop."""
    total = (0.0, 0.0)
    for index, point in enumerate(points):
        following = points[(index + 1) % len(points)]
        total = vector_add(total, edge_vector(point, following))
    return math.hypot(total[0], total[1])


def pose_loop_closures(pose):
    return {
        'input_four_bar_OZXY_mm': loop_closure_mm([pose['O'], pose['Z'], pose['X'], pose['Y']]),
        'lower_four_bar_OZWY_mm': loop_closure_mm([pose['O'], pose['Z'], pose['W'], pose['Y']]),
        'hip_triad_YXV_mm': loop_closure_mm([pose['Y'], pose['X'], pose['V']]),
        'foot_triad_WUT_mm': loop_closure_mm([pose['W'], pose['U'], pose['T']]),
    }


def kinematics_audit(sample_count=SOLVER_POSES):
    max_link_error = 0.0
    max_loop_error = 0.0
    min_circle_margin = float('inf')
    loop_maxima = {
        'input_four_bar_OZXY_mm': 0.0,
        'lower_four_bar_OZWY_mm': 0.0,
        'hip_triad_YXV_mm': 0.0,
        'foot_triad_WUT_mm': 0.0,
    }
    for theta_deg in range(sample_count):
        pose = jansen_pose(theta_deg)
        max_link_error = max(max_link_error, pose['max_link_length_error_mm'])
        min_circle_margin = min(min_circle_margin, pose['min_circle_assembly_margin_mm'])
        loops = pose_loop_closures(pose)
        for name, value in loops.items():
            loop_maxima[name] = max(loop_maxima[name], value)
            max_loop_error = max(max_loop_error, value)
    return {
        'sample_count': sample_count,
        'theta_values_deg': 'exactly 0 through 359 in one-degree steps',
        'max_link_length_error_mm': max_link_error,
        'max_loop_closure_error_mm': max_loop_error,
        'loop_closure_maxima_mm': loop_maxima,
        'min_circle_assembly_margin_mm': min_circle_margin,
        'fixed_pivot_OY_distance_mm': FIXED_PIVOT_DISTANCE_MM,
        'fixed_pivot_formula': 'sqrt(a^2 + l^2)',
    }


def foot_positions(sample_count=GAIT_SAMPLES):
    result = []
    for index in range(sample_count):
        theta_deg = 360.0 * index / sample_count
        result.append(jansen_pose(theta_deg)['T'])
    return result


def longest_stance_arc(mask):
    """Return indices of the longest circular contiguous True run."""
    false_positions = [index for index, value in enumerate(mask) if not value]
    if not false_positions:
        return list(range(len(mask)))
    if len(false_positions) == len(mask):
        return []
    start = (false_positions[0] + 1) % len(mask)
    runs = []
    current = []
    for offset in range(len(mask)):
        index = (start + offset) % len(mask)
        if mask[index]:
            current.append(index)
        elif current:
            runs.append(current)
            current = []
    if current:
        runs.append(current)
    return max(runs, key=len)


def gait_metrics(sample_count=GAIT_SAMPLES):
    """Compute deterministic gait-locus metrics from dense exact pose samples.

    The stance arc is the longest contiguous crank-angle interval in the lowest
    15 percent of the foot's vertical range.  Velocity constancy is reported
    honestly rather than idealized: dx/dtheta is evaluated on the central half
    of that stance arc, trimming the acceleration/deceleration endpoints.
    """
    points = foot_positions(sample_count)
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    min_y = min(ys)
    max_y = max(ys)
    lift = max_y - min_y
    threshold = min_y + 0.15 * lift
    mask = [y <= threshold for y in ys]
    stance = longest_stance_arc(mask)
    if not stance:
        raise AssertionError('no stance arc found in Jansen foot locus')
    start_index = stance[0]
    end_index = stance[-1]
    start_deg = 360.0 * start_index / sample_count
    end_deg = 360.0 * end_index / sample_count
    if end_index < start_index:
        end_deg += 360.0

    angular_step_rad = TAU / sample_count
    velocities = []
    for index in stance:
        velocities.append((xs[(index + 1) % sample_count] - xs[(index - 1) % sample_count]) / (2.0 * angular_step_rad))
    trim = len(velocities) // 4
    central = velocities[trim:len(velocities) - trim]
    if len(central) < 8:
        raise AssertionError('central stance velocity sample is too short')
    mean_velocity = sum(central) / len(central)
    variance = sum((value - mean_velocity) * (value - mean_velocity) for value in central) / len(central)
    stdev = math.sqrt(variance)
    max_deviation = max(abs(value - mean_velocity) for value in central)
    stance_ys = [ys[index] for index in stance]

    return {
        'sample_count': sample_count,
        'definition': 'stance is the longest contiguous arc in the lowest 15 percent of vertical foot range; velocity statistics use the central half of that arc',
        'foot_min_x_mm': min(xs),
        'foot_max_x_mm': max(xs),
        'foot_min_y_mm': min_y,
        'foot_max_y_mm': max_y,
        'total_horizontal_span_mm': max(xs) - min(xs),
        'vertical_lift_mm': lift,
        'stance_threshold_y_mm': threshold,
        'stance_sample_count': len(stance),
        'stance_fraction_of_crank_cycle': len(stance) / float(sample_count),
        'stance_crank_angle_deg': 360.0 * len(stance) / sample_count,
        'stance_start_deg': start_deg,
        'stance_end_deg_unwrapped': end_deg,
        'stance_horizontal_travel_mm': abs(xs[end_index] - xs[start_index]),
        'stance_vertical_variation_mm': max(stance_ys) - min(stance_ys),
        'central_stance_mean_dx_per_rad_mm': mean_velocity,
        'central_stance_speed_stddev_mm_per_rad': stdev,
        'central_stance_speed_coefficient_of_variation': stdev / abs(mean_velocity),
        'central_stance_speed_max_deviation_percent': 100.0 * max_deviation / abs(mean_velocity),
        'central_stance_speed_direction': 'single-sign forward +x' if all(value > 0.0 for value in central) else 'mixed sign',
    }


def tier_bottom_z(tier):
    return BASE_THICKNESS_MM + BASE_TO_TIER0_GAP_MM + tier * TIER_PITCH_MM


def tier_top_z(tier):
    return tier_bottom_z(tier) + LINK_THICKNESS_MM


def mechanism_bodies(pose):
    """Describe the crank wheel and ten binary bars at one exact pose."""
    bodies = {
        'crank_wheel_m': {
            'start': pose['O'], 'end': pose['Z'],
            'joints': frozenset(('O', 'Z')),
            'length_mm': JANSEN['m'],
            'horizontal_radius_mm': CRANK_WHEEL_RADIUS_MM,
            'shape': 'crank disk conservatively bounded by its outer radius',
        }
    }
    for definition in BAR_DEFINITIONS:
        letter = definition['letter']
        bodies[definition['name']] = {
            'start': pose[definition['start']],
            'end': pose[definition['end']],
            'joints': frozenset((definition['start'], definition['end'])),
            'length_mm': JANSEN[letter],
            'horizontal_radius_mm': LINK_BOSS_RADIUS_MM,
            'shape': 'conservative capsule around the exact pin-center segment',
        }
    return bodies


def point_segment_distance_2d(point, start, end):
    vx = end[0] - start[0]
    vy = end[1] - start[1]
    wx = point[0] - start[0]
    wy = point[1] - start[1]
    denominator = vx * vx + vy * vy
    if denominator <= 0.0:
        return math.hypot(wx, wy)
    parameter = (wx * vx + wy * vy) / denominator
    parameter = max(0.0, min(1.0, parameter))
    closest_x = start[0] + parameter * vx
    closest_y = start[1] + parameter * vy
    return math.hypot(point[0] - closest_x, point[1] - closest_y)


def orientation_2d(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def segments_properly_intersect_2d(a, b, c, d):
    ab_c = orientation_2d(a, b, c)
    ab_d = orientation_2d(a, b, d)
    cd_a = orientation_2d(c, d, a)
    cd_b = orientation_2d(c, d, b)
    return (ab_c * ab_d < 0.0) and (cd_a * cd_b < 0.0)


def segment_distance_2d(a, b, c, d):
    if segments_properly_intersect_2d(a, b, c, d):
        return 0.0
    return min(
        point_segment_distance_2d(a, c, d),
        point_segment_distance_2d(b, c, d),
        point_segment_distance_2d(c, a, b),
        point_segment_distance_2d(d, a, b),
    )


def collision_audit(sample_count=SOLVER_POSES):
    """Audit conservative rigid-body clearances at exactly 360 crank poses.

    Bars are treated as solid capsules of the full boss radius even though bore
    material is removed; the crank is treated as its full outer disk.  Thus all
    horizontal overlaps are intentionally over-counted.  Because all eleven
    moving bodies occupy unique z tiers, every horizontal overlap is still
    separated by at least the 0.40 mm adjacent-tier air gap.
    """
    tiers = [TIER_ORDER[name] for name in sorted(TIER_ORDER)]
    if len(set(tiers)) != len(tiers):
        raise AssertionError('z-tier assignments are not unique')
    if sorted(tiers) != list(range(11)):
        raise AssertionError('moving-body tiers must be exactly 0 through 10')
    adjacent_gap = TIER_PITCH_MM - LINK_THICKNESS_MM
    if adjacent_gap < MINIMUM_REQUIRED_CLEARANCE_MM:
        raise AssertionError('adjacent tier air gap is below the required FDM clearance')

    pair_sample_count = 0
    connected_overlap_pair_samples = 0
    unconnected_overlap_pair_samples = 0
    collision_violations = []
    minimum_vertical_gap = float('inf')
    minimum_horizontal_clearance = float('inf')
    minimum_clearance_lower_bound = float('inf')
    maximum_horizontal_overlap = 0.0

    for theta_deg in range(sample_count):
        pose = jansen_pose(theta_deg)
        bodies = mechanism_bodies(pose)
        for first_name, second_name in itertools.combinations(sorted(bodies), 2):
            first = bodies[first_name]
            second = bodies[second_name]
            tier_difference = abs(TIER_ORDER[first_name] - TIER_ORDER[second_name])
            vertical_gap = tier_difference * TIER_PITCH_MM - LINK_THICKNESS_MM
            centerline_distance = segment_distance_2d(first['start'], first['end'], second['start'], second['end'])
            horizontal_clearance = centerline_distance - first['horizontal_radius_mm'] - second['horizontal_radius_mm']
            lower_bound = math.hypot(max(0.0, horizontal_clearance), vertical_gap)
            pair_sample_count += 1
            minimum_vertical_gap = min(minimum_vertical_gap, vertical_gap)
            minimum_horizontal_clearance = min(minimum_horizontal_clearance, horizontal_clearance)
            minimum_clearance_lower_bound = min(minimum_clearance_lower_bound, lower_bound)
            if horizontal_clearance < 0.0:
                maximum_horizontal_overlap = max(maximum_horizontal_overlap, -horizontal_clearance)
                if first['joints'] & second['joints']:
                    connected_overlap_pair_samples += 1
                else:
                    unconnected_overlap_pair_samples += 1
            if (vertical_gap < MINIMUM_REQUIRED_CLEARANCE_MM
                    and horizontal_clearance < MINIMUM_REQUIRED_CLEARANCE_MM):
                collision_violations.append({
                    'theta_deg': float(theta_deg),
                    'first': first_name,
                    'second': second_name,
                    'vertical_gap_mm': vertical_gap,
                    'horizontal_clearance_mm': horizontal_clearance,
                })

    return {
        'sample_count': sample_count,
        'theta_values_deg': 'exactly 0 through 359 in one-degree steps',
        'pair_sample_count': pair_sample_count,
        'model': 'conservative capsule/disk extrusions; pivot bores treated as solid for overlap detection',
        'tier_order': dict(TIER_ORDER),
        'link_thickness_mm': LINK_THICKNESS_MM,
        'tier_pitch_mm': TIER_PITCH_MM,
        'tier0_bottom_z_mm': tier_bottom_z(0),
        'top_z_mm': tier_top_z(max(TIER_ORDER.values())),
        'base_to_lowest_link_air_gap_mm': BASE_TO_TIER0_GAP_MM,
        'minimum_required_clearance_mm': MINIMUM_REQUIRED_CLEARANCE_MM,
        'minimum_vertical_gap_mm': minimum_vertical_gap,
        'minimum_horizontal_clearance_mm': minimum_horizontal_clearance,
        'maximum_horizontal_overlap_mm': maximum_horizontal_overlap,
        'minimum_clearance_lower_bound_mm': minimum_clearance_lower_bound,
        'connected_overlap_pair_samples': connected_overlap_pair_samples,
        'unconnected_overlap_pair_samples': unconnected_overlap_pair_samples,
        'collision_violations': len(collision_violations),
        'collision_violation_examples': collision_violations[:5],
        'fastener_note': 'snap pins and spacer collars are intentional coaxial fasteners and are not counted as unintended collisions',
    }


def motion_envelope_audit(sample_count=SOLVER_POSES):
    """Audit conservative moving-body XY extents against the tabletop stand.

    Binary-bar capsules have exact endpoint bounding boxes expanded by the boss
    radius.  The crank is a disk about O, not a capsule around O-Z; this audit
    therefore uses the smaller exact disk footprint while the collision sweep
    intentionally uses the larger capsule conservative bound.
    """
    min_x = -CRANK_WHEEL_RADIUS_MM
    max_x = CRANK_WHEEL_RADIUS_MM
    min_y = -CRANK_WHEEL_RADIUS_MM
    max_y = CRANK_WHEEL_RADIUS_MM
    for theta_deg in range(sample_count):
        pose = jansen_pose(theta_deg)
        for definition in BAR_DEFINITIONS:
            start = pose[definition['start']]
            end = pose[definition['end']]
            min_x = min(min_x, min(start[0], end[0]) - LINK_BOSS_RADIUS_MM)
            max_x = max(max_x, max(start[0], end[0]) + LINK_BOSS_RADIUS_MM)
            min_y = min(min_y, min(start[1], end[1]) - LINK_BOSS_RADIUS_MM)
            max_y = max(max_y, max(start[1], end[1]) + LINK_BOSS_RADIUS_MM)
    plate_min_x = ORIGIN_O_ON_PLATE[0] + min_x
    plate_max_x = ORIGIN_O_ON_PLATE[0] + max_x
    plate_min_y = ORIGIN_O_ON_PLATE[1] + min_y
    plate_max_y = ORIGIN_O_ON_PLATE[1] + max_y
    margins = {
        'left_mm': plate_min_x,
        'right_mm': BASE_WIDTH_MM - plate_max_x,
        'bottom_mm': plate_min_y,
        'top_mm': BASE_HEIGHT_MM - plate_max_y,
    }
    return {
        'sample_count': sample_count,
        'model': 'exact crank disk plus endpoint-expanded conservative binary-bar capsule bounding boxes',
        'mechanism_bounds_mm': {
            'x_mm': [min_x, max_x],
            'y_mm': [min_y, max_y],
        },
        'plate_bounds_mm': {
            'x_mm': [plate_min_x, plate_max_x],
            'y_mm': [plate_min_y, plate_max_y],
        },
        'edge_margins_mm': margins,
        'minimum_edge_margin_mm': min(margins.values()),
    }


# ---------------------------------------------------------------------------
# Kit-specific manifold solids and print layouts
# ---------------------------------------------------------------------------


def circle_outline(center, radius, segments=CRANK_WHEEL_SEGMENTS, start_angle=0.0):
    points = []
    for index in range(segments):
        angle = start_angle + TAU * index / segments
        points.append((center[0] + radius * math.cos(angle), center[1] + radius * math.sin(angle)))
    if signed_area(points) <= 0.0:
        raise ValueError('circle outline is not counter-clockwise')
    return points


def stance_groove_geometry(gait):
    y = ORIGIN_O_ON_PLATE[1] + gait['foot_min_y_mm']
    x_min = ORIGIN_O_ON_PLATE[0] + gait['foot_min_x_mm'] - STANCE_GROOVE_MARGIN_MM
    x_max = ORIGIN_O_ON_PLATE[0] + gait['foot_max_x_mm'] + STANCE_GROOVE_MARGIN_MM
    half = STANCE_GROOVE_WIDTH_MM / 2.0
    y_min = y - half
    y_max = y + half
    return {
        'x_min': x_min,
        'x_max': x_max,
        'y_center': y,
        'y_min': y_min,
        'y_max': y_max,
        'loop_ccw': [
            (x_min, y_min),
            (x_max, y_min),
            (x_max, y_max),
            (x_min, y_max),
        ],
    }


def build_baseplate(gait):
    """Build the flat tabletop display stand with pivot bores and stride datum.

    The foot-floor reference is a recessed horizontal groove, not a raised
    rail, so no base feature intersects the horizontal swept envelopes of the
    moving links.  Its pocket uses shared triangulated boundaries and remains
    part of the same watertight shell.
    """
    outer = rounded_rectangle(BASE_WIDTH_MM, BASE_HEIGHT_MM, BASE_CORNER_RADIUS_MM, corner_segments=10)
    origin_o = ORIGIN_O_ON_PLATE
    pivot_y = (origin_o[0] - JANSEN['a'], origin_o[1] - JANSEN['l'])
    holes = [
        compensated_hole(origin_o),
        compensated_hole(pivot_y),
    ]
    groove = stance_groove_geometry(gait)
    groove_loop_ccw = groove['loop_ccw']
    if signed_area(groove_loop_ccw) <= 0.0:
        raise AssertionError('stance groove loop orientation is invalid')
    groove_loop_cw = list(reversed(groove_loop_ccw))

    bottom_points, bottom_surface, bottom_area = triangulate_face_with_holes(outer, holes)
    top_holes = holes + [{'points': groove_loop_cw}]
    top_points, top_surface, top_area = triangulate_face_with_holes(outer, top_holes)

    triangles = []
    add_planar_face(triangles, bottom_points, bottom_surface, 0.0, upward=False)
    add_planar_face(triangles, top_points, top_surface, BASE_THICKNESS_MM, upward=True)
    add_side_wall_range(triangles, outer, 0.0, BASE_THICKNESS_MM)
    for hole in holes:
        add_side_wall_range(triangles, hole['points'], 0.0, BASE_THICKNESS_MM)

    groove_floor_z = BASE_THICKNESS_MM - STANCE_GROOVE_DEPTH_MM
    add_side_wall_range(triangles, groove_loop_cw, groove_floor_z, BASE_THICKNESS_MM)
    groove_floor_3d = [(x, y, groove_floor_z) for x, y in groove_loop_ccw]
    add_triangle(triangles, groove_floor_3d[0], groove_floor_3d[1], groove_floor_3d[2])
    add_triangle(triangles, groove_floor_3d[0], groove_floor_3d[2], groove_floor_3d[3])

    metadata = {
        'width_mm': BASE_WIDTH_MM,
        'height_mm': BASE_HEIGHT_MM,
        'thickness_mm': BASE_THICKNESS_MM,
        'crank_axle_O_center_mm': origin_o,
        'fixed_pivot_Y_center_mm': pivot_y,
        'fixed_pivot_OY_distance_mm': distance_2d(origin_o, pivot_y),
        'stance_groove': {
            'x_min_mm': groove['x_min'],
            'x_max_mm': groove['x_max'],
            'y_center_mm': groove['y_center'],
            'width_mm': STANCE_GROOVE_WIDTH_MM,
            'depth_mm': STANCE_GROOVE_DEPTH_MM,
            'construction': 'recessed pocket with shared manifold boundary; no raised obstruction',
        },
        'planar_material_area_mm2': bottom_area,
        'top_material_area_outside_groove_mm2': top_area,
        'surface_triangles': len(bottom_surface) + len(top_surface),
        'planar_points': len(bottom_points) + len(top_points),
        'orientation_note': 'horizontal tabletop motion-plane stand; not a vertical wall-frame model',
    }
    return triangles, metadata


def build_link_mesh(length):
    outer = capsule_outline(length, LINK_BOSS_RADIUS_MM)
    holes = [
        compensated_hole((0.0, 0.0)),
        compensated_hole((length, 0.0)),
    ]
    triangles, planar_area, surface_count, planar_count = extrude_face_at_zero(
        outer, holes, LINK_THICKNESS_MM)
    metadata = {
        'center_distance_mm': length,
        'thickness_mm': LINK_THICKNESS_MM,
        'boss_radius_mm': LINK_BOSS_RADIUS_MM,
        'radial_edge_wall_at_ideal_bore_mm': LINK_BOSS_RADIUS_MM - IDEAL_BORE_RADIUS_MM,
        'planar_material_area_mm2': planar_area,
        'surface_triangles': surface_count,
        'planar_points': planar_count,
    }
    return triangles, metadata


def build_links_print_plate():
    placements = [
        {'part': 'link_h_ut', 'letter': 'h', 'x': 10.0, 'y': 12.0, 'rotation_deg': 0.0},
        {'part': 'link_k_zw', 'letter': 'k', 'x': 94.0, 'y': 12.0, 'rotation_deg': 0.0},
        {'part': 'link_e_xv', 'letter': 'e', 'x': 10.0, 'y': 28.0, 'rotation_deg': 0.0},
        {'part': 'link_j_zx', 'letter': 'j', 'x': 94.0, 'y': 28.0, 'rotation_deg': 0.0},
        {'part': 'link_i_wt', 'letter': 'i', 'x': 10.0, 'y': 44.0, 'rotation_deg': 0.0},
        {'part': 'link_b_yx', 'letter': 'b', 'x': 94.0, 'y': 44.0, 'rotation_deg': 0.0},
        {'part': 'link_d_yv', 'letter': 'd', 'x': 10.0, 'y': 60.0, 'rotation_deg': 0.0},
        {'part': 'link_f_vu', 'letter': 'f', 'x': 94.0, 'y': 60.0, 'rotation_deg': 0.0},
        {'part': 'link_c_yw', 'letter': 'c', 'x': 10.0, 'y': 76.0, 'rotation_deg': 0.0},
        {'part': 'link_g_wu', 'letter': 'g', 'x': 94.0, 'y': 76.0, 'rotation_deg': 0.0},
    ]
    meshes = {}
    part_geometry = {}
    lengths = sorted(set(JANSEN[item['letter']] for item in placements), reverse=True)
    for length in lengths:
        mesh, metadata = build_link_mesh(length)
        meshes[length] = mesh
        part_geometry['%.1f' % length] = metadata

    triangles = []
    layout = []
    for item in placements:
        length = JANSEN[item['letter']]
        offset = (item['x'], item['y'], 0.0)
        triangles.extend(rotate_translate_triangles(meshes[length], item['rotation_deg'], offset))
        first = transformed_point((0.0, 0.0), item['rotation_deg'], offset)
        second = transformed_point((length, 0.0), item['rotation_deg'], offset)
        layout.append({
            'part': item['part'],
            'letter': item['letter'],
            'nominal_center_distance_mm': length,
            'hole_center_a_mm': [first[0], first[1]],
            'hole_center_b_mm': [second[0], second[1]],
            'measured_center_distance_mm': distance_2d(first, second),
            'rotation_deg': item['rotation_deg'],
            'thickness_mm': LINK_THICKNESS_MM,
            'assembly_z_tier': TIER_ORDER[item['part']],
            'assembly_z_bottom_mm': tier_bottom_z(TIER_ORDER[item['part']]),
        })
    return triangles, {
        'layout': layout,
        'link_geometry': part_geometry,
        'packing_note': 'zero-support flat layout of ten independent binary bars; crank wheel and fasteners are separate plates',
    }


def build_crank_wheel_mesh():
    outer = circle_outline((0.0, 0.0), CRANK_WHEEL_RADIUS_MM)
    holes = [
        compensated_hole((0.0, 0.0)),
        compensated_hole((JANSEN['m'], 0.0)),
    ]
    triangles, planar_area, surface_count, planar_count = extrude_face_at_zero(
        outer, holes, LINK_THICKNESS_MM)
    metadata = {
        'outer_radius_mm': CRANK_WHEEL_RADIUS_MM,
        'outer_diameter_mm': 2.0 * CRANK_WHEEL_RADIUS_MM,
        'center_distance_OZ_mm': JANSEN['m'],
        'thickness_mm': LINK_THICKNESS_MM,
        'rim_stock_outside_crank_bore_mm': CRANK_WHEEL_RADIUS_MM - (JANSEN['m'] + IDEAL_BORE_RADIUS_MM),
        'planar_material_area_mm2': planar_area,
        'surface_triangles': surface_count,
        'planar_points': planar_count,
    }
    return triangles, metadata


def build_crank_wheel_printable():
    triangles, metadata = build_crank_wheel_mesh()
    center = (30.0, 30.0)
    triangles = translate_triangles(triangles, (center[0], center[1], 0.0))
    metadata = dict(metadata)
    metadata['print_center_xy_mm'] = center
    metadata['assembly_z_tier'] = TIER_ORDER['crank_wheel_m']
    metadata['assembly_z_bottom_mm'] = tier_bottom_z(0)
    return triangles, metadata


def build_pins_print_plate():
    plans = [
        {'part': 'fixed_o_axle_pin', 'kind': 'fixed_o_axle', 'shaft_top_mm': 10.0, 'x': 12.0, 'y': 12.0, 'use': 'crank axle O through base and tier 0'},
        {'part': 'fixed_y_frame_pin', 'kind': 'fixed_y_frame', 'shaft_top_mm': 25.0, 'x': 24.0, 'y': 12.0, 'use': 'fixed frame pivot Y through base plus tiers 2, 4, and 6'},
        {'part': 'crank_z_joint_pin', 'kind': 'crank_z_joint', 'shaft_top_mm': 17.5, 'x': 36.0, 'y': 12.0, 'use': 'crank pin Z joining wheel, j, and k'},
        {'part': 'x_joint_pin', 'kind': 'moving_joint_x', 'shaft_top_mm': 10.0, 'x': 48.0, 'y': 12.0, 'use': 'joint X joining j, b, and e'},
        {'part': 'w_joint_pin', 'kind': 'moving_joint_w', 'shaft_top_mm': 15.0, 'x': 60.0, 'y': 12.0, 'use': 'joint W joining k, c, g, and i'},
        {'part': 'v_joint_pin', 'kind': 'moving_joint_v', 'shaft_top_mm': 15.0, 'x': 72.0, 'y': 12.0, 'use': 'joint V joining d, e, and f'},
        {'part': 'u_joint_pin', 'kind': 'moving_joint_u', 'shaft_top_mm': 12.0, 'x': 84.0, 'y': 12.0, 'use': 'joint U joining f, g, and h'},
        {'part': 't_foot_pin', 'kind': 'foot_joint_t', 'shaft_top_mm': 10.0, 'x': 96.0, 'y': 12.0, 'use': 'foot tip joint T joining h and i'},
        {'part': 'spare_long_joint_pin', 'kind': 'spare_long_joint', 'shaft_top_mm': 15.0, 'x': 108.0, 'y': 12.0, 'use': 'spare long moving-joint pin'},
        {'part': 'spare_short_joint_pin', 'kind': 'spare_short_joint', 'shaft_top_mm': 10.0, 'x': 120.0, 'y': 12.0, 'use': 'spare short moving-joint pin'},
    ]
    pin_specs = {}
    for shaft_top in sorted(set(item['shaft_top_mm'] for item in plans)):
        pin_specs[shaft_top] = slotted_pin_mesh(shaft_top)

    triangles = []
    layout = []
    for item in plans:
        spec = pin_specs[item['shaft_top_mm']]
        triangles.extend(translate_triangles(spec['triangles'], (item['x'], item['y'], 0.0)))
        layout.append({
            'part': item['part'],
            'kind': item['kind'],
            'center_xy_mm': [item['x'], item['y']],
            'flange_diameter_mm': 8.4,
            'shank_diameter_mm': PIN_NOMINAL_DIAMETER_MM,
            'shaft_top_z_mm': spec['shaft_top_z_mm'],
            'overall_height_mm': spec['overall_height_mm'],
            'central_relief_bore_diameter_mm': spec['central_relief_bore_diameter_mm'],
            'snap_ridge_max_diameter_mm': spec['snap_ridge_max_diameter_mm'],
            'slot_floor_z_mm': spec['slot_floor_z_mm'],
            'relief_floor_z_mm': spec['relief_floor_z_mm'],
            'slot_count': spec['slot_count'],
            'slot_width_deg': spec['slot_width_deg'],
            'finger_width_deg': spec['finger_width_deg'],
            'use': item['use'],
        })

    adjacent_gap = TIER_PITCH_MM - LINK_THICKNESS_MM
    spacer_specs = [
        {'kind': 'tier_gap_shim', 'height_mm': adjacent_gap, 'required': 8, 'included': 10, 'use': '0.40 mm shim for adjacent occupied tiers'},
        {'kind': 'two_empty_pitch_spacer', 'height_mm': 2.0 * TIER_PITCH_MM - LINK_THICKNESS_MM, 'required': 4, 'included': 5, 'use': '3.20 mm spacer where a joint skips one tier'},
        {'kind': 'three_empty_pitch_spacer', 'height_mm': 3.0 * TIER_PITCH_MM - LINK_THICKNESS_MM, 'required': 1, 'included': 2, 'use': '6.00 mm spacer where a joint skips two tiers'},
        {'kind': 'four_empty_pitch_spacer', 'height_mm': 4.0 * TIER_PITCH_MM - LINK_THICKNESS_MM, 'required': 1, 'included': 2, 'use': '8.80 mm spacer where a joint skips three tiers'},
        {'kind': 'fixed_y_base_spacer', 'height_mm': tier_bottom_z(2) - BASE_THICKNESS_MM, 'required': 1, 'included': 2, 'use': '6.20 mm spacer from base top to tier 2 at fixed pivot Y'},
        {'kind': 'fixed_o_base_shim', 'height_mm': BASE_TO_TIER0_GAP_MM, 'required': 1, 'included': 2, 'use': '0.60 mm shim from base top to crank tier 0 at axle O'},
    ]
    spacer_plans = []
    for spec in spacer_specs:
        for index in range(spec['included']):
            spacer_plans.append({
                'part': '%s_%d' % (spec['kind'], index + 1),
                'kind': spec['kind'],
                'height_mm': spec['height_mm'],
                'required_count': spec['required'],
                'included_count': spec['included'],
                'use': spec['use'] + ('' if index < spec['required'] else ' (spare)'),
            })
    spacer_inner_radius = PIN_SHAFT_RADIUS_MM + 0.35
    spacer_outer_radius = 4.05
    spacer_layout = []
    for index, item in enumerate(spacer_plans):
        row = 0 if index < 12 else 1
        x = 12.0 + 12.0 * (index % 12)
        y = 30.0 + 16.0 * row
        mesh = annular_spacer_mesh(spacer_outer_radius, spacer_inner_radius, item['height_mm'], segments=64)
        triangles.extend(translate_triangles(mesh, (x, y, 0.0)))
        spacer_layout.append({
            'part': item['part'],
            'kind': item['kind'],
            'center_xy_mm': [x, y],
            'outer_diameter_mm': spacer_outer_radius * 2.0,
            'inner_diameter_mm': spacer_inner_radius * 2.0,
            'height_mm': item['height_mm'],
            'pin_radial_clearance_mm': spacer_inner_radius - PIN_SHAFT_RADIUS_MM,
            'required_count': item['required_count'],
            'included_count': item['included_count'],
            'use': item['use'],
        })
    return triangles, {
        'layout': layout,
        'pin_count': len(layout),
        'spacer_layout': spacer_layout,
        'spacer_count': len(spacer_layout),
        'spacer_quantity_note': 'counts cover the tier-stack gaps in the documented assembly ordering, with one or more spares of each size',
    }


def absolute_mechanism_point(point):
    return (
        ORIGIN_O_ON_PLATE[0] + point[0],
        ORIGIN_O_ON_PLATE[1] + point[1],
    )


def place_link_between(mesh, start, end, z_bottom):
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    angle_deg = math.degrees(math.atan2(dy, dx))
    return rotate_translate_triangles(mesh, angle_deg, (start[0], start[1], z_bottom))


def build_assembly_preview():
    """Combine base, crank wheel, and ten z-tiered bars in one inspection STL.

    This file is deliberately not a print plate: moving bodies are suspended in
    their horizontal assembly planes.  Fasteners are omitted for visual clarity;
    the printable pin plate contains those parts.
    """
    gait = gait_metrics(GAIT_SAMPLES)
    pose = jansen_pose(ASSEMBLY_PREVIEW_THETA_DEG)
    base_triangles, base_metadata = build_baseplate(gait)
    bodies = mechanism_bodies(pose)
    meshes = {}
    for length in sorted(set(JANSEN[item['letter']] for item in BAR_DEFINITIONS), reverse=True):
        meshes[length], _metadata = build_link_mesh(length)

    triangles = list(base_triangles)
    layout = []
    for definition in sorted(BAR_DEFINITIONS, key=lambda item: item['tier']):
        name = definition['name']
        body = bodies[name]
        tier = TIER_ORDER[name]
        start = absolute_mechanism_point(body['start'])
        end = absolute_mechanism_point(body['end'])
        z_bottom = tier_bottom_z(tier)
        triangles.extend(place_link_between(meshes[body['length_mm']], start, end, z_bottom))
        layout.append({
            'part': name,
            'letter': definition['letter'],
            'tier': tier,
            'z_bottom_mm': z_bottom,
            'z_top_mm': z_bottom + LINK_THICKNESS_MM,
            'start_joint': definition['start'],
            'end_joint': definition['end'],
            'start_xy_mm': start,
            'end_xy_mm': end,
            'center_distance_mm': distance_2d(start, end),
        })

    crank_mesh, crank_metadata = build_crank_wheel_mesh()
    crank_center = absolute_mechanism_point(pose['O'])
    crank_z_bottom = tier_bottom_z(TIER_ORDER['crank_wheel_m'])
    triangles.extend(rotate_translate_triangles(
        crank_mesh, ASSEMBLY_PREVIEW_THETA_DEG, (crank_center[0], crank_center[1], crank_z_bottom)))
    layout.insert(0, {
        'part': 'crank_wheel_m',
        'letter': 'm',
        'tier': TIER_ORDER['crank_wheel_m'],
        'z_bottom_mm': crank_z_bottom,
        'z_top_mm': crank_z_bottom + LINK_THICKNESS_MM,
        'center_xy_mm': crank_center,
        'crank_pin_xy_mm': absolute_mechanism_point(pose['Z']),
        'center_distance_mm': JANSEN['m'],
    })

    return triangles, {
        'preview_theta_deg': ASSEMBLY_PREVIEW_THETA_DEG,
        'printability_note': 'inspection-only assembly preview; do not print as one piece; print the flat print plates instead',
        'fasteners_note': 'snap pins and spacer collars omitted from this preview for visual clarity',
        'baseplate': base_metadata,
        'crank_wheel': crank_metadata,
        'body_layout': layout,
    }


def bounds_of(triangles):
    xs = []
    ys = []
    zs = []
    for triangle in triangles:
        for vertex in triangle:
            xs.append(vertex[0])
            ys.append(vertex[1])
            zs.append(vertex[2])
    return {
        'x_mm': [min(xs), max(xs)],
        'y_mm': [min(ys), max(ys)],
        'z_mm': [min(zs), max(zs)],
    }


def assert_manifold(triangles, label):
    undirected = {}
    directed = {}
    for triangle in triangles:
        for index in range(3):
            a = triangle[index]
            b = triangle[(index + 1) % 3]
            undirected_key = (a, b) if a <= b else (b, a)
            undirected[undirected_key] = undirected.get(undirected_key, 0) + 1
            directed[(a, b)] = directed.get((a, b), 0) + 1
    bad = [edge for edge, count in undirected.items() if count != 2]
    if bad:
        raise AssertionError(label + ' has %d non-manifold undirected edges' % len(bad))
    for edge in directed:
        if directed.get((edge[1], edge[0]), 0) != 1:
            raise AssertionError(label + ' has an oriented boundary edge')


def validate_bed_fit(bounds, label):
    x_width = bounds['x_mm'][1] - bounds['x_mm'][0]
    y_width = bounds['y_mm'][1] - bounds['y_mm'][0]
    if x_width > 180.0 + 1.0e-9 or y_width > 180.0 + 1.0e-9:
        raise AssertionError(label + ' exceeds the 180 x 180 mm print-bed envelope')
    if bounds['z_mm'][0] < -1.0e-9:
        raise AssertionError(label + ' extends below z=0')


def generate():
    exact_audit = kinematics_audit(SOLVER_POSES)
    if not exact_audit['max_link_length_error_mm'] < 1.0e-12:
        raise AssertionError('Jansen link-length residual exceeds 1e-12 mm')
    if not exact_audit['max_loop_closure_error_mm'] < 1.0e-12:
        raise AssertionError('Jansen loop-closure residual exceeds 1e-12 mm')
    tier_audit = collision_audit(SOLVER_POSES)
    if tier_audit['collision_violations'] != 0:
        raise AssertionError('z-tier collision audit found violations')
    if tier_audit['minimum_clearance_lower_bound_mm'] < MINIMUM_REQUIRED_CLEARANCE_MM:
        raise AssertionError('FDM clearance lower bound is below 0.30 mm')
    envelope_audit = motion_envelope_audit(SOLVER_POSES)
    if envelope_audit['minimum_edge_margin_mm'] <= 6.5:
        raise AssertionError('moving-body envelope is too close to the tabletop stand edge')
    gait = gait_metrics(GAIT_SAMPLES)

    base_triangles, base_metadata = build_baseplate(gait)
    link_triangles, link_metadata = build_links_print_plate()
    crank_triangles, crank_metadata = build_crank_wheel_printable()
    pin_triangles, pin_metadata = build_pins_print_plate()
    assembly_triangles, assembly_metadata = build_assembly_preview()

    outputs = [
        ('strandbeest_tabletop_stand.stl', base_triangles, 'StrandbeestLab tabletop display stand with recessed stance datum', base_metadata),
        ('strandbeest_links_print_plate.stl', link_triangles, 'StrandbeestLab ten-bar zero-support print plate', link_metadata),
        ('strandbeest_crank_wheel.stl', crank_triangles, 'StrandbeestLab crank wheel with exact O-Z offset', crank_metadata),
        ('strandbeest_snap_pins_print_plate.stl', pin_triangles, 'StrandbeestLab slotted snap-pivot pin and spacer print plate', pin_metadata),
        ('strandbeest_z_tier_assembly_preview.stl', assembly_triangles, 'StrandbeestLab z-tier assembly inspection preview; do not print as one piece', assembly_metadata),
    ]
    stl_metadata = {}
    for filename, triangles, header, metadata in outputs:
        assert_manifold(triangles, filename)
        volume = mesh_volume(triangles)
        if volume <= 0.0:
            raise AssertionError(filename + ' has non-positive signed volume')
        bounds = bounds_of(triangles)
        validate_bed_fit(bounds, filename)
        count = write_binary_stl(ROOT / filename, triangles, header)
        stl_metadata[filename] = {
            'triangles': count,
            'bytes': 84 + count * 50,
            'signed_volume_mm3': volume,
            'bounds_mm': bounds,
            'bed_footprint_mm': [
                bounds['x_mm'][1] - bounds['x_mm'][0],
                bounds['y_mm'][1] - bounds['y_mm'][0],
            ],
            'role': metadata.get('printability_note', 'printable flat print plate'),
        }

    dimensions = {
        'schema': 'strandbeest-linkage-lab.dimensions.v1',
        'units': 'mm',
        'jansen': {
            'holy_numbers_dimensionless': dict(JANSEN_HOLY_NUMBERS),
            'scale_mm_per_jansen_unit': SCALE_MM_PER_JANSEN_UNIT,
            'scaled_lengths_mm': dict(JANSEN),
            'fixed_pivot_OY_distance_mm': FIXED_PIVOT_DISTANCE_MM,
            'fixed_pivot_formula': 'OY = sqrt(a^2 + l^2)',
            'topology': {
                'm': 'O-Z crank-wheel offset', 'j': 'Z-X', 'b': 'Y-X', 'k': 'Z-W',
                'c': 'Y-W', 'd': 'Y-V', 'e': 'X-V', 'f': 'V-U', 'g': 'W-U',
                'h': 'U-T foot toe', 'i': 'W-T', 'a_and_l': 'fixed frame offsets of Y relative to O',
            },
            'branch_choices': {
                'X': 'upper intersection of circles Z(j) and Y(b)',
                'W': 'lower intersection of circles Z(k) and Y(c)',
                'V': 'left intersection of circles Y(d) and X(e)',
                'U': 'left intersection of circles V(f) and W(g)',
                'T': 'lower intersection of circles U(h) and W(i)',
            },
            'kinematics_audit': exact_audit,
            'gait_metrics': gait,
        },
        'z_tier_collision_audit': tier_audit,
        'motion_envelope_audit': envelope_audit,
        'pin_fit': {
            'pin_shaft_radius_mm': PIN_SHAFT_RADIUS_MM,
            'pin_nominal_diameter_mm': PIN_NOMINAL_DIAMETER_MM,
            'specified_radial_clearance_mm': PIN_RADIAL_CLEARANCE_MM,
            'specified_diametral_clearance_mm': PIN_DIAMETRAL_CLEARANCE_MM,
            'minimum_required_clearance_mm': MINIMUM_REQUIRED_CLEARANCE_MM,
            'ideal_bore_diameter_mm': IDEAL_BORE_DIAMETER_MM,
            'ideal_bore_radius_mm': IDEAL_BORE_RADIUS_MM,
            'bore_segments': BORE_SEGMENTS,
            'inscribed_bore_compensation_factor': INSCRIBED_BORE_COMPENSATION,
            'bore_polygon_circumradius_mm': BORE_POLYGON_RADIUS_MM,
            'bore_polygon_apothem_mm': BORE_POLYGON_RADIUS_MM * math.cos(math.pi / BORE_SEGMENTS),
            'snap_ridge_max_diameter_mm': SNAP_RIDGE_RADIUS_MM * 2.0,
            'snap_note': 'the compliant ridge is intentionally larger than the bore only during insertion; the running shaft/bore radial clearance is 0.32 mm',
            'spacer_inner_diameter_mm': 2.0 * (PIN_SHAFT_RADIUS_MM + 0.35),
            'spacer_radial_clearance_mm': 0.35,
        },
        'link_geometry': {
            'thickness_mm': LINK_THICKNESS_MM,
            'boss_radius_mm': LINK_BOSS_RADIUS_MM,
            'cap_segments_per_end': LINK_CAP_SEGMENTS,
            'radial_edge_wall_at_ideal_bore_mm': LINK_BOSS_RADIUS_MM - IDEAL_BORE_RADIUS_MM,
            'zero_support_orientation': 'all binary bars lie flat with their broad faces on the print bed',
        },
        'crank_wheel': crank_metadata,
        'baseplate': base_metadata,
        'link_layout': link_metadata['layout'],
        'pin_layout': pin_metadata['layout'],
        'spacer_layout': pin_metadata['spacer_layout'],
        'assembly_preview': assembly_metadata,
        'stl_files': stl_metadata,
        'print_settings': {
            'material': 'PETG suggested for slotted snap-fit pins; PLA is a reasonable starting point for rigid links, crank wheel, and stand',
            'layer_height_mm': 0.2,
            'first_layer_height_mm': 0.24,
            'nozzle_diameter_mm': 0.4,
            'perimeters': 4,
            'top_solid_layers': 5,
            'bottom_solid_layers': 4,
            'infill_percent': 40,
            'brim_mm': 3,
            'orientation': 'stand, links, and crank wheel flat; pins and spacer collars upright on their flange or end faces',
            'supports': 'none',
        },
        'documentation_posture': 'CAD-render-only educational kit; no physical print, measurement, photograph, contest registration, or submission is claimed',
    }
    text = json.dumps(dimensions, indent=2, sort_keys=True) + '\n'
    (ROOT / 'dimensions.json').write_text(text, encoding='ascii')
    print('Generated StrandbeestLab CAD artifacts:')
    for filename in sorted(stl_metadata):
        print('  %s: %d triangles, %d bytes, volume %.3f mm^3' % (
            filename,
            stl_metadata[filename]['triangles'],
            stl_metadata[filename]['bytes'],
            stl_metadata[filename]['signed_volume_mm3']))
    print('  dimensions.json')
    print('  max link closure residual: %.17g mm over %d poses' % (
        exact_audit['max_link_length_error_mm'], exact_audit['sample_count']))
    print('  max loop closure residual: %.17g mm over %d poses' % (
        exact_audit['max_loop_closure_error_mm'], exact_audit['sample_count']))
    print('  collision violations: %d over %d pair-samples' % (
        tier_audit['collision_violations'], tier_audit['pair_sample_count']))


if __name__ == '__main__':
    generate()
