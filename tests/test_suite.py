"""Deterministic verification suite for StrandbeestLab.

Everything uses the Python standard library.  The suite independently checks
Theo Jansen linkage closure, gait metrics, z-tier collision clearance, binary
STL topology, offline-browser hygiene, OpenSCAD reference metadata, and the
honesty of the documentation.  It performs no network access and never submits
or deploys anything.
"""

from __future__ import print_function

import hashlib
import html.parser
import itertools
import json
import math
import re
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / 'cad'
TAU = math.pi * 2.0

# Independent copies of the published dimensionless proportions.  Duplicating
# them here is deliberate: tests catch accidental drift instead of blindly
# approving constants imported from the generator.
HOLY = {
    'a': 38.0, 'b': 41.5, 'c': 39.3, 'd': 40.1, 'e': 55.8,
    'f': 39.4, 'g': 36.7, 'h': 65.7, 'i': 49.0, 'j': 50.0,
    'k': 61.9, 'l': 7.8, 'm': 15.0,
}
SCALE = 1.0
L = dict((key, value * SCALE) for key, value in HOLY.items())
FIXED_OY = math.hypot(L['a'], L['l'])
SOLVER_POSES = 360
GAIT_SAMPLES = 3600
LINK_THICKNESS = 2.4
TIER_PITCH = 2.8
BASE_THICKNESS = 4.0
BASE_TO_TIER0_GAP = 0.60
BOSS_RADIUS = 5.8
WHEEL_RADIUS = 22.5
MIN_CLEARANCE = 0.30
PIN_SHAFT_RADIUS = 2.5
IDEAL_BORE_RADIUS = 2.82

EXPECTED_TIERS = {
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

STL_NAMES = (
    'strandbeest_tabletop_stand.stl',
    'strandbeest_links_print_plate.stl',
    'strandbeest_crank_wheel.stl',
    'strandbeest_snap_pins_print_plate.stl',
    'strandbeest_z_tier_assembly_preview.stl',
)

BAR_LENGTHS = {
    'link_j_zx': L['j'],
    'link_b_yx': L['b'],
    'link_e_xv': L['e'],
    'link_d_yv': L['d'],
    'link_k_zw': L['k'],
    'link_c_yw': L['c'],
    'link_f_vu': L['f'],
    'link_g_wu': L['g'],
    'link_i_wt': L['i'],
    'link_h_ut': L['h'],
}


def generate_artifacts():
    command = [sys.executable, str(CAD / 'generate_strandbeest.py')]
    result = subprocess.run(
        command,
        cwd=str(ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        universal_newlines=True,
    )
    if result.returncode != 0:
        raise RuntimeError(
            'CAD generator failed\nSTDOUT:\n%s\nSTDERR:\n%s' % (result.stdout, result.stderr))
    return result


GENERATION_RESULT = generate_artifacts()
DIMENSIONS = json.loads((CAD / 'dimensions.json').read_text(encoding='ascii'))


# ---------------------------------------------------------------------------
# Independent kinematics helpers
# ---------------------------------------------------------------------------


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def circle_intersections(p, r, q, s):
    dx = q[0] - p[0]
    dy = q[1] - p[1]
    d = math.hypot(dx, dy)
    if d <= 1e-12:
        raise AssertionError('concentric circle constraint')
    along = (r * r - s * s + d * d) / (2.0 * d)
    height_sq = r * r - along * along
    if height_sq < -1e-9:
        raise AssertionError('circle constraint has no real intersection')
    height = math.sqrt(max(0.0, height_sq))
    xm = p[0] + along * dx / d
    ym = p[1] + along * dy / d
    ox = -dy / d * height
    oy = dx / d * height
    return [(xm + ox, ym + oy), (xm - ox, ym - oy)]


def circle_margin(p, r, q, s):
    d = distance(p, q)
    return min(r + s - d, d - abs(r - s))


def independent_pose(theta_deg):
    theta = math.radians(theta_deg)
    O = (0.0, 0.0)
    Y = (-L['a'], -L['l'])
    Z = (L['m'] * math.cos(theta), L['m'] * math.sin(theta))
    X = max(circle_intersections(Z, L['j'], Y, L['b']), key=lambda p: p[1])
    W = min(circle_intersections(Z, L['k'], Y, L['c']), key=lambda p: p[1])
    V = min(circle_intersections(Y, L['d'], X, L['e']), key=lambda p: p[0])
    U = min(circle_intersections(V, L['f'], W, L['g']), key=lambda p: p[0])
    T = min(circle_intersections(U, L['h'], W, L['i']), key=lambda p: p[1])
    pose = {'O': O, 'Y': Y, 'Z': Z, 'X': X, 'W': W, 'V': V, 'U': U, 'T': T}
    checks = [
        ('m', distance(O, Z), L['m']),
        ('j', distance(Z, X), L['j']),
        ('b', distance(Y, X), L['b']),
        ('k', distance(Z, W), L['k']),
        ('c', distance(Y, W), L['c']),
        ('d', distance(Y, V), L['d']),
        ('e', distance(X, V), L['e']),
        ('f', distance(V, U), L['f']),
        ('g', distance(W, U), L['g']),
        ('h', distance(U, T), L['h']),
        ('i', distance(W, T), L['i']),
    ]
    pose['length_errors'] = dict((name, measured - nominal) for name, measured, nominal in checks)
    pose['max_link_error'] = max(abs(value) for value in pose['length_errors'].values())
    pose['circle_margin'] = min(
        circle_margin(Z, L['j'], Y, L['b']),
        circle_margin(Z, L['k'], Y, L['c']),
        circle_margin(Y, L['d'], X, L['e']),
        circle_margin(V, L['f'], W, L['g']),
        circle_margin(U, L['h'], W, L['i']),
    )
    return pose


def edge(a, b):
    return (b[0] - a[0], b[1] - a[1])


def add_vec(a, b):
    return (a[0] + b[0], a[1] + b[1])


def loop_closure(points):
    total = (0.0, 0.0)
    for index, point in enumerate(points):
        total = add_vec(total, edge(point, points[(index + 1) % len(points)]))
    return math.hypot(total[0], total[1])


def independent_loop_closures(pose):
    return {
        'input_four_bar_OZXY': loop_closure([pose['O'], pose['Z'], pose['X'], pose['Y']]),
        'lower_four_bar_OZWY': loop_closure([pose['O'], pose['Z'], pose['W'], pose['Y']]),
        'hip_triad_YXV': loop_closure([pose['Y'], pose['X'], pose['V']]),
        'foot_triad_WUT': loop_closure([pose['W'], pose['U'], pose['T']]),
    }


def longest_stance_arc(mask):
    false_positions = [index for index, value in enumerate(mask) if not value]
    if not false_positions:
        return list(range(len(mask)))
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


def independent_gait_metrics(samples=GAIT_SAMPLES):
    points = [independent_pose(360.0 * index / samples)['T'] for index in range(samples)]
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    min_y = min(ys)
    max_y = max(ys)
    lift = max_y - min_y
    threshold = min_y + 0.15 * lift
    mask = [y <= threshold for y in ys]
    stance = longest_stance_arc(mask)
    start_index = stance[0]
    end_index = stance[-1]
    angular_step = TAU / samples
    velocities = [
        (xs[(index + 1) % samples] - xs[(index - 1) % samples]) / (2.0 * angular_step)
        for index in stance
    ]
    trim = len(velocities) // 4
    central = velocities[trim:len(velocities) - trim]
    mean = sum(central) / len(central)
    variance = sum((value - mean) * (value - mean) for value in central) / len(central)
    stdev = math.sqrt(variance)
    max_dev = max(abs(value - mean) for value in central)
    return {
        'min_x': min(xs),
        'max_x': max(xs),
        'min_y': min_y,
        'max_y': max_y,
        'lift': lift,
        'threshold': threshold,
        'stance_count': len(stance),
        'fraction': len(stance) / float(samples),
        'crank_angle_deg': 360.0 * len(stance) / samples,
        'horizontal_travel': abs(xs[end_index] - xs[start_index]),
        'mean_velocity': mean,
        'stdev': stdev,
        'cv': stdev / abs(mean),
        'max_deviation_percent': 100.0 * max_dev / abs(mean),
        'single_direction': all(value > 0.0 for value in central),
    }


def point_segment_distance(point, start, end):
    vx = end[0] - start[0]
    vy = end[1] - start[1]
    wx = point[0] - start[0]
    wy = point[1] - start[1]
    denominator = vx * vx + vy * vy
    if denominator == 0.0:
        return math.hypot(wx, wy)
    parameter = max(0.0, min(1.0, (wx * vx + wy * vy) / denominator))
    closest = (start[0] + parameter * vx, start[1] + parameter * vy)
    return distance(point, closest)


def orient(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def proper_segment_intersection(a, b, c, d):
    return orient(a, b, c) * orient(a, b, d) < 0.0 and orient(c, d, a) * orient(c, d, b) < 0.0


def segment_distance(a, b, c, d):
    if proper_segment_intersection(a, b, c, d):
        return 0.0
    return min(
        point_segment_distance(a, c, d),
        point_segment_distance(b, c, d),
        point_segment_distance(c, a, b),
        point_segment_distance(d, a, b),
    )


def independent_bodies(pose):
    return {
        'crank_wheel_m': (pose['O'], pose['Z'], frozenset(('O', 'Z')), WHEEL_RADIUS),
        'link_j_zx': (pose['Z'], pose['X'], frozenset(('Z', 'X')), BOSS_RADIUS),
        'link_b_yx': (pose['Y'], pose['X'], frozenset(('Y', 'X')), BOSS_RADIUS),
        'link_e_xv': (pose['X'], pose['V'], frozenset(('X', 'V')), BOSS_RADIUS),
        'link_d_yv': (pose['Y'], pose['V'], frozenset(('Y', 'V')), BOSS_RADIUS),
        'link_k_zw': (pose['Z'], pose['W'], frozenset(('Z', 'W')), BOSS_RADIUS),
        'link_c_yw': (pose['Y'], pose['W'], frozenset(('Y', 'W')), BOSS_RADIUS),
        'link_f_vu': (pose['V'], pose['U'], frozenset(('V', 'U')), BOSS_RADIUS),
        'link_g_wu': (pose['W'], pose['U'], frozenset(('W', 'U')), BOSS_RADIUS),
        'link_i_wt': (pose['W'], pose['T'], frozenset(('W', 'T')), BOSS_RADIUS),
        'link_h_ut': (pose['U'], pose['T'], frozenset(('U', 'T')), BOSS_RADIUS),
    }


# ---------------------------------------------------------------------------
# Binary STL parsing helpers
# ---------------------------------------------------------------------------


def read_binary_stl(path):
    data = path.read_bytes()
    if len(data) < 84 or (len(data) - 84) % 50 != 0:
        raise AssertionError(path.name + ' has invalid binary STL byte length')
    declared = struct.unpack('<I', data[80:84])[0]
    actual = (len(data) - 84) // 50
    if declared != actual:
        raise AssertionError(path.name + ' triangle count does not match byte length')
    triangles = []
    offset = 84
    for _ in range(declared):
        normal = struct.unpack_from('<3f', data, offset)
        offset += 12
        vertices = []
        for _vertex in range(3):
            vertices.append(struct.unpack_from('<3f', data, offset))
            offset += 12
        attribute = struct.unpack_from('<H', data, offset)[0]
        offset += 2
        triangles.append({'normal': normal, 'vertices': vertices, 'attribute': attribute})
    if offset != len(data):
        raise AssertionError(path.name + ' has trailing bytes')
    return {'path': path, 'data': data, 'count': declared, 'triangles': triangles}


def sub3(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross3(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm3(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def triangle_signed_volume(vertices):
    a, b, c = vertices
    return (
        a[0] * (b[1] * c[2] - b[2] * c[1])
        - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0])
    ) / 6.0


def stl_volume(stl):
    return sum(triangle_signed_volume(item['vertices']) for item in stl['triangles'])


def stl_bounds(stl):
    xs = []
    ys = []
    zs = []
    for item in stl['triangles']:
        for vertex in item['vertices']:
            xs.append(vertex[0])
            ys.append(vertex[1])
            zs.append(vertex[2])
    return (min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs))


def manifold_report(stl):
    undirected = {}
    directed = {}
    for item in stl['triangles']:
        vertices = item['vertices']
        for index in range(3):
            a = vertices[index]
            b = vertices[(index + 1) % 3]
            key = (a, b) if a <= b else (b, a)
            undirected[key] = undirected.get(key, 0) + 1
            directed[(a, b)] = directed.get((a, b), 0) + 1
    bad_undirected = [edge_key for edge_key, count in undirected.items() if count != 2]
    bad_oriented = [edge_key for edge_key in directed if directed.get((edge_key[1], edge_key[0]), 0) != 1]
    return bad_undirected, bad_oriented


class ExactKinematicsTests(unittest.TestCase):
    def test_holy_numbers_uniform_scale_and_topology_are_exact(self):
        meta = DIMENSIONS['jansen']
        self.assertEqual(meta['holy_numbers_dimensionless'], HOLY)
        self.assertEqual(meta['scale_mm_per_jansen_unit'], SCALE)
        self.assertEqual(meta['scaled_lengths_mm'], L)
        self.assertAlmostEqual(meta['fixed_pivot_OY_distance_mm'], FIXED_OY, places=12)
        self.assertEqual(meta['fixed_pivot_formula'], 'OY = sqrt(a^2 + l^2)')
        topology = meta['topology']
        self.assertEqual(topology['m'], 'O-Z crank-wheel offset')
        self.assertEqual(topology['h'], 'U-T foot toe')
        self.assertIn('fixed frame offsets', topology['a_and_l'])
        self.assertEqual(len(set(HOLY.values())), 13)

    def test_link_length_closure_residuals_under_1e_minus_10_across_360_poses(self):
        maximum = 0.0
        worst = None
        for theta in range(SOLVER_POSES):
            pose = independent_pose(theta)
            if pose['max_link_error'] > maximum:
                maximum = pose['max_link_error']
                worst = theta
        self.assertLess(maximum, 1.0e-10, 'required closure bound failed at theta %s' % worst)
        self.assertLess(maximum, 1.0e-12, 'strict deterministic target failed at theta %s' % worst)
        self.assertLess(DIMENSIONS['jansen']['kinematics_audit']['max_link_length_error_mm'], 1.0e-12)

    def test_four_bar_and_triad_vector_loop_closures_under_1e_minus_10(self):
        maxima = {
            'input_four_bar_OZXY': 0.0,
            'lower_four_bar_OZWY': 0.0,
            'hip_triad_YXV': 0.0,
            'foot_triad_WUT': 0.0,
        }
        for theta in range(SOLVER_POSES):
            loops = independent_loop_closures(independent_pose(theta))
            for name, value in loops.items():
                maxima[name] = max(maxima[name], value)
        for name, value in maxima.items():
            with self.subTest(loop=name):
                self.assertLess(value, 1.0e-10)
                self.assertLess(value, 1.0e-12)
        self.assertLess(max(maxima.values()), 1.0e-12)
        metadata_maxima = DIMENSIONS['jansen']['kinematics_audit']['loop_closure_maxima_mm']
        for name in maxima:
            self.assertLess(metadata_maxima[name + '_mm'], 1.0e-12)

    def test_jansen_branch_choices_and_circle_margins_are_stable(self):
        min_circle_margin = float('inf')
        for theta in range(SOLVER_POSES):
            pose = independent_pose(theta)
            min_circle_margin = min(min_circle_margin, pose['circle_margin'])
            self.assertGreater(pose['X'][1], 28.0, 'X lost the upper assembly branch')
            self.assertLess(pose['W'][1], -28.0, 'W lost the lower assembly branch')
            self.assertLess(pose['V'][0], -72.0, 'V lost the left assembly branch')
            self.assertLess(pose['T'][1], -69.0, 'T lost the lower foot branch')
        self.assertGreater(min_circle_margin, 1.19)
        self.assertAlmostEqual(
            DIMENSIONS['jansen']['kinematics_audit']['min_circle_assembly_margin_mm'],
            min_circle_margin,
            delta=1e-9,
        )

    def test_gait_metrics_are_deterministic_exact_and_honestly_bounded(self):
        gait = independent_gait_metrics()
        meta = DIMENSIONS['jansen']['gait_metrics']
        self.assertEqual(meta['sample_count'], GAIT_SAMPLES)
        self.assertEqual(meta['stance_sample_count'], gait['stance_count'])
        self.assertAlmostEqual(meta['vertical_lift_mm'], gait['lift'], delta=1e-12)
        self.assertAlmostEqual(meta['stance_fraction_of_crank_cycle'], gait['fraction'], delta=1e-15)
        self.assertAlmostEqual(meta['stance_horizontal_travel_mm'], gait['horizontal_travel'], delta=1e-12)
        self.assertAlmostEqual(meta['central_stance_speed_coefficient_of_variation'], gait['cv'], delta=1e-12)
        self.assertGreater(gait['fraction'], 0.61)
        self.assertLess(gait['fraction'], 0.62)
        self.assertAlmostEqual(gait['lift'], 22.45716122991095, delta=1e-9)
        self.assertAlmostEqual(gait['horizontal_travel'], 67.7894284032039, delta=1e-6)
        self.assertLess(gait['cv'], 0.08, 'central stance speed should be approximately constant, not exact')
        self.assertGreater(gait['max_deviation_percent'], 10.0, 'test should not pretend velocity is perfectly constant')
        self.assertTrue(gait['single_direction'])

    def test_dimensions_kinematics_audit_covers_exactly_one_degree_poses(self):
        audit = DIMENSIONS['jansen']['kinematics_audit']
        self.assertEqual(audit['sample_count'], SOLVER_POSES)
        self.assertEqual(audit['theta_values_deg'], 'exactly 0 through 359 in one-degree steps')
        self.assertEqual(len(audit['loop_closure_maxima_mm']), 4)
        self.assertEqual(audit['fixed_pivot_formula'], 'sqrt(a^2 + l^2)')
        self.assertAlmostEqual(audit['fixed_pivot_OY_distance_mm'], FIXED_OY, places=12)


class ZTierCollisionTests(unittest.TestCase):
    def test_exactly_eleven_unique_moving_body_tiers(self):
        audit = DIMENSIONS['z_tier_collision_audit']
        self.assertEqual(audit['tier_order'], EXPECTED_TIERS)
        self.assertEqual(len(EXPECTED_TIERS), 11)
        self.assertEqual(sorted(EXPECTED_TIERS.values()), list(range(11)))
        self.assertEqual(len(set(EXPECTED_TIERS.values())), 11)

    def test_every_jointed_pair_has_distinct_tiers(self):
        adjacency = [
            ('crank_wheel_m', 'link_j_zx'), ('crank_wheel_m', 'link_k_zw'),
            ('link_j_zx', 'link_b_yx'), ('link_j_zx', 'link_e_xv'),
            ('link_b_yx', 'link_e_xv'), ('link_d_yv', 'link_e_xv'),
            ('link_d_yv', 'link_f_vu'), ('link_e_xv', 'link_f_vu'),
            ('link_k_zw', 'link_c_yw'), ('link_k_zw', 'link_g_wu'), ('link_k_zw', 'link_i_wt'),
            ('link_c_yw', 'link_g_wu'), ('link_c_yw', 'link_i_wt'),
            ('link_f_vu', 'link_g_wu'), ('link_f_vu', 'link_h_ut'),
            ('link_g_wu', 'link_h_ut'), ('link_i_wt', 'link_h_ut'),
        ]
        for first, second in adjacency:
            with self.subTest(pair=(first, second)):
                self.assertNotEqual(EXPECTED_TIERS[first], EXPECTED_TIERS[second])

    def test_fdm_and_pin_clearances_are_at_least_0_30_mm(self):
        audit = DIMENSIONS['z_tier_collision_audit']
        pin = DIMENSIONS['pin_fit']
        self.assertGreaterEqual(TIER_PITCH - LINK_THICKNESS, MIN_CLEARANCE)
        self.assertGreaterEqual(audit['minimum_vertical_gap_mm'], MIN_CLEARANCE - 1e-12)
        self.assertGreaterEqual(audit['minimum_clearance_lower_bound_mm'], MIN_CLEARANCE - 1e-12)
        self.assertGreaterEqual(audit['base_to_lowest_link_air_gap_mm'], MIN_CLEARANCE)
        self.assertAlmostEqual(pin['bore_polygon_apothem_mm'], IDEAL_BORE_RADIUS, places=12)
        self.assertGreaterEqual(pin['bore_polygon_apothem_mm'] - PIN_SHAFT_RADIUS, MIN_CLEARANCE)
        self.assertEqual(pin['specified_radial_clearance_mm'], 0.32)
        self.assertEqual(pin['spacer_radial_clearance_mm'], 0.35)
        self.assertGreaterEqual(DIMENSIONS['link_geometry']['radial_edge_wall_at_ideal_bore_mm'], 2.4)

    def test_zero_collision_violations_in_independent_capsule_disk_sweep(self):
        violations = []
        pair_samples = 0
        unconnected_overlap_samples = 0
        connected_overlap_samples = 0
        minimum_lower_bound = float('inf')
        minimum_vertical_gap = float('inf')
        for theta in range(SOLVER_POSES):
            bodies = independent_bodies(independent_pose(theta))
            for first_name, second_name in itertools.combinations(sorted(bodies), 2):
                first = bodies[first_name]
                second = bodies[second_name]
                tier_difference = abs(EXPECTED_TIERS[first_name] - EXPECTED_TIERS[second_name])
                vertical_gap = tier_difference * TIER_PITCH - LINK_THICKNESS
                centerline_distance = segment_distance(first[0], first[1], second[0], second[1])
                horizontal_clearance = centerline_distance - first[3] - second[3]
                lower_bound = math.hypot(max(0.0, horizontal_clearance), vertical_gap)
                minimum_lower_bound = min(minimum_lower_bound, lower_bound)
                minimum_vertical_gap = min(minimum_vertical_gap, vertical_gap)
                pair_samples += 1
                if horizontal_clearance < 0.0:
                    if first[2] & second[2]:
                        connected_overlap_samples += 1
                    else:
                        unconnected_overlap_samples += 1
                if vertical_gap < MIN_CLEARANCE and horizontal_clearance < MIN_CLEARANCE:
                    violations.append((first_name, second_name, vertical_gap, horizontal_clearance))
        self.assertEqual(pair_samples, 55 * SOLVER_POSES)
        self.assertEqual(violations, [])
        self.assertGreater(unconnected_overlap_samples, 100, 'audit must exercise real unconnected crossings')
        self.assertGreater(connected_overlap_samples, 1000, 'audit must exercise intentional coaxial joints')
        self.assertGreaterEqual(minimum_lower_bound, MIN_CLEARANCE - 1e-12)
        self.assertAlmostEqual(minimum_vertical_gap, TIER_PITCH - LINK_THICKNESS, places=12)

    def test_generator_collision_metadata_is_conservative_and_nontrivial(self):
        audit = DIMENSIONS['z_tier_collision_audit']
        self.assertEqual(audit['collision_violations'], 0)
        self.assertEqual(audit['collision_violation_examples'], [])
        self.assertEqual(audit['pair_sample_count'], 55 * SOLVER_POSES)
        self.assertGreater(audit['unconnected_overlap_pair_samples'], 100)
        self.assertGreater(audit['connected_overlap_pair_samples'], 1000)
        self.assertIn('conservative capsule/disk', audit['model'])
        self.assertIn('intentional coaxial fasteners', audit['fastener_note'])
        self.assertAlmostEqual(audit['minimum_vertical_gap_mm'], TIER_PITCH - LINK_THICKNESS, places=12)
        self.assertAlmostEqual(audit['top_z_mm'], 35.0, places=12)

    def test_conservative_motion_envelope_stays_inside_tabletop_stand(self):
        min_x = -WHEEL_RADIUS
        max_x = WHEEL_RADIUS
        min_y = -WHEEL_RADIUS
        max_y = WHEEL_RADIUS
        for theta in range(SOLVER_POSES):
            bodies = independent_bodies(independent_pose(theta))
            for name, body in bodies.items():
                if name == 'crank_wheel_m':
                    continue
                start, end, _joints, radius = body
                min_x = min(min_x, min(start[0], end[0]) - radius)
                max_x = max(max_x, max(start[0], end[0]) + radius)
                min_y = min(min_y, min(start[1], end[1]) - radius)
                max_y = max(max_y, max(start[1], end[1]) + radius)
        origin_x, origin_y = 120.0, 108.0
        plate_min_x = origin_x + min_x
        plate_max_x = origin_x + max_x
        plate_min_y = origin_y + min_y
        plate_max_y = origin_y + max_y
        margins = {
            'left_mm': plate_min_x,
            'right_mm': 150.0 - plate_max_x,
            'bottom_mm': plate_min_y,
            'top_mm': 160.0 - plate_max_y,
        }
        self.assertGreater(min(margins.values()), 6.5)
        meta = DIMENSIONS['motion_envelope_audit']
        self.assertEqual(meta['sample_count'], SOLVER_POSES)
        self.assertEqual(meta['edge_margins_mm'], margins)
        self.assertAlmostEqual(meta['minimum_edge_margin_mm'], min(margins.values()), places=12)
        self.assertIn('exact crank disk', meta['model'])


class BinarySTLTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.stls = {}
        for name in STL_NAMES:
            path = CAD / name
            if not path.is_file():
                raise AssertionError('missing generated STL: ' + name)
            cls.stls[name] = read_binary_stl(path)

    def test_binary_stl_structure_byte_counts_and_metadata(self):
        for name in STL_NAMES:
            with self.subTest(name=name):
                stl = self.stls[name]
                meta = DIMENSIONS['stl_files'][name]
                self.assertEqual(len(stl['data']), meta['bytes'])
                self.assertEqual(stl['count'], meta['triangles'])
                self.assertEqual(len(stl['data']), 84 + 50 * stl['count'])
                self.assertFalse(stl['data'][:80].startswith(b'solid'), 'binary STL must not masquerade as ASCII')
                self.assertTrue(all(item['attribute'] == 0 for item in stl['triangles']))

    def test_watertight_oriented_manifold_edges(self):
        for name in STL_NAMES:
            with self.subTest(name=name):
                bad_undirected, bad_oriented = manifold_report(self.stls[name])
                self.assertEqual(len(bad_undirected), 0, 'non-manifold edge count must be zero')
                self.assertEqual(len(bad_oriented), 0, 'oriented edge pairing must be exact')

    def test_positive_volume_finite_vertices_and_correctly_oriented_normals(self):
        for name in STL_NAMES:
            with self.subTest(name=name):
                stl = self.stls[name]
                volume = stl_volume(stl)
                self.assertGreater(volume, 0.0)
                self.assertAlmostEqual(
                    volume,
                    DIMENSIONS['stl_files'][name]['signed_volume_mm3'],
                    delta=max(2.0, abs(volume) * 1e-5),
                )
                minimum_dot = 1.0
                for item in stl['triangles']:
                    a, b, c = item['vertices']
                    for vertex in item['vertices']:
                        self.assertTrue(all(math.isfinite(component) for component in vertex))
                    geometric = cross3(sub3(b, a), sub3(c, a))
                    length = norm3(geometric)
                    self.assertGreater(length, 1.0e-10, 'degenerate triangle found')
                    unit = tuple(component / length for component in geometric)
                    dot = sum(unit[index] * item['normal'][index] for index in range(3))
                    minimum_dot = min(minimum_dot, dot)
                    self.assertAlmostEqual(norm3(item['normal']), 1.0, delta=2e-6)
                self.assertGreater(minimum_dot, 0.999999, 'stored normals must agree with triangle orientation')

    def test_bed_fit_positive_z_and_expected_roles(self):
        for name in STL_NAMES:
            with self.subTest(name=name):
                x_bounds, y_bounds, z_bounds = stl_bounds(self.stls[name])
                x_width = x_bounds[1] - x_bounds[0]
                y_width = y_bounds[1] - y_bounds[0]
                self.assertLessEqual(x_width, 180.0)
                self.assertLessEqual(y_width, 180.0)
                self.assertGreaterEqual(z_bounds[0], 0.0)
                meta = DIMENSIONS['stl_files'][name]
                self.assertAlmostEqual(x_width, meta['bed_footprint_mm'][0], places=5)
                self.assertAlmostEqual(y_width, meta['bed_footprint_mm'][1], places=5)
        self.assertIn('do not print as one piece', DIMENSIONS['stl_files']['strandbeest_z_tier_assembly_preview.stl']['role'])
        self.assertIn('printable flat print plate', DIMENSIONS['stl_files']['strandbeest_links_print_plate.stl']['role'])

    def test_link_print_plate_contains_exactly_ten_scaled_jansen_bars(self):
        layout = DIMENSIONS['link_layout']
        self.assertEqual(len(layout), 10)
        self.assertEqual(set(item['part'] for item in layout), set(BAR_LENGTHS))
        for item in layout:
            with self.subTest(part=item['part']):
                self.assertEqual(item['nominal_center_distance_mm'], BAR_LENGTHS[item['part']])
                self.assertAlmostEqual(item['measured_center_distance_mm'], BAR_LENGTHS[item['part']], places=12)
                self.assertEqual(item['assembly_z_tier'], EXPECTED_TIERS[item['part']])
                self.assertAlmostEqual(item['thickness_mm'], LINK_THICKNESS, places=12)
        lengths = sorted(item['nominal_center_distance_mm'] for item in layout)
        self.assertEqual(lengths, sorted(BAR_LENGTHS.values()))

    def test_crank_wheel_has_exact_offset_and_positive_rim_stock(self):
        crank = DIMENSIONS['crank_wheel']
        self.assertAlmostEqual(crank['center_distance_OZ_mm'], L['m'], places=12)
        self.assertAlmostEqual(crank['outer_radius_mm'], WHEEL_RADIUS, places=12)
        self.assertAlmostEqual(crank['thickness_mm'], LINK_THICKNESS, places=12)
        self.assertGreater(crank['rim_stock_outside_crank_bore_mm'], 4.0)
        self.assertEqual(crank['assembly_z_tier'], 0)

    def test_pin_print_plate_contains_required_snap_pins_and_spacers(self):
        layout = DIMENSIONS['pin_layout']
        self.assertEqual(len(layout), 10)
        kinds = set(item['kind'] for item in layout)
        for required in ['fixed_o_axle', 'fixed_y_frame', 'crank_z_joint', 'moving_joint_x', 'moving_joint_w', 'moving_joint_v', 'moving_joint_u', 'foot_joint_t']:
            self.assertIn(required, kinds)
        for item in layout:
            self.assertEqual(item['slot_count'], 4)
            self.assertEqual(item['finger_width_deg'], 70.0)
            self.assertEqual(item['slot_width_deg'], 20.0)
            self.assertGreaterEqual(item['overall_height_mm'], 12.0)
            self.assertAlmostEqual(item['shank_diameter_mm'], 5.0, places=12)
        shaft_lengths = sorted(set(item['shaft_top_z_mm'] for item in layout))
        self.assertEqual(shaft_lengths, [10.0, 12.0, 15.0, 17.5, 25.0])

    def test_tier_spacing_collar_assortment_is_complete_and_dimensioned(self):
        spacers = DIMENSIONS['spacer_layout']
        self.assertEqual(len(spacers), 23)
        heights = sorted(round(item['height_mm'], 8) for item in spacers)
        expected = sorted(round(value, 8) for value in [0.4] * 10 + [3.2] * 5 + [6.0] * 2 + [8.8] * 2 + [6.2] * 2 + [0.6] * 2)
        self.assertEqual(heights, expected)
        required_totals = {}
        included_totals = {}
        for item in spacers:
            self.assertAlmostEqual(item['outer_diameter_mm'], 8.1, places=12)
            self.assertAlmostEqual(item['inner_diameter_mm'], 5.7, places=12)
            self.assertGreaterEqual(item['pin_radial_clearance_mm'], MIN_CLEARANCE)
            key = item['kind']
            required_totals[key] = item['required_count']
            included_totals[key] = included_totals.get(key, 0) + 1
        self.assertEqual(required_totals['tier_gap_shim'], 8)
        self.assertEqual(included_totals['tier_gap_shim'], 10)
        self.assertEqual(required_totals['two_empty_pitch_spacer'], 4)
        self.assertEqual(included_totals['two_empty_pitch_spacer'], 5)

    def test_generator_output_is_byte_deterministic(self):
        before = dict((name, hashlib.sha256((CAD / name).read_bytes()).hexdigest()) for name in STL_NAMES)
        before_dimensions = hashlib.sha256((CAD / 'dimensions.json').read_bytes()).hexdigest()
        result = generate_artifacts()
        self.assertEqual(result.returncode, 0)
        after = dict((name, hashlib.sha256((CAD / name).read_bytes()).hexdigest()) for name in STL_NAMES)
        after_dimensions = hashlib.sha256((CAD / 'dimensions.json').read_bytes()).hexdigest()
        self.assertEqual(before, after)
        self.assertEqual(before_dimensions, after_dimensions)


class OfflineStudioTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.html = (ROOT / 'index.html').read_text(encoding='utf-8')

    def test_required_canvas_controls_demo_hooks_and_proof_outputs_exist(self):
        required_ids = [
            'mechanismCanvas', 'gaitChartCanvas', 'thetaSlider', 'speedSlider', 'playButton',
            'resetButton', 'demoButton', 'cancelDemoButton', 'replayDemoButton', 'exportButton',
            'showPathToggle', 'showStanceToggle', 'showLinksToggle', 'showTierToggle',
            'tierTableBody', 'auditClosure', 'auditCollision', 'auditStance', 'auditVelocity',
        ]
        for element_id in required_ids:
            with self.subTest(element_id=element_id):
                self.assertIn('id="' + element_id + '"', self.html)
        self.assertIn('window.strandbeestLab', self.html)
        self.assertIn('exact foot locus', self.html)
        self.assertIn('horizontal velocity constancy', self.html)
        self.assertIn('Theo Jansen holy numbers', self.html)

    def test_zero_external_dependencies_and_restrictive_csp(self):
        forbidden_patterns = [
            r'<script[^>]+src\s*=',
            r'<link[^>]+href\s*=',
            r'<img[^>]+src\s*=',
            r'<iframe',
            r'fetch\s*\(',
            r'XMLHttpRequest',
            r'import\s*\(',
            r'https://',
            r'cdn\.',
            r'googleapis',
        ]
        for pattern in forbidden_patterns:
            with self.subTest(pattern=pattern):
                self.assertIsNone(re.search(pattern, self.html, re.IGNORECASE), pattern)
        self.assertIn("default-src 'none'", self.html)
        self.assertIn("connect-src 'none'", self.html)
        self.assertIn("font-src 'none'", self.html)
        self.assertIn("object-src 'none'", self.html)
        # The SVG namespace identifier is inert and is not fetched.
        self.assertEqual(self.html.count('http://www.w3.org/2000/svg'), 1)
        self.assertEqual(self.html.count('http://'), 1)

    def test_html_parser_finds_one_inline_script_two_canvases_and_no_external_assets(self):
        class Inventory(html.parser.HTMLParser):
            def __init__(self):
                html.parser.HTMLParser.__init__(self)
                self.scripts = []
                self.links = []
                self.images = []
                self.canvases = 0

            def handle_starttag(self, tag, attrs):
                attrs = dict(attrs)
                if tag == 'script':
                    self.scripts.append(attrs)
                elif tag == 'link':
                    self.links.append(attrs)
                elif tag == 'img':
                    self.images.append(attrs)
                elif tag == 'canvas':
                    self.canvases += 1

        parser = Inventory()
        parser.feed(self.html)
        self.assertEqual(len(parser.scripts), 1)
        self.assertNotIn('src', parser.scripts[0])
        self.assertEqual(parser.links, [])
        self.assertEqual(parser.images, [])
        self.assertEqual(parser.canvases, 2)

    def test_thirty_second_judge_demo_cancel_and_replay_are_implemented(self):
        for token in [
            'DEMO_DURATION_MS = 30000', 'DEMO_REVOLUTIONS = 2', 'function startDemo()',
            'function cancelDemo()', 'finishDemo()', '30 s judge demo running',
            'exactly two crank revolutions', 'Replay restarts the deterministic 30 s sequence',
        ]:
            with self.subTest(token=token):
                self.assertIn(token, self.html)
        self.assertIn('performance.now()', self.html)
        self.assertIn('requestAnimationFrame(animationFrame)', self.html)

    def test_svg_export_is_local_true_scale_and_contains_math_snapshot(self):
        for token in [
            'function buildSvg()', 'new Blob([svg]', 'anchor.download',
            'image/svg+xml;charset=utf-8', 'width="150mm"', 'Ideal pivot bore radius is 2.82 mm',
            'holy numbers a38 b41.5 c39.3', 'stance fraction', 'central-speed CV',
        ]:
            with self.subTest(token=token):
                self.assertIn(token, self.html)

    def test_headless_chrome_executes_studio_when_available(self):
        candidates = [
            Path('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome'),
            Path('/Applications/Chromium.app/Contents/MacOS/Chromium'),
        ]
        chrome = next((path for path in candidates if path.is_file()), None)
        if chrome is None:
            self.skipTest('Chrome or Chromium is not installed for the optional browser smoke test')
        command = [
            str(chrome), '--headless=new', '--disable-gpu', '--no-first-run',
            '--no-default-browser-check', '--disable-background-networking',
            '--dump-dom', (ROOT / 'index.html').resolve().as_uri(),
        ]
        result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stderr[-1000:])
        dom = result.stdout
        self.assertIn('0.615833', dom)
        self.assertIn('CV 7.49%', dom)
        self.assertIn('0 / 19800 pair-samples', dom)
        self.assertIn('Offline solver ready', dom)
        self.assertIn('z bottom', dom)

    def test_exported_svg_is_wellformed_local_xml_when_browser_available(self):
        candidates = [
            Path('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome'),
            Path('/Applications/Chromium.app/Contents/MacOS/Chromium'),
        ]
        chrome = next((path for path in candidates if path.is_file()), None)
        if chrome is None:
            self.skipTest('Chrome or Chromium is not installed for the optional SVG browser smoke test')
        injection = (
            '<script>(function(){var pre=document.createElement("pre");'
            'pre.id="svgexport";pre.textContent=window.strandbeestLab.buildSvg();'
            'document.body.appendChild(pre);})();</script>\n</body>'
        )
        harness = self.html.replace('</body>', injection)
        with tempfile.TemporaryDirectory() as temporary:
            harness_path = Path(temporary) / 'svg_harness.html'
            harness_path.write_text(harness, encoding='utf-8')
            command = [
                str(chrome), '--headless=new', '--disable-gpu', '--no-first-run',
                '--no-default-browser-check', '--disable-background-networking',
                '--dump-dom', harness_path.resolve().as_uri(),
            ]
            result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stderr[-1000:])
        match = re.search(r'<pre id="svgexport">(.*?)</pre>', result.stdout, re.DOTALL)
        self.assertIsNotNone(match)
        svg_text = html.unescape(match.group(1))
        root = ET.fromstring(svg_text)
        self.assertTrue(root.tag.endswith('svg'))
        self.assertEqual(root.attrib['width'], '150mm')
        self.assertEqual(root.attrib['height'], '176mm')
        self.assertEqual(root.attrib['viewBox'], '-2 -2 154 176')
        elements = list(root.iter())
        local_tags = [item.tag.rsplit('}', 1)[-1] for item in elements]
        line_count = local_tags.count('line')
        polyline_count = local_tags.count('polyline')
        circle_count = local_tags.count('circle')
        self.assertEqual(polyline_count, 1)
        self.assertEqual(line_count, 11, 'ten linkage centerlines plus the stance datum')
        self.assertGreaterEqual(circle_count, 10)
        self.assertIn('central-speed CV', svg_text)
        self.assertIn('generated locally', svg_text)


class OpenSCADReferenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scad = (CAD / 'strandbeest_reference.scad').read_text(encoding='utf-8')

    def test_reference_file_has_exact_math_tiers_and_part_selectors(self):
        for token in [
            'a = 38.0', 'b = 41.5', 'c = 39.3', 'd = 40.1', 'e = 55.8',
            'f = 39.4', 'g = 36.7', 'h = 65.7', 'i_len = 49.0', 'j = 50.0',
            'k = 61.9', 'l = 7.8', 'm = 15.0',
            'tier_pitch = 2.8', 'link_thickness = 2.4', 'pin_radial_clearance = 0.32',
            'function circle_intersection', 'function xpos(theta)', 'function tpos(theta)',
            'module binary_link', 'module crank_wheel', 'module tabletop_stand',
            'module assembly_pose', 'module pins_print_plate', 'part = "assembly"',
        ]:
            with self.subTest(token=token):
                self.assertIn(token, self.scad)

    def test_reference_branch_signs_and_scaled_offsets_are_documented(self):
        self.assertIn('circle_intersection(zpos(theta), j, Y, b, -1)', self.scad)
        self.assertIn('circle_intersection(zpos(theta), k, Y, c, 1)', self.scad)
        self.assertIn('circle_intersection(Y, d, xpos(theta), e, 1)', self.scad)
        self.assertIn('circle_intersection(vpos(theta), f, wpos(theta), g, -1)', self.scad)
        self.assertIn('circle_intersection(upos(theta), h, wpos(theta), i_len, -1)', self.scad)
        self.assertIn('Y = [-a, -l]', self.scad)
        self.assertIn('origin_x = 120.0', self.scad)
        self.assertIn('origin_y = 108.0', self.scad)

    def test_reference_is_dependency_free_and_honestly_secondary(self):
        lowered = self.scad.lower()
        self.assertNotIn('include <', lowered)
        self.assertNotIn('use <', lowered)
        self.assertIn('no external libraries', lowered)
        self.assertIn('checked-in binary stls are emitted authoritatively', lowered)
        self.assertNotRegex(lowered, r'/users/|/home/|[a-z]:\\\\users')


class DocumentationHonestyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.readme = (ROOT / 'README.md').read_text(encoding='utf-8')
        cls.worksheet = (ROOT / 'INSTRUCTABLES_WORKSHEET.md').read_text(encoding='utf-8')
        cls.license_text = (ROOT / 'LICENSE').read_text(encoding='utf-8')
        cls.combined = '\n'.join([cls.readme, cls.worksheet, cls.license_text])

    def test_required_documents_exist_and_declare_cad_render_only_honesty(self):
        self.assertIn('CAD-render-only', self.readme)
        self.assertIn('CAD-render-only', self.worksheet)
        self.assertIn('No physical print', self.readme)
        self.assertIn('No physical print', self.worksheet)
        self.assertIn('zero fabricated physical', self.readme.lower() + self.worksheet.lower())
        self.assertIn('does not register, submit, deploy, or transmit', self.readme)

    def test_no_fabricated_physical_print_or_contest_result_claims(self):
        forbidden = [
            r'\bi printed\b', r'\bwe printed\b', r'printed and measured', r'print came out',
            r'successfully printed', r'photograph of (my|our|the printed)', r'as shown in the photo',
            r'tested on (my|our) printer', r'physical print (was|is) complete', r'\bi submitted\b',
            r'\bwe submitted\b', r'registered for the contest', r'contest entry was accepted',
            r'won the contest', r'finalist', r'winner announcement',
        ]
        for pattern in forbidden:
            with self.subTest(pattern=pattern):
                self.assertIsNone(re.search(pattern, self.combined, re.IGNORECASE), pattern)

    def test_no_pii_hardcoded_local_paths_or_account_identifiers(self):
        forbidden = [
            r'/Users/[A-Za-z0-9_.-]+', r'/home/[A-Za-z0-9_.-]+', r'[A-Za-z]:\\\\Users\\\\',
            r'[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}', r'\bphone\b',
            r'\baddress\s*:', r'github\.com/', r'gitlab\.com/', r'https?://',
        ]
        for pattern in forbidden:
            with self.subTest(pattern=pattern):
                self.assertIsNone(re.search(pattern, self.combined, re.IGNORECASE), pattern)
        self.assertNotIn(str(ROOT), self.combined)

    def test_readme_reports_every_generated_stl_and_honest_metrics(self):
        for name in STL_NAMES:
            with self.subTest(name=name):
                self.assertIn('`' + name + '`', self.readme)
        for token in [
            '0 / 19,800', '3.552713678800501e-14', '9.769962616701378e-15',
            '61.5833%', '22.4572 mm', '7.49%', '180 x 180 mm',
        ]:
            with self.subTest(token=token):
                self.assertIn(token, self.readme)
        self.assertIn('horizontal tabletop', self.readme)
        self.assertIn('not a vertical wall-frame', self.readme)

    def test_worksheet_is_a_planning_document_not_a_submission(self):
        for token in [
            'Made with Math', 'Art and Sculpture', 'planning worksheet', 'Do not submit',
            'materials checklist', 'safety checklist', 'photo and video evidence checklist',
            'what is true today', 'what remains unclaimed',
        ]:
            with self.subTest(token=token):
                self.assertIn(token, self.worksheet)
        self.assertNotIn('already built', self.worksheet.lower())
        self.assertNotIn('final submission', self.worksheet.lower())

    def test_dimensions_and_generator_do_not_leak_host_paths_or_identity(self):
        dimensions_text = (CAD / 'dimensions.json').read_text(encoding='ascii')
        generator_text = (CAD / 'generate_strandbeest.py').read_text(encoding='utf-8')
        for text in [dimensions_text, generator_text]:
            self.assertNotIn('/Users/', text)
        self.assertNotRegex(dimensions_text, r'[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+')


class RepositoryHygieneTests(unittest.TestCase):
    def test_license_gitignore_and_test_package_exist(self):
        self.assertTrue((ROOT / 'LICENSE').is_file())
        self.assertTrue((ROOT / '.gitignore').is_file())
        self.assertTrue((ROOT / 'tests' / '__init__.py').is_file())
        self.assertIn('MIT License', self.license_text if hasattr(self, 'license_text') else (ROOT / 'LICENSE').read_text(encoding='utf-8'))

    def test_python_standard_library_only_and_no_package_manifest(self):
        self.assertFalse((ROOT / 'package.json').exists())
        self.assertFalse((ROOT / 'node_modules').exists())
        self.assertFalse((ROOT / 'requirements.txt').exists())
        generator = (CAD / 'generate_strandbeest.py').read_text(encoding='utf-8')
        imports = sorted(set(re.findall(r'^(?:import|from)\s+([A-Za-z0-9_]+)', generator, re.MULTILINE)))
        allowed = {'itertools', 'json', 'math', 'struct', 'pathlib'}
        self.assertEqual(set(imports), allowed)

    def test_dimensions_json_is_ascii_deterministic_and_schema_versioned(self):
        raw = (CAD / 'dimensions.json').read_bytes()
        raw.decode('ascii')
        self.assertTrue(raw.endswith(b'\n'))
        self.assertEqual(DIMENSIONS['schema'], 'strandbeest-linkage-lab.dimensions.v1')
        self.assertEqual(DIMENSIONS['units'], 'mm')
        self.assertIn('CAD-render-only', DIMENSIONS['documentation_posture'])


if __name__ == '__main__':
    unittest.main()
