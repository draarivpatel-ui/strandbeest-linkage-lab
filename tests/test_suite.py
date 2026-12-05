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
import importlib.util
import itertools
import json
import math
import re
import shutil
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
BASE_TO_TIER0_GAP = 2.4
BOSS_RADIUS = 5.8
WHEEL_RADIUS = 22.5
MIN_CLEARANCE = 0.30
PIN_SHAFT_RADIUS = 2.5
IDEAL_BORE_RADIUS = 2.82
BORE_CIRCUMRADIUS = IDEAL_BORE_RADIUS / math.cos(math.pi / 64)
CLOSURE_RESIDUAL_BOUND = 1.0e-12
TIER_COUNT = 6

# Social-card tags name this repository's own canonical address.  Link previews
# read them and the page never requests them; the offline scan removes exactly
# these tags and requires each to appear once.
CANONICAL_URL = 'https://aariv.xyz/strandbeest-linkage-lab/'
PREVIEW_URL = CANONICAL_URL + 'docs/og-preview.png'
SOCIAL_CARD_TAGS = (
    '<meta property="og:url" content="' + CANONICAL_URL + '">',
    '<meta property="og:image" content="' + PREVIEW_URL + '">',
    '<meta name="twitter:image" content="' + PREVIEW_URL + '">',
)

# Fastener dimensions restated here so the fastener sweep below is independent
# of the generator's own tables.
PIN_FLANGE_RADIUS = 4.2
PIN_FLANGE_THICKNESS = 1.2
PIN_NECK_RADIUS = 2.32
PIN_CREST_RADIUS = 2.95
PIN_RAMP_HEIGHT = 1.42 - 0.75
# A pin hangs until its ramp bears on the bore edge of the stack top.
PIN_MAX_DROP = PIN_RAMP_HEIGHT * (BORE_CIRCUMRADIUS - PIN_NECK_RADIUS) / (PIN_CREST_RADIUS - PIN_NECK_RADIUS)
SPACER_OUTER_RADIUS = 4.05
SPACER_INNER_RADIUS = 2.85
COUNTERBORE_RADIUS = 4.6
COUNTERBORE_DEPTH = 2.4
FIXED_JOINTS = ('O', 'Y')

EXPECTED_TIERS = {
    'crank_wheel_m': 0,
    'link_d_yv': 1,
    'link_b_yx': 2,
    'link_f_vu': 2,
    'link_i_wt': 2,
    'link_e_xv': 3,
    'link_c_yw': 3,
    'link_h_ut': 3,
    'link_g_wu': 4,
    'link_j_zx': 4,
    'link_k_zw': 5,
}

JOINT_BODIES = {
    'O': ('crank_wheel_m',),
    'Y': ('link_b_yx', 'link_d_yv', 'link_c_yw'),
    'Z': ('crank_wheel_m', 'link_j_zx', 'link_k_zw'),
    'X': ('link_j_zx', 'link_b_yx', 'link_e_xv'),
    'W': ('link_k_zw', 'link_c_yw', 'link_g_wu', 'link_i_wt'),
    'V': ('link_e_xv', 'link_d_yv', 'link_f_vu'),
    'U': ('link_f_vu', 'link_g_wu', 'link_h_ut'),
    'T': ('link_i_wt', 'link_h_ut'),
}
JOINT_NAMES = ('O', 'Y', 'Z', 'X', 'W', 'V', 'U', 'T')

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

STL_NAMES = (
    'strandbeest_tabletop_stand.stl',
    'strandbeest_links_print_plate.stl',
    'strandbeest_crank_wheel.stl',
    'strandbeest_snap_pins_print_plate.stl',
    'strandbeest_z_tier_assembly_preview.stl',
)
GENERATED_NAMES = STL_NAMES + ('dimensions.json',)


def artifact_hashes():
    return dict((name, hashlib.sha256((CAD / name).read_bytes()).hexdigest()) for name in GENERATED_NAMES)


# Captured when this module is imported, before any test runs.
HASHES_AT_IMPORT = artifact_hashes()
SCRATCH_DIRECTORIES = []


def tearDownModule():
    """The suite regenerates into scratch copies, so the repository must be untouched."""
    try:
        assert artifact_hashes() == HASHES_AT_IMPORT, 'the test run rewrote files inside the repository'
    finally:
        for directory in SCRATCH_DIRECTORIES:
            shutil.rmtree(str(directory), ignore_errors=True)


def generate_artifacts():
    """Run a fresh copy of the generator in a scratch folder and return its output folder."""
    scratch = Path(tempfile.mkdtemp(prefix='strandbeestlab-regen-'))
    SCRATCH_DIRECTORIES.append(scratch)
    shutil.copyfile(str(CAD / 'generate_strandbeest.py'), str(scratch / 'generate_strandbeest.py'))
    command = [sys.executable, str(scratch / 'generate_strandbeest.py')]
    result = subprocess.run(
        command,
        cwd=str(scratch),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        universal_newlines=True,
    )
    if result.returncode != 0:
        raise RuntimeError(
            'CAD generator failed\nSTDOUT:\n%s\nSTDERR:\n%s' % (result.stdout, result.stderr))
    return scratch


def load_generator():
    """Import the generator module itself; importing it runs nothing."""
    spec = importlib.util.spec_from_file_location('strandbeest_generator_under_test', str(CAD / 'generate_strandbeest.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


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
        self.assertAlmostEqual(meta['fixed_pivot_OY_distance_mm'], FIXED_OY, places=9)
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
        self.assertLess(maximum, CLOSURE_RESIDUAL_BOUND, 'strict deterministic target failed at theta %s' % worst)
        # The report publishes the enforced bound, not a measured maximum,
        # because that maximum is rounding noise that varies between Python builds.
        audit = DIMENSIONS['jansen']['kinematics_audit']
        self.assertEqual(audit['link_length_residual_bound_mm'], CLOSURE_RESIDUAL_BOUND)
        self.assertNotIn('max_link_length_error_mm', audit)
        self.assertLess(maximum, audit['link_length_residual_bound_mm'])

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
                self.assertLess(value, CLOSURE_RESIDUAL_BOUND)
        audit = DIMENSIONS['jansen']['kinematics_audit']
        self.assertEqual(audit['loop_closure_residual_bound_mm'], CLOSURE_RESIDUAL_BOUND)
        for name in maxima:
            self.assertEqual(audit['loop_closure_residual_bounds_mm'][name + '_mm'], CLOSURE_RESIDUAL_BOUND)
        self.assertNotIn('loop_closure_maxima_mm', audit)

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
        # The report rounds floats to 12 significant digits, so these
        # comparisons allow that rounding; the solver itself is held to the
        # strict residual bounds in the tests above and below.
        self.assertAlmostEqual(meta['vertical_lift_mm'], gait['lift'], delta=1e-10)
        self.assertAlmostEqual(meta['stance_fraction_of_crank_cycle'], gait['fraction'], delta=1e-12)
        self.assertAlmostEqual(meta['stance_horizontal_travel_mm'], gait['horizontal_travel'], delta=1e-10)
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
        self.assertEqual(len(audit['loop_closure_residual_bounds_mm']), 4)
        self.assertEqual(audit['fixed_pivot_formula'], 'sqrt(a^2 + l^2)')
        self.assertAlmostEqual(audit['fixed_pivot_OY_distance_mm'], FIXED_OY, places=9)


def tier_bottom(tier):
    return BASE_THICKNESS + BASE_TO_TIER0_GAP + tier * TIER_PITCH


def tier_top(tier):
    return tier_bottom(tier) + LINK_THICKNESS


def independent_stack(joint):
    tiers = sorted(EXPECTED_TIERS[name] for name in JOINT_BODIES[joint])
    fixed = joint in FIXED_JOINTS
    stack_bottom = COUNTERBORE_DEPTH if fixed else tier_bottom(tiers[0])
    return {
        'joint': joint,
        'fixed': fixed,
        'stack_bottom': stack_bottom,
        'stack_top': tier_top(tiers[-1]),
        'height': tier_top(tiers[-1]) - stack_bottom,
    }


def independent_pin_parts(joint):
    """Cylinders that bound the joint's pin in both of its seating positions."""
    stack = independent_stack(joint)
    bottom = stack['stack_bottom']
    top = stack['stack_top']
    return (
        ('flange', PIN_FLANGE_RADIUS, bottom - PIN_FLANGE_THICKNESS - PIN_MAX_DROP, bottom),
        ('shaft', PIN_SHAFT_RADIUS, bottom - PIN_MAX_DROP, top - PIN_MAX_DROP),
        ('snap_crest', PIN_CREST_RADIUS, top - PIN_MAX_DROP, top + PIN_RAMP_HEIGHT),
    )


def independent_spacer_parts(joint):
    tiers = sorted(EXPECTED_TIERS[name] for name in JOINT_BODIES[joint])
    parts = []
    if joint in FIXED_JOINTS:
        parts.append(('base_spacer', SPACER_OUTER_RADIUS, BASE_THICKNESS, tier_bottom(tiers[0])))
    for lower, upper in zip(tiers, tiers[1:]):
        parts.append(('spacer', SPACER_OUTER_RADIUS, tier_top(lower), tier_bottom(upper)))
    return tuple(parts)


def independent_fastener_sweep():
    """Sweep pins, flanges, crests and spacers against bodies, the stand, and each other."""
    bore_apothem = BORE_CIRCUMRADIUS * math.cos(math.pi / 64)
    counts = {'stand': 0, 'fastener': 0}
    violations = []
    minimum_bound = float('inf')
    pin_parts = dict((joint, independent_pin_parts(joint)) for joint in JOINT_NAMES)
    spacer_parts = dict((joint, independent_spacer_parts(joint)) for joint in JOINT_NAMES)

    def fails(vertical, horizontal):
        return vertical < MIN_CLEARANCE and horizontal < MIN_CLEARANCE

    def record(label, vertical, horizontal):
        nonlocal minimum_bound
        counts['fastener'] += 1
        minimum_bound = min(minimum_bound, math.hypot(max(0.0, horizontal), max(0.0, vertical)))
        if fails(vertical, horizontal):
            violations.append((label, vertical, horizontal))

    for theta in range(SOLVER_POSES):
        pose = independent_pose(theta)
        bodies = independent_bodies(pose)
        for name in sorted(bodies):
            counts['stand'] += 1
            gap = tier_bottom(EXPECTED_TIERS[name]) - BASE_THICKNESS
            if fails(gap, 0.0):
                violations.append(('%s above the stand' % name, gap, 0.0))
        for joint in JOINT_NAMES:
            joint_xy = pose[joint]
            for label, radius, z_bottom, z_top in pin_parts[joint] + spacer_parts[joint]:
                is_pin = label in ('flange', 'shaft', 'snap_crest')
                if is_pin and label == 'flange' and joint in FIXED_JOINTS:
                    record('%s flange above the table' % joint, z_bottom, COUNTERBORE_RADIUS - radius)
                    if z_top > COUNTERBORE_DEPTH + 1.0e-9:
                        counts['fastener'] += 1
                        violations.append(('%s flange above its counterbore' % joint, COUNTERBORE_DEPTH - z_top, 0.0))
                elif is_pin and label == 'shaft' and joint in FIXED_JOINTS:
                    record('%s shaft in the stand bore' % joint, 0.0, bore_apothem - radius)
                elif is_pin:
                    record('%s %s above the stand' % (joint, label), z_bottom - BASE_THICKNESS, 0.0)
                for name in sorted(bodies):
                    if name in JOINT_BODIES[joint]:
                        continue
                    start, end, _joints, body_radius = bodies[name]
                    body_bottom = tier_bottom(EXPECTED_TIERS[name])
                    body_top = tier_top(EXPECTED_TIERS[name])
                    vertical = max(z_bottom - body_top, body_bottom - z_top)
                    if name == 'crank_wheel_m':
                        horizontal = distance(joint_xy, start) - body_radius - radius
                    else:
                        horizontal = point_segment_distance(joint_xy, start, end) - body_radius - radius
                    record('%s %s against %s' % (joint, label, name), vertical, horizontal)
        for first, second in itertools.combinations(JOINT_NAMES, 2):
            for first_label, first_radius, first_bottom, first_top in pin_parts[first]:
                for second_label, second_radius, second_bottom, second_top in pin_parts[second]:
                    if min(first_top, second_top) - max(first_bottom, second_bottom) <= 0.0:
                        continue
                    record('%s %s against %s %s' % (first, first_label, second, second_label),
                           0.0, distance(pose[first], pose[second]) - first_radius - second_radius)
    return counts, violations, minimum_bound


class ZTierCollisionTests(unittest.TestCase):
    def test_tier_table_keeps_both_axle_crossing_bars_off_the_crank_axle_pin(self):
        audit = DIMENSIONS['z_tier_collision_audit']
        self.assertEqual(audit['tier_order'], EXPECTED_TIERS)
        self.assertEqual(audit['tier_count'], TIER_COUNT)
        self.assertEqual(sorted(set(EXPECTED_TIERS.values())), list(range(TIER_COUNT)))
        self.assertEqual([name for name, tier in EXPECTED_TIERS.items() if tier == 0], ['crank_wheel_m'])
        tier_one = [name for name, tier in EXPECTED_TIERS.items() if tier == 1]
        self.assertNotIn('link_j_zx', tier_one, 'bar j sweeps across the crank axle')
        self.assertNotIn('link_k_zw', tier_one, 'bar k sweeps across the crank axle')
        highest_at_y = max(EXPECTED_TIERS[name] for name in JOINT_BODIES['Y'])
        self.assertGreaterEqual(EXPECTED_TIERS['link_k_zw'], highest_at_y + 2, 'bar k sweeps across the fixed pivot')
        occupants = dict((int(tier), names) for tier, names in audit['tier_occupants'].items())
        for tier in range(TIER_COUNT):
            self.assertEqual(occupants[tier], sorted(name for name, item in EXPECTED_TIERS.items() if item == tier))

    def test_every_jointed_pair_has_distinct_tiers(self):
        adjacency = [
            ('crank_wheel_m', 'link_j_zx'), ('crank_wheel_m', 'link_k_zw'),
            ('link_j_zx', 'link_b_yx'), ('link_j_zx', 'link_e_xv'),
            ('link_b_yx', 'link_e_xv'), ('link_d_yv', 'link_e_xv'),
            ('link_d_yv', 'link_f_vu'), ('link_e_xv', 'link_f_vu'), ('link_k_zw', 'link_c_yw'),
            ('link_k_zw', 'link_g_wu'), ('link_k_zw', 'link_i_wt'), ('link_c_yw', 'link_g_wu'),
            ('link_c_yw', 'link_i_wt'), ('link_f_vu', 'link_g_wu'), ('link_f_vu', 'link_h_ut'),
            ('link_g_wu', 'link_h_ut'), ('link_i_wt', 'link_h_ut'),
        ]
        for first, second in adjacency:
            with self.subTest(pair=(first, second)):
                self.assertNotEqual(EXPECTED_TIERS[first], EXPECTED_TIERS[second])

    def test_tier_0_sits_at_least_two_millimetres_above_the_stand(self):
        audit = DIMENSIONS['z_tier_collision_audit']
        self.assertGreaterEqual(BASE_TO_TIER0_GAP, 2.0)
        self.assertEqual(audit['base_to_lowest_link_air_gap_mm'], BASE_TO_TIER0_GAP)
        self.assertAlmostEqual(audit['tier0_bottom_z_mm'], BASE_THICKNESS + BASE_TO_TIER0_GAP, places=12)
        self.assertAlmostEqual(audit['top_z_mm'], 22.8, places=12)

    def test_fdm_and_pin_clearances_are_at_least_0_30_mm(self):
        audit = DIMENSIONS['z_tier_collision_audit']
        pin = DIMENSIONS['pin_fit']
        self.assertGreaterEqual(TIER_PITCH - LINK_THICKNESS, MIN_CLEARANCE)
        self.assertGreaterEqual(audit['minimum_clearance_lower_bound_mm'], MIN_CLEARANCE - 1e-12)
        self.assertGreaterEqual(audit['minimum_fastener_clearance_lower_bound_mm'], MIN_CLEARANCE - 1e-12)
        self.assertGreaterEqual(audit['base_to_lowest_link_air_gap_mm'], MIN_CLEARANCE)
        self.assertAlmostEqual(pin['bore_polygon_apothem_mm'], IDEAL_BORE_RADIUS, places=12)
        self.assertGreaterEqual(pin['bore_polygon_apothem_mm'] - PIN_SHAFT_RADIUS, MIN_CLEARANCE)
        self.assertEqual(pin['specified_radial_clearance_mm'], 0.32)
        self.assertEqual(pin['spacer_radial_clearance_mm'], 0.35)
        self.assertGreaterEqual(DIMENSIONS['link_geometry']['radial_edge_wall_at_ideal_bore_mm'], 2.4)
        self.assertGreaterEqual(pin['tip_wall_mm'], 1.2)
        self.assertGreaterEqual(pin['slot_width_at_relief_bore_mm'], 0.4)

    def test_zero_collision_violations_in_independent_capsule_disk_sweep(self):
        violations = []
        pair_samples = 0
        unconnected_overlap_samples = 0
        connected_overlap_samples = 0
        minimum_lower_bound = float('inf')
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
                pair_samples += 1
                if horizontal_clearance < 0.0:
                    if first[2] & second[2]:
                        connected_overlap_samples += 1
                    else:
                        unconnected_overlap_samples += 1
                if vertical_gap < MIN_CLEARANCE and horizontal_clearance < MIN_CLEARANCE:
                    violations.append((first_name, second_name, theta, vertical_gap, horizontal_clearance))
        self.assertEqual(pair_samples, 55 * SOLVER_POSES)
        self.assertEqual(violations, [], 'same-tier bars must keep %s mm horizontal clearance' % MIN_CLEARANCE)
        self.assertGreater(unconnected_overlap_samples, 100, 'audit must exercise real unconnected crossings')
        self.assertGreater(connected_overlap_samples, 1000, 'audit must exercise intentional coaxial joints')
        self.assertGreaterEqual(minimum_lower_bound, MIN_CLEARANCE - 1e-12)
        audit = DIMENSIONS['z_tier_collision_audit']
        self.assertEqual(audit['pair_sample_count'], pair_samples)
        self.assertEqual(audit['collision_violations_by_category']['body_vs_body'], 0)
        self.assertAlmostEqual(audit['minimum_clearance_lower_bound_mm'], minimum_lower_bound, places=9)
        self.assertIn('conservative capsule/disk', audit['model'])

    def test_zero_collisions_for_pins_flanges_crests_and_spacers_in_independent_sweep(self):
        counts, violations, minimum_bound = independent_fastener_sweep()
        self.assertEqual(violations, [])
        self.assertGreaterEqual(minimum_bound, MIN_CLEARANCE - 1e-12)
        audit = DIMENSIONS['z_tier_collision_audit']
        self.assertEqual(audit['collision_violations'], 0)
        self.assertEqual(audit['collision_violation_pairs'], {})
        self.assertEqual(audit['collision_violation_examples'], [])
        self.assertEqual(sum(audit['collision_violations_by_category'].values()), 0)
        self.assertEqual(audit['stand_check_count'], counts['stand'])
        self.assertEqual(audit['fastener_check_count'], counts['fastener'])
        self.assertGreater(audit['fastener_check_count'], 100000, 'the fastener sweep must be substantial')
        self.assertAlmostEqual(audit['minimum_fastener_clearance_lower_bound_mm'], minimum_bound, places=9)
        self.assertIn('both seating positions', audit['model'])
        self.assertIn('intentional coaxial fit', audit['fastener_note'])

    def test_sweep_rejects_a_bar_above_the_crank_axle_pin_and_a_bar_in_the_fixed_pivot_span(self):
        generator = load_generator()
        original_order = dict(generator.TIER_ORDER)
        original_bars = tuple(generator.BAR_DEFINITIONS)
        try:
            generator.TIER_ORDER = dict(original_order, link_j_zx=1, link_d_yv=4)
            generator.BAR_DEFINITIONS = tuple(dict(item, tier=generator.TIER_ORDER[item['name']]) for item in original_bars)
            bar_j_over_axle = generator.collision_audit(SOLVER_POSES)
            generator.TIER_ORDER = dict(original_order, link_k_zw=1, link_d_yv=5)
            generator.BAR_DEFINITIONS = tuple(dict(item, tier=generator.TIER_ORDER[item['name']]) for item in original_bars)
            bar_k_over_pivot = generator.collision_audit(SOLVER_POSES)
        finally:
            generator.TIER_ORDER = original_order
            generator.BAR_DEFINITIONS = original_bars
        self.assertIn('O pin snap_crest against link_j_zx', bar_j_over_axle['collision_violation_pairs'])
        self.assertTrue(any(pair.startswith('Y ') and pair.endswith('against link_k_zw')
                            for pair in bar_k_over_pivot['collision_violation_pairs']),
                        bar_k_over_pivot['collision_violation_pairs'])
        self.assertGreater(bar_j_over_axle['collision_violations'], 0)
        self.assertGreater(bar_k_over_pivot['collision_violations'], 0)
        self.assertEqual(generator.collision_audit(SOLVER_POSES)['collision_violations'], 0)

    def test_sweep_rejects_a_low_tier_0_and_a_shallow_counterbore(self):
        generator = load_generator()
        original_gap = generator.BASE_TO_TIER0_GAP_MM
        original_depth = generator.COUNTERBORE_DEPTH_MM
        try:
            generator.BASE_TO_TIER0_GAP_MM = 0.6
            with self.assertRaises(AssertionError):
                generator.collision_audit(SOLVER_POSES)
            generator.BASE_TO_TIER0_GAP_MM = original_gap
            generator.COUNTERBORE_DEPTH_MM = 1.2
            with self.assertRaises(AssertionError):
                generator.pin_fit_audit()
        finally:
            generator.BASE_TO_TIER0_GAP_MM = original_gap
            generator.COUNTERBORE_DEPTH_MM = original_depth

    def test_every_pin_is_sized_for_its_stack_and_retains_in_both_seating_states(self):
        fit = DIMENSIONS['pin_fit']
        rows = dict((row['joint'], row) for row in fit['joints'])
        self.assertEqual(sorted(rows), sorted(JOINT_NAMES))
        for joint in JOINT_NAMES:
            with self.subTest(joint=joint):
                stack = independent_stack(joint)
                row = rows[joint]
                self.assertEqual(row['fixed'], stack['fixed'])
                self.assertEqual(row['tiers'], sorted(EXPECTED_TIERS[name] for name in JOINT_BODIES[joint]))
                self.assertAlmostEqual(row['stack_height_mm'], stack['height'], places=9)
                # Seated: the ramp starts at the stack top, so the pin is the
                # stack plus the flange and the 0.67 mm ramp up to the crest.
                self.assertAlmostEqual(row['pin_overall_height_mm'], stack['height'] + 1.87, places=9)
                self.assertAlmostEqual(row['seated_flange_z_mm'][1], stack['stack_bottom'], places=9)
                self.assertAlmostEqual(row['hanging_flange_z_mm'][1], stack['stack_bottom'] - PIN_MAX_DROP, places=9)
                self.assertAlmostEqual(row['hanging_crest_exposure_mm'], PIN_RAMP_HEIGHT - PIN_MAX_DROP, places=9)
                self.assertGreater(row['hanging_crest_exposure_mm'], 0.1)
                self.assertGreater(row['seated_crest_exposure_mm'], 0.6)
                floor = 0.0 if stack['fixed'] else BASE_THICKNESS
                self.assertGreaterEqual(row['lowest_flange_z_mm'] - floor, MIN_CLEARANCE)
                self.assertTrue(row['retains_stack'])
                if stack['fixed']:
                    self.assertGreaterEqual(row['counterbore_radial_clearance_mm'], MIN_CLEARANCE)
        self.assertAlmostEqual(fit['pin_max_drop_mm'], PIN_MAX_DROP, places=12)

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
        self.assertEqual(sorted(meta['edge_margins_mm']), sorted(margins))
        for name, value in margins.items():
            self.assertAlmostEqual(meta['edge_margins_mm'][name], value, places=9)
        self.assertAlmostEqual(meta['minimum_edge_margin_mm'], min(margins.values()), places=9)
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

    def test_pin_print_plate_has_one_stack_sized_pin_per_joint_plus_spares(self):
        layout = DIMENSIONS['pin_layout']
        self.assertEqual(len(layout), 12)
        joint_pins = [item for item in layout if not item['spare']]
        self.assertEqual(len(joint_pins), 8)
        by_joint = dict((item['joint'], item) for item in joint_pins)
        self.assertEqual(sorted(by_joint), sorted(JOINT_NAMES))
        for joint in JOINT_NAMES:
            with self.subTest(joint=joint):
                stack = independent_stack(joint)
                item = by_joint[joint]
                self.assertAlmostEqual(item['stack_height_mm'], stack['height'], places=9)
                # Stack height plus the flange and the ramp up to the crest.
                self.assertAlmostEqual(item['overall_height_mm'], stack['height'] + 1.87, places=9)
                self.assertGreaterEqual(item['finger_length_mm'], 4.0)
        for item in layout:
            self.assertEqual(item['slot_count'], 4)
            self.assertEqual(item['finger_width_deg'], 60.0)
            self.assertEqual(item['slot_width_deg'], 30.0)
            self.assertAlmostEqual(item['shank_diameter_mm'], 5.0, places=12)
            self.assertAlmostEqual(item['flange_diameter_mm'], 8.4, places=12)
            self.assertAlmostEqual(item['flange_thickness_mm'], 1.2, places=12)
            self.assertAlmostEqual(item['snap_ridge_max_diameter_mm'], 5.9, places=12)
            self.assertGreaterEqual(item['tip_wall_mm'], 1.2)
            self.assertGreaterEqual(item['slot_width_at_relief_bore_mm'], 0.4)
        heights = sorted(set(round(item['overall_height_mm'], 6) for item in layout))
        self.assertEqual(heights, [7.07, 8.27, 9.87, 12.67, 16.67, 18.27])

    def test_pin_mesh_ends_at_its_snap_crest(self):
        stl = self.stls['strandbeest_snap_pins_print_plate.stl']
        center = DIMENSIONS['pin_layout'][0]['center_xy_mm']
        top = DIMENSIONS['pin_layout'][0]['overall_height_mm']
        radii = []
        for item in stl['triangles']:
            for vertex in item['vertices']:
                radius = math.hypot(vertex[0] - center[0], vertex[1] - center[1])
                if abs(vertex[2] - top) < 1.0e-4 and radius < 6.0:
                    radii.append(radius)
        self.assertGreater(len(radii), 100, 'the crest must be a closed ring of vertices')
        self.assertLessEqual(max(radii), 2.95 + 1.0e-3, 'no lead-in taper may rise above the crest')
        self.assertGreaterEqual(min(radii), 0.9 - 1.0e-3)

    def test_spacer_collars_match_the_tier_gaps_of_every_joint(self):
        spacers = DIMENSIONS['spacer_layout']
        required = {}
        heights = {}
        for joint in JOINT_NAMES:
            tiers = sorted(EXPECTED_TIERS[name] for name in JOINT_BODIES[joint])
            if joint in FIXED_JOINTS:
                kind = 'fixed_%s_base_spacer' % joint.lower()
                required[kind] = 1
                heights[kind] = tier_bottom(tiers[0]) - BASE_THICKNESS
            for lower, upper in zip(tiers, tiers[1:]):
                empty = upper - lower - 1
                kind = 'tier_gap_shim' if empty == 0 else {1: 'one', 2: 'two', 3: 'three'}[empty] + '_empty_pitch_spacer'
                required[kind] = required.get(kind, 0) + 1
                heights[kind] = tier_bottom(upper) - tier_top(lower)
        self.assertEqual(required, {
            'fixed_o_base_spacer': 1, 'fixed_y_base_spacer': 1,
            'three_empty_pitch_spacer': 1, 'tier_gap_shim': 13,
        })
        self.assertEqual(DIMENSIONS['spacer_required_counts'], required)
        self.assertAlmostEqual(heights['fixed_o_base_spacer'], 2.4, places=12)
        self.assertAlmostEqual(heights['fixed_y_base_spacer'], 5.2, places=12)
        self.assertAlmostEqual(heights['three_empty_pitch_spacer'], 8.8, places=12)
        self.assertAlmostEqual(heights['tier_gap_shim'], 0.4, places=12)
        self.assertEqual(len(spacers), 22)
        included = {}
        for item in spacers:
            with self.subTest(part=item['part']):
                self.assertAlmostEqual(item['outer_diameter_mm'], 8.1, places=12)
                self.assertAlmostEqual(item['inner_diameter_mm'], 5.7, places=12)
                self.assertGreaterEqual(item['radial_wall_mm'], 1.2)
                self.assertGreaterEqual(item['pin_radial_clearance_mm'], MIN_CLEARANCE)
                self.assertAlmostEqual(item['height_mm'], heights[item['kind']], places=12)
                self.assertEqual(item['required_count'], required[item['kind']])
                included[item['kind']] = included.get(item['kind'], 0) + 1
        self.assertEqual(included['tier_gap_shim'], 16)
        for kind, count in included.items():
            self.assertGreaterEqual(count, required[kind])

    def test_stand_has_a_counterbore_under_each_fixed_pivot(self):
        stl = self.stls['strandbeest_tabletop_stand.stl']
        base = DIMENSIONS['baseplate']
        self.assertEqual([bore['joint'] for bore in base['counterbores']], ['O', 'Y'])
        centers = (base['crank_axle_O_center_mm'], base['fixed_pivot_Y_center_mm'])
        for bore, center in zip(base['counterbores'], centers):
            with self.subTest(joint=bore['joint']):
                self.assertEqual(bore['center_mm'], center)
                self.assertAlmostEqual(bore['radius_mm'], COUNTERBORE_RADIUS, places=12)
                self.assertAlmostEqual(bore['depth_mm'], COUNTERBORE_DEPTH, places=12)
                self.assertGreaterEqual(bore['flange_radial_clearance_mm'], MIN_CLEARANCE)
                self.assertGreaterEqual(bore['lowest_flange_z_mm'], MIN_CLEARANCE)
                rings = {}
                for item in stl['triangles']:
                    for vertex in item['vertices']:
                        radius = math.hypot(vertex[0] - center[0], vertex[1] - center[1])
                        if radius < 4.8:
                            rings.setdefault(round(vertex[2], 4), set()).add(round(radius, 3))
                # The bottom face opens into the counterbore, a ring forms the
                # pocket ceiling, and only the pivot bore reaches the top face.
                self.assertEqual(rings[0.0], {4.6})
                self.assertEqual(rings[2.4], {2.823, 4.6})
                self.assertEqual(rings[4.0], {2.823})
                self.assertEqual(sorted(rings), [0.0, 2.4, 4.0])

    def test_generator_output_is_byte_deterministic_and_matches_the_checked_in_artifacts(self):
        checked_in = artifact_hashes()
        first = generate_artifacts()
        second = generate_artifacts()
        for name in GENERATED_NAMES:
            with self.subTest(file=name):
                first_hash = hashlib.sha256((first / name).read_bytes()).hexdigest()
                second_hash = hashlib.sha256((second / name).read_bytes()).hexdigest()
                self.assertEqual(first_hash, second_hash, 'two fresh generations differ')
                self.assertEqual(first_hash, checked_in[name], 'checked-in %s is stale' % name)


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
        canonical_tag = '<link rel="canonical" href="' + CANONICAL_URL + '" />'
        self.assertEqual(self.html.count(canonical_tag), 1)
        remainder = self.html.replace(canonical_tag, '')
        for tag in SOCIAL_CARD_TAGS:
            self.assertEqual(remainder.count(tag), 1, tag)
            remainder = remainder.replace(tag, '')
        for pattern in forbidden_patterns:
            with self.subTest(pattern=pattern):
                self.assertIsNone(re.search(pattern, remainder, re.IGNORECASE), pattern)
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
        self.assertEqual(parser.links, [{'rel': 'canonical', 'href': CANONICAL_URL}])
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

    def test_browser_audit_values_are_computed_not_pasted(self):
        # The page must not carry pasted audit constants; it has to run its own
        # sweep over bodies, stand, pins, flanges and spacers.
        for token in [
            'function runClosureAudit(', 'function runCollisionAudit(', 'function pinEnvelope(',
            'function jointSpacers(', 'const closureAudit = runClosureAudit(360);',
            'const collisionAudit = runCollisionAudit(360);',
            'elements.auditClosure.textContent = closureAudit.maxLinkError',
            'elements.auditCollision.textContent = collisionAudit.violations',
            "'0 / 19800 pair-samples'", "'3.552714e-14 mm / 360'",
        ]:
            with self.subTest(token=token):
                if token.startswith("'"):
                    self.assertNotIn(token.strip("'"), self.html)
                else:
                    self.assertIn(token, self.html)
        self.assertIn('computed here', self.html)
        self.assertIn('Six z tiers', self.html)
        self.assertNotIn('Eleven unique z tiers', self.html)
        self.assertIn('const BASE_TO_TIER0_GAP = 2.4;', self.html)
        self.assertIn('link_k_zw: 5', self.html)
        self.assertIn('link_d_yv: 1', self.html)

    def test_headless_chrome_executes_studio_when_available(self):
        candidates = [
            Path('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome'),
            Path('/Applications/Chromium.app/Contents/MacOS/Chromium'),
        ]
        chrome = next((path for path in candidates if path.is_file()), None)
        if chrome is None:
            self.skipTest('Chrome or Chromium is not installed for the optional browser smoke test')
        command = [
            str(chrome), '--headless=new', '--mute-audio', '--disable-gpu', '--no-first-run',
            '--no-default-browser-check', '--disable-background-networking',
            '--dump-dom', (ROOT / 'index.html').resolve().as_uri(),
        ]
        result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stderr[-1000:])
        dom = result.stdout
        self.assertIn('0.615833', dom)
        self.assertIn('CV 7.49%', dom)
        audit = DIMENSIONS['z_tier_collision_audit']
        # The browser computes these counts itself; they must equal the Python audit.
        self.assertIn('0 / %s body-pair samples' % format(audit['pair_sample_count'], ','), dom)
        checks = audit['stand_check_count'] + audit['fastener_check_count']
        self.assertIn('0 / %s stand and fastener checks' % format(checks, ','), dom)
        self.assertIn('mm / 360 poses, inside the 1e-12 mm bound: true', dom)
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
                str(chrome), '--headless=new', '--mute-audio', '--disable-gpu', '--no-first-run',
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
            'base_to_tier0_gap = 2.4', 'counterbore_depth = 2.4', 'counterbore_r = 4.6',
            'tier_d = 1', 'tier_k = 5', 'tier_j = 4', 'slot_width_deg = 30',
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
        audit = DIMENSIONS['z_tier_collision_audit']
        for token in [
            '0 / 19,800', '1e-12 mm', '61.5833%', '22.4572 mm', '7.49%', '180 x 180 mm',
            'six z tiers', 'counterbore', '2.4 mm above the stand',
            format(audit['fastener_check_count'] + audit['stand_check_count'], ','),
        ]:
            with self.subTest(token=token):
                self.assertIn(token, self.readme)
        self.assertIn('horizontal tabletop', self.readme)
        self.assertIn('not a vertical wall-frame', self.readme)

    def test_worksheet_is_a_planning_document_not_a_submission(self):
        for token in [
            'Made with Math', 'planning worksheet', 'Do not submit',
            'materials checklist', 'safety checklist', 'photo and video evidence checklist',
            'what is true today', 'what remains unclaimed',
        ]:
            with self.subTest(token=token):
                self.assertIn(token, self.worksheet)
        self.assertNotIn('Art and Sculpture', self.worksheet)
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
        self.assertEqual(DIMENSIONS['schema'], 'strandbeest-linkage-lab.dimensions.v2')
        self.assertEqual(DIMENSIONS['units'], 'mm')
        self.assertIn('CAD-render-only', DIMENSIONS['documentation_posture'])
        self.assertEqual(DIMENSIONS['reporting']['float_significant_digits'], 12)

    def test_published_floats_are_rounded_so_the_report_does_not_depend_on_the_python_build(self):
        def floats(value):
            if isinstance(value, bool):
                return
            if isinstance(value, float):
                yield value
            elif isinstance(value, dict):
                for item in value.values():
                    for found in floats(item):
                        yield found
            elif isinstance(value, list):
                for item in value:
                    for found in floats(item):
                        yield found
        published = list(floats(DIMENSIONS))
        self.assertGreater(len(published), 500)
        for value in published:
            # A value with more digits would not round-trip through 12 significant digits.
            self.assertEqual(float('%.12g' % value), value, '%r carries more than 12 significant digits' % value)
        # Rounding must also have removed the classic last-bit artefacts.
        text = (CAD / 'dimensions.json').read_text(encoding='ascii')
        self.assertNotIn('0.3999999999999999', text)
        self.assertNotIn('49.99999999999999', text)

    def test_every_tracked_text_file_is_ascii(self):
        text_suffixes = ('.md', '.html', '.py', '.scad', '.json')
        checked = 0
        for path in sorted(ROOT.rglob('*')):
            if not path.is_file() or '.git' in path.parts or '__pycache__' in path.parts:
                continue
            if path.suffix in text_suffixes or path.name in ('LICENSE', '.gitignore'):
                with self.subTest(file=str(path.relative_to(ROOT))):
                    path.read_bytes().decode('ascii')
                checked += 1
        self.assertGreaterEqual(checked, 10)

    def test_license_carries_the_mit_text_and_the_triangulator_notice(self):
        license_text = (ROOT / 'LICENSE').read_text(encoding='utf-8')
        self.assertIn('MIT License', license_text)
        self.assertIn('ISC License', license_text)
        self.assertIn('earcut', license_text)
        generator = (CAD / 'generate_strandbeest.py').read_text(encoding='utf-8')
        self.assertIn('ISC-licensed', generator)


if __name__ == '__main__':
    unittest.main()
