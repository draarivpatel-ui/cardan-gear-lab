"""Deterministic verification suite for CardanGearLab.

Install requirements.txt, then run from the repository root with either:

    python3 -m unittest

or

    python3 -m unittest discover -s tests -v
"""

import base64
import hashlib
import html as html_module
import importlib.util
import json
import math
import os
import re
import socket
import struct
import subprocess
import tempfile
import time
import unittest
import urllib.parse
import urllib.request
from contextlib import contextmanager
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / 'cad'
INDEX = ROOT / 'index.html'
TAU = math.tau if hasattr(math, 'tau') else math.pi * 2.0
CHROME_DEFAULT = Path('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome')

GENERATOR_SPEC = importlib.util.spec_from_file_location(
    'cardan_generator', CAD / 'generate_cardan_gear.py'
)
gen = importlib.util.module_from_spec(GENERATOR_SPEC)
GENERATOR_SPEC.loader.exec_module(gen)


# ---------------------------------------------------------------------------
# Independent binary STL helpers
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
    return {'data': data, 'count': declared, 'triangles': triangles}


def edge_report(triangles):
    undirected = {}
    directed = {}
    for triangle in triangles:
        vertices = triangle['vertices']
        for index in range(3):
            a = vertices[index]
            b = vertices[(index + 1) % 3]
            key = (a, b) if a <= b else (b, a)
            undirected[key] = undirected.get(key, 0) + 1
            directed[(a, b)] = directed.get((a, b), 0) + 1
    return {
        'bad_undirected': [edge for edge, count in undirected.items() if count != 2],
        'bad_directed': [edge for edge, count in directed.items() if count != 1],
        'edge_count': len(undirected),
    }


def signed_triangle_volume(vertices):
    a, b, c = vertices
    return (
        a[0] * (b[1] * c[2] - b[2] * c[1])
        - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0])
    ) / 6.0


def triangle_area(vertices):
    a, b, c = vertices
    ux, uy, uz = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    vx, vy, vz = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    cx = uy * vz - uz * vy
    cy = uz * vx - ux * vz
    cz = ux * vy - uy * vx
    return 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)


def connected_shells(triangles):
    owners = {}
    adjacent = [set() for _ in triangles]
    for index, triangle in enumerate(triangles):
        vertices = triangle['vertices']
        for a, b in zip(vertices, vertices[1:] + vertices[:1]):
            edge = tuple(sorted((a, b)))
            if edge in owners:
                other = owners[edge]
                adjacent[index].add(other)
                adjacent[other].add(index)
            else:
                owners[edge] = index
    unseen = set(range(len(triangles)))
    shells = 0
    while unseen:
        shells += 1
        pending = [unseen.pop()]
        while pending:
            neighbors = adjacent[pending.pop()] & unseen
            unseen.difference_update(neighbors)
            pending.extend(neighbors)
    return shells


def elevated_overhang_area(vertices, cutoff=0.25):
    a, b, c = vertices
    u = tuple(b[i] - a[i] for i in range(3))
    v = tuple(c[i] - a[i] for i in range(3))
    nx, ny, nz = u[1]*v[2] - u[2]*v[1], u[2]*v[0] - u[0]*v[2], u[0]*v[1] - u[1]*v[0]
    if math.degrees(math.atan2(-nz, math.hypot(nx, ny))) <= 45.0:
        return 0.0
    clipped = []
    for start, end in zip(vertices, vertices[1:] + vertices[:1]):
        if start[2] > cutoff:
            clipped.append(start)
        if (start[2] > cutoff) != (end[2] > cutoff):
            t = (cutoff - start[2]) / (end[2] - start[2])
            clipped.append(tuple(start[i] + t * (end[i] - start[i]) for i in range(3)))
    return sum(triangle_area((clipped[0], clipped[i], clipped[i + 1]))
               for i in range(1, len(clipped) - 1))


def mesh_metrics(mesh):
    xs = []
    ys = []
    zs = []
    volume = 0.0
    min_area = float('inf')
    bad_normals = 0
    nonzero_attributes = 0
    for triangle in mesh['triangles']:
        vertices = triangle['vertices']
        volume += signed_triangle_volume(vertices)
        min_area = min(min_area, triangle_area(vertices))
        nx, ny, nz = triangle['normal']
        normal_length = math.sqrt(nx * nx + ny * ny + nz * nz)
        if not (0.5 < normal_length < 1.5):
            bad_normals += 1
        if triangle['attribute'] != 0:
            nonzero_attributes += 1
        for vertex in vertices:
            xs.append(vertex[0])
            ys.append(vertex[1])
            zs.append(vertex[2])
    return {
        'volume': volume,
        'min_area': min_area,
        'bad_normals': bad_normals,
        'nonzero_attributes': nonzero_attributes,
        'min_x': min(xs), 'max_x': max(xs),
        'min_y': min(ys), 'max_y': max(ys),
        'min_z': min(zs), 'max_z': max(zs),
        'span_x': max(xs) - min(xs),
        'span_y': max(ys) - min(ys),
        'span_z': max(zs) - min(zs),
    }


# ---------------------------------------------------------------------------
# Minimal Chrome DevTools Protocol harness, standard library only
# ---------------------------------------------------------------------------


def chrome_executable():
    configured = Path(os.environ.get('CHROME_PATH', str(CHROME_DEFAULT)))
    if not configured.is_file():
        raise unittest.SkipTest('Chrome is unavailable for browser runtime test')
    return configured


class WebSocketConnection(object):
    """Small RFC 6455 client sufficient for loopback Chrome DevTools messages."""

    def __init__(self, url, timeout=5.0):
        prefix = 'ws://'
        if not url.startswith(prefix):
            raise ValueError('only ws:// loopback URLs are supported')
        rest = url[len(prefix):]
        hostport, _slash, path = rest.partition('/')
        host, _colon, port_text = hostport.partition(':')
        if host not in ('127.0.0.1', 'localhost'):
            raise ValueError('only loopback websocket URLs are supported')
        self.sock = socket.create_connection((host, int(port_text)), timeout=timeout)
        key = base64.b64encode(os.urandom(16)).decode('ascii')
        request = (
            'GET /' + path + ' HTTP/1.1\r\n'
            'Host: ' + hostport + '\r\n'
            'Upgrade: websocket\r\n'
            'Connection: Upgrade\r\n'
            'Sec-WebSocket-Key: ' + key + '\r\n'
            'Sec-WebSocket-Version: 13\r\n\r\n'
        )
        self.sock.sendall(request.encode('ascii'))
        response = self._read_http_headers()
        status = response.split(b'\r\n', 1)[0]
        if b' 101' not in status:
            raise ConnectionError('websocket upgrade failed: ' + status.decode('latin1', 'replace'))

    def _read_http_headers(self):
        data = b''
        while b'\r\n\r\n' not in data:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError('websocket closed during upgrade')
            data += chunk
            if len(data) > 16384:
                raise ConnectionError('websocket upgrade response too large')
        return data

    def _read_exactly(self, count):
        data = b''
        while len(data) < count:
            chunk = self.sock.recv(count - len(data))
            if not chunk:
                raise ConnectionError('websocket closed unexpectedly')
            data += chunk
        return data

    def _send_frame(self, opcode, payload):
        length = len(payload)
        if length < 126:
            header = bytes(bytearray([0x80 | opcode, 0x80 | length]))
        elif length < 65536:
            header = bytes(bytearray([0x80 | opcode, 0x80 | 126])) + struct.pack('!H', length)
        else:
            header = bytes(bytearray([0x80 | opcode, 0x80 | 127])) + struct.pack('!Q', length)
        mask = os.urandom(4)
        masked = bytes(bytearray([value ^ mask[index % 4] for index, value in enumerate(bytearray(payload))]))
        self.sock.sendall(header + mask + masked)

    def send_json(self, value):
        self._send_frame(1, json.dumps(value, separators=(',', ':')).encode('utf-8'))

    def recv_json(self):
        fragments = []
        while True:
            first, second = self._read_exactly(2)
            final = bool(first & 0x80)
            opcode = first & 0x0f
            masked = bool(second & 0x80)
            length = second & 0x7f
            if length == 126:
                length = struct.unpack('!H', self._read_exactly(2))[0]
            elif length == 127:
                length = struct.unpack('!Q', self._read_exactly(8))[0]
            mask = self._read_exactly(4) if masked else b''
            payload = self._read_exactly(length)
            if masked:
                payload = bytes(bytearray([value ^ mask[index % 4] for index, value in enumerate(bytearray(payload))]))
            if opcode == 8:
                raise ConnectionError('websocket close frame received')
            if opcode == 9:
                self._send_frame(10, payload)
                continue
            if opcode == 10:
                continue
            if opcode in (1, 2):
                fragments = [payload]
            elif opcode == 0 and fragments:
                fragments.append(payload)
            else:
                continue
            if final and fragments:
                return json.loads(b''.join(fragments).decode('utf-8'))

    def settimeout(self, timeout):
        self.sock.settimeout(timeout)

    def close(self):
        try:
            self._send_frame(8, b'')
        except Exception:
            pass
        self.sock.close()


class CDPSession(object):
    def __init__(self, websocket_url):
        self.connection = WebSocketConnection(websocket_url)
        self.next_id = 0
        self.events = []

    def call(self, method, params=None, timeout=10.0):
        self.next_id += 1
        message_id = self.next_id
        self.connection.send_json({'id': message_id, 'method': method, 'params': params or {}})
        deadline = time.monotonic() + timeout
        self.connection.settimeout(timeout)
        while time.monotonic() < deadline:
            try:
                message = self.connection.recv_json()
            except socket.timeout:
                continue
            if message.get('id') == message_id:
                if 'error' in message:
                    raise AssertionError(method + ' failed: ' + json.dumps(message['error']))
                return dict(message.get('result', {}))
            self.events.append(message)
        raise TimeoutError('timed out waiting for ' + method)

    def pump_events(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.connection.settimeout(min(0.15, max(0.02, deadline - time.monotonic())))
            try:
                self.events.append(self.connection.recv_json())
            except socket.timeout:
                pass

    def evaluate(self, expression, timeout=10.0):
        result = self.call('Runtime.evaluate', {
            'expression': expression,
            'returnByValue': True,
            'awaitPromise': True,
        }, timeout=timeout)
        if 'exceptionDetails' in result:
            details = result['exceptionDetails']
            exception = details.get('exception', {})
            raise AssertionError(details.get('text', 'evaluation exception') + ': ' +
                                 str(exception.get('description', exception.get('value', ''))))
        return result.get('result', {}).get('value')

    def navigate(self, url):
        self.call('Page.navigate', {'url': url})

    def wait_until(self, expression, timeout=10.0):
        deadline = time.monotonic() + timeout
        last_error = ''
        while time.monotonic() < deadline:
            try:
                value = self.evaluate(expression, timeout=2.0)
                if value:
                    return value
            except Exception as exc:
                last_error = str(exc)
            self.pump_events(0.1)
        raise TimeoutError('condition did not become true: ' + expression +
                           ('; last error ' + last_error if last_error else ''))

    def close(self):
        self.connection.close()


@contextmanager
def headless_chrome():
    chrome = chrome_executable()
    with tempfile.TemporaryDirectory(prefix='cardan-cdp-') as profile:
        command = [
            str(chrome), '--headless=new', '--disable-gpu', '--no-first-run',
            '--no-default-browser-check', '--disable-dev-shm-usage', '--mute-audio',
            '--disable-background-networking', '--disable-component-update', '--disable-sync',
            '--metrics-recording-only', '--deny-permission-prompts',
            '--user-data-dir=' + profile, '--remote-debugging-port=0', 'about:blank',
        ]
        proc = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        session = None
        try:
            port_file = Path(profile) / 'DevToolsActivePort'
            deadline = time.monotonic() + 8.0
            while not port_file.is_file() and time.monotonic() < deadline:
                if proc.poll() is not None:
                    raise AssertionError('Chrome exited before opening DevTools')
                time.sleep(0.05)
            if not port_file.is_file():
                raise AssertionError('Chrome did not write DevToolsActivePort')
            port = port_file.read_text(encoding='utf-8').splitlines()[0].strip()
            endpoint = 'http://127.0.0.1:' + port + '/json/list'
            targets = None
            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline:
                try:
                    targets = json.loads(urllib.request.urlopen(endpoint, timeout=1).read().decode('utf-8'))
                    break
                except Exception:
                    time.sleep(0.05)
            if targets is None:
                raise AssertionError('Chrome DevTools target list unavailable')
            pages = [target for target in targets if target.get('type') == 'page']
            if not pages:
                raise AssertionError('Chrome page target unavailable')
            session = CDPSession(pages[0]['webSocketDebuggerUrl'])
            session.call('Runtime.enable')
            session.call('Page.enable')
            session.call('Log.enable')
            session.call('Network.enable')
            yield session
        finally:
            if session is not None:
                try:
                    session.close()
                except Exception:
                    pass
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=4)


def browser_error_messages(events):
    errors = []
    for event in events:
        method = event.get('method')
        params = event.get('params', {})
        if method == 'Runtime.exceptionThrown':
            details = params.get('exceptionDetails', {})
            exception = details.get('exception', {})
            errors.append(details.get('text', 'exception') + ' ' +
                          str(exception.get('description', exception.get('value', ''))))
        elif method == 'Runtime.consoleAPICalled' and params.get('type') in ('error', 'assert'):
            parts = []
            for argument in params.get('args', []):
                parts.append(str(argument.get('value', argument.get('description', ''))))
            errors.append('console ' + str(params.get('type')) + ': ' + ' '.join(parts))
        elif method == 'Log.entryAdded':
            entry = params.get('entry', {})
            if entry.get('level') == 'error':
                errors.append(str(entry.get('source', 'log')) + ': ' + str(entry.get('text', '')))
    return errors


def external_network_requests(events):
    external = []
    for event in events:
        if event.get('method') != 'Network.requestWillBeSent':
            continue
        url = event.get('params', {}).get('request', {}).get('url', '')
        parsed = urllib.parse.urlparse(url)
        if parsed.scheme in ('http', 'https') and parsed.hostname not in ('127.0.0.1', 'localhost'):
            external.append(url)
    return external


def self_intersection_count(points):
    count = 0
    examples = []
    total = len(points)
    for first in range(total):
        a1 = points[first]
        a2 = points[(first + 1) % total]
        for second in range(first + 1, total):
            if second == first or second == (first + 1) % total:
                continue
            if first == (second + 1) % total or (first == 0 and second == total - 1):
                continue
            b1 = points[second]
            b2 = points[(second + 1) % total]
            if gen.segments_intersect_open(a1, a2, b1, b2):
                count += 1
                if len(examples) < 4:
                    examples.append((first, second))
    return count, examples


# ---------------------------------------------------------------------------
# Exact math tests
# ---------------------------------------------------------------------------


class ExactMathTests(unittest.TestCase):
    def test_pitch_point_straight_line_deviation_below_1e_minus_12_mm(self):
        config = gen.make_config()
        r = config['planet_pitch_radius_mm']
        worst = 0.0
        samples = 4096
        for index in range(samples):
            theta = TAU * index / samples
            point = gen.assemble_pitch_point(theta, config)
            expected_x = 2.0 * r * math.cos(theta)
            worst = max(worst, abs(point[0] - expected_x), abs(point[1]))
        # Include nonuniform deterministic angles that are not exact degree steps.
        for index in range(257):
            theta = 0.017 + index * math.sqrt(2.0) * 0.0314159
            point = gen.assemble_pitch_point(theta, config)
            expected_x = 2.0 * r * math.cos(theta)
            worst = max(worst, abs(point[0] - expected_x), abs(point[1]))
        self.assertLess(worst, 1.0e-12)
        self.assertEqual(0.0, worst)  # the current IEEE-754 evaluation is exactly zero

    def test_general_trochoids_are_exact_ellipses(self):
        config = gen.make_config()
        r = config['planet_pitch_radius_mm']
        for ratio in (0.62, 1.0, 1.30):
            d = ratio * r
            semi_x2 = (r + d) * (r + d)
            semi_y2 = (r - d) * (r - d)
            worst = 0.0
            for index in range(720):
                theta = TAU * index / 720
                x, y = gen.tusi_point(theta, d, config)
                if ratio == 1.0:
                    residual = abs(y)
                else:
                    residual = abs(x * x / semi_x2 + y * y / semi_y2 - 1.0)
                worst = max(worst, residual)
            self.assertLess(worst, 1.0e-12)

    def test_geometric_ratio_and_kinematic_sign(self):
        config = gen.make_config()
        self.assertEqual(32, config['ring_teeth'])
        self.assertEqual(16, config['planet_teeth'])
        self.assertAlmostEqual(2.0, config['ring_pitch_radius_mm'] / config['planet_pitch_radius_mm'], places=15)
        self.assertAlmostEqual(config['planet_pitch_radius_mm'], config['orbit_radius_mm'], places=15)
        audit = gen.tooth_collision_audit(config, poses=8)
        self.assertEqual(-1.0, audit['planet_spin_per_crank_rad'])

    def test_tooth_contours_are_simple_and_pointer_is_supported(self):
        config = gen.make_config()
        planet, _planet_angles, _planet_dims = gen.planet_outline(config)
        ring, _ring_angles, _ring_dims = gen.phased_ring_outline(config)
        for name, loop in (('planet', planet), ('ring', ring)):
            count, examples = self_intersection_count(loop)
            self.assertEqual(0, count, name + ' self-intersections: ' + repr(examples))
            signed_area = 0.0
            for index, point in enumerate(loop):
                following = loop[(index + 1) % len(loop)]
                signed_area += point[0] * following[1] - following[0] * point[1]
            self.assertGreater(signed_area, 0.0, name + ' contour orientation/area')
        pitch_point = (config['planet_pitch_radius_mm'], 0.0)
        self.assertTrue(gen.point_in_polygon(pitch_point, planet))

    def test_parameter_validation_enforces_exact_two_to_one_family(self):
        valid = gen.make_config(module_mm=3.5, backlash_mm=0.5, ring_teeth=40, planet_teeth=20)
        self.assertEqual(40, valid['ring_teeth'])
        with self.assertRaises(ValueError):
            gen.make_config(ring_teeth=31, planet_teeth=16)
        with self.assertRaises(ValueError):
            gen.make_config(module_mm=0.0)


# ---------------------------------------------------------------------------
# Collision and clearance audit tests
# ---------------------------------------------------------------------------


class CollisionAuditTests(unittest.TestCase):
    def test_360_pose_collision_and_fdm_clearance_audit(self):
        audit = gen.full_audit(gen.make_config(), poses=360)
        tooth = audit['tooth_interference']
        fits = audit['fits']
        self.assertEqual(360, tooth['poses_checked'])
        self.assertEqual(1.0, tooth['angle_step_deg'])
        self.assertEqual(0, tooth['collision_count'])
        self.assertEqual([], tooth['collisions'])
        self.assertEqual(0, audit['rigid_body_collision_count'])
        self.assertGreaterEqual(audit['minimum_tooth_clearance_mm'], 0.25)
        self.assertGreaterEqual(audit['minimum_axle_radial_clearance_mm'], 0.25)
        self.assertGreaterEqual(audit['minimum_fdm_clearance_mm'], 0.25)
        self.assertAlmostEqual(0.460079296, audit['minimum_tooth_clearance_mm'], places=12)
        self.assertAlmostEqual(0.29896043763450475, audit['minimum_axle_radial_clearance_mm'], places=12)
        self.assertEqual(16, tooth['worst_clearance_pose_index'])
        self.assertEqual([16, 74, 106, 164, 196, 254, 286, 344], tooth['minimum_clearance_pose_indices'])
        self.assertLess(tooth['maximum_pose_boundary_clearance_mm'], tooth['clearance_search_radius_mm'])
        self.assertTrue(fits['center_post']['invariant_under_crank_rotation'])
        self.assertTrue(fits['planet_axle']['invariant_under_crank_rotation'])
        self.assertGreaterEqual(fits['axial_separations']['center_post_to_planet_bottom_mm'], 0.25)
        self.assertEqual(0.0, fits['intentional_bearing_contacts']['crank_support_collar_to_planet_bottom_gap_mm'])

    def test_rigid_body_pose_audit_explicitly_covers_clearance_pairs(self):
        audit = gen.full_audit(gen.make_config(), poses=360)
        pose_audit = audit['rigid_body_pose_audit']
        self.assertEqual(360, pose_audit['poses_checked'])
        self.assertEqual(0, pose_audit['collision_count'])
        pairs = pose_audit['minimum_clearance_by_pair_mm']
        for key in (
            'ring_planet_tooth_boundaries_mm',
            'center_post_to_crank_bore_radial_mm',
            'crank_planet_pin_to_planet_bore_radial_mm',
            'center_post_to_planet_bottom_axial_mm',
            'planet_top_and_pointer_above_ring_top_axial_mm',
            'crank_outer_to_ring_tooth_tip_horizontal_mm',
        ):
            self.assertIn(key, pairs)
            self.assertGreaterEqual(pairs[key], 0.25, key)
        self.assertAlmostEqual(0.29896043763450475,
                               pose_audit['minimum_clearance_across_all_checked_pairs_mm'], places=12)

    def test_nominal_assembly_z_stack_is_mechanically_consistent(self):
        self.assertEqual(10.6, gen.PLANET_BOTTOM_ASSEMBLY_Z_MM)
        collar_top = gen.CRANK_TOP_ASSEMBLY_Z_MM + gen.CRANK_PLANET_COLLAR_PROTRUSION_MM
        self.assertAlmostEqual(gen.PLANET_BOTTOM_ASSEMBLY_Z_MM, collar_top, places=12)
        self.assertGreaterEqual(gen.PLANET_BOTTOM_ASSEMBLY_Z_MM - gen.CENTER_POST_TOP_ASSEMBLY_Z_MM, 0.25)
        self.assertGreaterEqual(gen.PLANET_TOP_ASSEMBLY_Z_MM - gen.RING_TOP_ASSEMBLY_Z_MM, 0.25)
        tooth_overlap = min(gen.PLANET_TOP_ASSEMBLY_Z_MM, gen.RING_TOP_ASSEMBLY_Z_MM) - max(
            gen.PLANET_BOTTOM_ASSEMBLY_Z_MM, gen.RING_BOTTOM_ASSEMBLY_Z_MM
        )
        self.assertGreater(tooth_overlap, 5.0)

    def test_collision_audit_positive_control_is_not_vacuous(self):
        inflated = gen.tooth_collision_audit(gen.make_config(), poses=12, planet_scale=1.05)
        self.assertEqual(12, inflated['poses_checked'])
        self.assertGreater(inflated['collision_count'], 0)
        self.assertEqual(0.0, inflated['minimum_tooth_boundary_clearance_mm'])
        self.assertTrue(inflated['collisions'][0]['boundary_crossing'])

    def test_nominal_geometry_has_safe_margin_but_sensitive_geometry(self):
        slightly_inflated = gen.tooth_collision_audit(gen.make_config(), poses=24, planet_scale=1.02)
        self.assertEqual(0, slightly_inflated['collision_count'])
        self.assertLess(slightly_inflated['minimum_tooth_boundary_clearance_mm'], 0.30)
        self.assertGreater(slightly_inflated['minimum_tooth_boundary_clearance_mm'], 0.25)


# ---------------------------------------------------------------------------
# STL and manifest tests
# ---------------------------------------------------------------------------


class STLArtifactTests(unittest.TestCase):
    def test_printable_raw_stls_are_single_shell(self):
        for path in sorted((CAD / 'stl').glob('*.stl')):
            with self.subTest(filename=path.name):
                triangles = read_binary_stl(path)['triangles']
                self.assertEqual(1, connected_shells(triangles))

    def test_printable_raw_stls_have_zero_plane_clipped_overhang(self):
        for path in sorted((CAD / 'stl').glob('*.stl')):
            with self.subTest(filename=path.name):
                triangles = read_binary_stl(path)['triangles']
                self.assertEqual(0.0, sum(elevated_overhang_area(t['vertices']) for t in triangles))
                bed = [t for t in triangles if all(v[2] == 0.0 for v in t['vertices'])]
                self.assertGreater(sum(triangle_area(t['vertices']) for t in bed), 0.0)
                self.assertEqual(0.0, min(v[2] for t in triangles for v in t['vertices']))

    def test_overhang_clipping_detects_low_centroid_faces(self):
        triangle = [(0.0, 0.0, 0.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.35)]
        self.assertLess(sum(p[2] for p in triangle) / 3.0, 0.25)
        self.assertAlmostEqual(math.sqrt(1.1225) * 2.0 / 49.0,
                               elevated_overhang_area(triangle), places=14)
        for rise, unsafe in ((0.0, True), (0.999999, True), (1.0, False), (1.000001, False)):
            triangle = [(0.0, 0.0, 1.0), (0.0, 1.0, 1.0), (1.0, 0.0, 1.0 + rise)]
            self.assertEqual(unsafe, elevated_overhang_area(triangle) > 0.0)
        self.assertEqual(0.0, elevated_overhang_area([(0, 0, 0.25), (0, 1, 0.25), (1, 0, 0.25)]))
        self.assertEqual(0.0, elevated_overhang_area([(0, 0, 1), (0, 1, 1), (0, 0, 2)]))

    def test_binary_stls_are_watertight_positive_nondegenerate_and_fit_bed(self):
        expected = {
            'cardan_ring_32t.stl': (4608, 230484),
            'cardan_planet_16t_pointer.stl': (2594, 129784),
            'cardan_crank_arm.stl': (2114, 105784),
            'cardan_baseplate.stl': (1952, 97684),
        }
        for filename, (triangle_count, byte_count) in expected.items():
            path = CAD / 'stl' / filename
            self.assertTrue(path.is_file(), filename + ' missing')
            mesh = read_binary_stl(path)
            self.assertEqual(triangle_count, mesh['count'], filename)
            self.assertEqual(byte_count, len(mesh['data']), filename)
            edges = edge_report(mesh['triangles'])
            self.assertEqual([], edges['bad_undirected'], filename + ' is not watertight')
            self.assertEqual([], edges['bad_directed'], filename + ' has inconsistent directed edges')
            metrics = mesh_metrics(mesh)
            self.assertGreater(metrics['volume'], 0.0, filename)
            self.assertGreater(metrics['min_area'], 1.0e-6, filename + ' has a degenerate triangle')
            self.assertEqual(0, metrics['bad_normals'], filename + ' has invalid unit normals')
            self.assertEqual(0, metrics['nonzero_attributes'], filename)
            self.assertGreaterEqual(metrics['min_z'], -1.0e-6, filename + ' dips below bed')
            self.assertLessEqual(metrics['span_x'], 180.0, filename + ' exceeds x bed envelope')
            self.assertLessEqual(metrics['span_y'], 180.0, filename + ' exceeds y bed envelope')

    def test_manifest_hashes_metrics_and_honesty_match_files(self):
        manifest_path = CAD / 'dimensions.json'
        self.assertTrue(manifest_path.is_file())
        manifest = json.loads(manifest_path.read_text(encoding='ascii'))
        self.assertEqual('cardangearlab.dimensions.v1', manifest['schema'])
        self.assertFalse(manifest['honesty']['physical_print_claim'])
        self.assertFalse(manifest['honesty']['physical_measurement_claim'])
        self.assertFalse(manifest['honesty']['contest_submission_claim'])
        self.assertEqual(0, manifest['collision_and_clearance_audit']['rigid_body_collision_count'])
        self.assertEqual(360, manifest['collision_and_clearance_audit']['tooth_interference']['poses_checked'])
        for part in ('ring', 'planet', 'crank', 'base'):
            stl = manifest['parts'][part]['stl']
            path = CAD / 'stl' / Path(stl['file']).name
            self.assertTrue(path.is_file(), part)
            data = path.read_bytes()
            self.assertEqual(stl['bytes'], len(data), part)
            self.assertEqual(stl['sha256'], hashlib.sha256(data).hexdigest(), part)
            self.assertGreater(stl['signed_volume_mm3'], 0.0, part)
            self.assertLessEqual(stl['bounds']['span_x_mm'], 180.0, part)
            self.assertLessEqual(stl['bounds']['span_y_mm'], 180.0, part)

    def test_generator_regeneration_is_deterministic(self):
        with tempfile.TemporaryDirectory(prefix='cardan-regen-') as temporary:
            output = Path(temporary) / 'stl'
            metadata_path = Path(temporary) / 'dimensions.json'
            result = gen.generate(output_dir=output, metadata_path=metadata_path,
                                  config=gen.make_config(), poses=360, quiet=True)
            self.assertEqual(0, result['audit']['rigid_body_collision_count'])
            for part in ('ring', 'planet', 'crank', 'base'):
                filename = Path(result['stl'][part]['file']).name
                regenerated = (output / filename).read_bytes()
                committed = (CAD / 'stl' / filename).read_bytes()
                self.assertEqual(hashlib.sha256(committed).hexdigest(), hashlib.sha256(regenerated).hexdigest(), part)
            committed_manifest = (CAD / 'dimensions.json').read_bytes()
            regenerated_manifest = metadata_path.read_bytes()
            self.assertEqual(
                hashlib.sha256(committed_manifest).hexdigest(),
                hashlib.sha256(regenerated_manifest).hexdigest(),
                'dimensions.json is not byte deterministic',
            )


# ---------------------------------------------------------------------------
# Offline HTML studio tests
# ---------------------------------------------------------------------------


class OfflineStudioTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.text = INDEX.read_text(encoding='utf-8')

    def test_single_file_has_no_external_runtime_dependencies(self):
        text = self.text
        link_tags = re.findall(r'<link\b[^>]*>', text, flags=re.IGNORECASE)
        self.assertEqual(1, len(link_tags))
        self.assertIn('rel="canonical"', link_tags[0])
        self.assertIn('href="https://aariv.xyz/cardan-gear-lab/"', link_tags[0])
        without_canonical = re.sub(r'<link\b[^>]*rel=["\']canonical["\'][^>]*>\s*', '', text, flags=re.IGNORECASE)
        self.assertNotRegex(text, r'<script[^>]+src\s*=')
        self.assertNotRegex(without_canonical, r'<link[^>]+href\s*=')
        self.assertNotRegex(text, r'<img[^>]+src\s*=')
        self.assertNotRegex(text, r'<iframe\b')
        self.assertNotRegex(without_canonical, r'(?:src|href)\s*=\s*["\']https?://')
        self.assertNotIn('cdn.', text.lower())
        self.assertNotIn('XMLHttpRequest', text)
        self.assertNotIn('fetch(', text)
        self.assertEqual(1, len(re.findall(r'<script>\s*\(function \(\)', text)))

    def test_required_controls_math_demo_cancel_replay_and_svg_export_exist(self):
        text = self.text
        for element_id in (
            'stage', 'angle-control', 'speed-control', 'offset-control', 'judge-demo',
            'cancel-demo', 'demo-progress', 'demo-countdown', 'demo-status', 'export-svg',
            'runtime-probe', 'show-interior', 'show-exterior', 'show-pitch'
        ):
            self.assertIn('id="' + element_id + '"', text)
        self.assertIn('var DEMO_DURATION_MS = 30000;', text)
        self.assertIn('function startJudgeDemo()', text)
        self.assertIn('function cancelJudgeDemo()', text)
        self.assertIn('Replay 30 s judge demo', text)
        self.assertIn('function buildSvg()', text)
        self.assertIn('new Blob([svg]', text)
        self.assertIn('cardan-tusi-couple-snapshot.svg', text)
        self.assertIn('spin = -theta', text)
        self.assertIn('(MODEL.r + markerRadius) * Math.cos(theta)', text)
        self.assertIn('(MODEL.r - markerRadius) * Math.sin(theta)', text)
        self.assertIn('x = 2r cos(theta), y = 0', text)
        self.assertIn('straightLineAudit', text)
        self.assertIn('prefers-reduced-motion: reduce', text)
        self.assertIn('playing: !reducedMotionQuery.matches', text)
        self.assertIn('probeData.reducedMotion', text)

    def test_headless_chrome_runtime_math_svg_and_demo_cancel(self):
        with headless_chrome() as session:
            session.navigate(INDEX.as_uri())
            session.wait_until('window.cardanDebug && window.cardanDebug.version')
            deviation = session.evaluate('window.cardanDebug.straightLineAudit(1440)')
            self.assertIsNotNone(deviation)
            self.assertLess(float(deviation), 1.0e-12)
            svg_length = session.evaluate('window.cardanDebug.buildSvg().length')
            self.assertGreater(int(svg_length), 1500)
            probe_text = session.evaluate('document.getElementById("runtime-probe").textContent')
            probe = json.loads(probe_text)
            self.assertTrue(probe['ready'])
            self.assertEqual(30000, probe['demoDurationMs'])
            self.assertEqual(0, probe['externalScriptCount'])
            self.assertTrue(probe['canvasPresent'])
            self.assertTrue(probe['controlsPresent'])

            session.evaluate('window.cardanDebug.startJudgeDemo(); undefined')
            session.pump_events(0.25)
            running = session.evaluate('window.cardanDebug.demoState()')
            self.assertTrue(running['running'])
            self.assertTrue(running['startDisabled'])
            self.assertFalse(running['cancelDisabled'])
            session.evaluate('window.cardanDebug.cancelJudgeDemo(); undefined')
            cancelled = session.evaluate('window.cardanDebug.demoState()')
            self.assertFalse(cancelled['running'])
            self.assertFalse(cancelled['startDisabled'])
            self.assertTrue(cancelled['cancelDisabled'])
            self.assertIn('Replay', cancelled['startText'])
            self.assertIn('Cancelled', cancelled['status'])

            errors = browser_error_messages(session.events)
            external = external_network_requests(session.events)
            self.assertEqual([], errors)
            self.assertEqual([], external)


# ---------------------------------------------------------------------------
# Documentation, OpenSCAD, and repository hygiene tests
# ---------------------------------------------------------------------------


class DocumentationHygieneTests(unittest.TestCase):
    def test_documentation_is_honest_and_contains_no_hardcoded_local_paths_or_pii(self):
        documents = [
            ROOT / 'README.md',
            ROOT / 'INSTRUCTABLES_WORKSHEET.md',
        ]
        forbidden_assertions = [
            r'I printed the parts successfully',
            r'we printed the parts successfully',
            r'the printed mechanism works',
            r'I assembled the printed mechanism',
            r'photograph of the printed mechanism shows',
            r'measured clearance was\s+[0-9]',
            r'print test succeeded',
            r'entry was submitted',
            r'submitted to Instructables',
        ]
        for path in documents:
            text = path.read_text(encoding='utf-8')
            self.assertIn('CAD-render-only', text, path.name)
            self.assertNotRegex(text, r'/(?:Users|home)/[^\s)`]+', path.name)
            self.assertNotRegex(text, r'\b[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}\b', path.name)
            self.assertNotRegex(text, r'\b\d{3}[-. ]\d{3}[-. ]\d{4}\b', path.name)
            for pattern in forbidden_assertions:
                self.assertNotRegex(text, pattern, path.name + ': ' + pattern)
        readme = documents[0].read_text(encoding='utf-8')
        worksheet = documents[1].read_text(encoding='utf-8')
        self.assertIn('does **not** claim', readme)
        self.assertIn('No physical print', worksheet)
        self.assertIn('January 25, 2027', readme)
        self.assertIn('January 25, 2027', worksheet)
        self.assertNotIn('local-only', readme.lower())

    def test_openscad_reference_is_local_honest_and_dimensional(self):
        path = CAD / 'cardan_gear_reference.scad'
        self.assertTrue(path.is_file())
        text = path.read_text(encoding='utf-8')
        self.assertIn('not the generator of record', text)
        self.assertIn('ring_teeth = 32;', text)
        self.assertIn('planet_teeth = 16;', text)
        self.assertIn('theta = 35;', text)
        self.assertIn('rotate([0, 0, -theta])', text)
        self.assertIn('pointer', text)
        self.assertNotRegex(text, r'^\s*(?:include|use)\s*<', text)
        self.assertNotRegex(text, r'/(?:Users|home)/[^\s)`]+', text)

    def test_no_project_file_contains_hardcoded_workspace_paths(self):
        checked_suffixes = {'.py', '.html', '.md', '.scad', '.json'}
        for path in ROOT.rglob('*'):
            if not path.is_file() or path.suffix not in checked_suffixes or '.git' in path.parts:
                continue
            text = path.read_text(encoding='utf-8', errors='ignore')
            users_prefix = '/' + 'Users' + '/'
            home_prefix = '/' + 'home' + '/'
            self.assertNotIn(users_prefix, text, str(path.relative_to(ROOT)))
            self.assertNotIn(home_prefix, text, str(path.relative_to(ROOT)))

    def test_repository_does_not_contain_dependency_or_secret_files(self):
        forbidden_names = {'package.json', 'package-lock.json', 'node_modules', '.env', '.env.local'}
        present = {path.name for path in ROOT.rglob('*') if '.git' not in path.parts}
        self.assertEqual(set(), forbidden_names.intersection(present))


if __name__ == '__main__':
    unittest.main()
