"""Arm, bucket and container geometry for the CAC rover, kept free of ROS so it can be unit tested.

Everything is computed from the EXPANDED URDF (urdf/rover.urdf.xacro), so the checks
always match the model Gazebo runs:
  RobotGeometry     forward kinematics of every link, collision-shape sampling, contact
                    checks between the moving parts (arm, rear gate, push plate) and the
                    rest of the rover, and the container interior.
  BucketRetention   how much sand the open bucket can hold at a pose: the interior is
                    sampled in 5 mm cells and the sand's free surface may tilt up to the
                    angle of repose; sand below the lowest open-face point stays.
  check_path        dense check of a joint-space waypoint path (linear interpolation, the
                    motion the mission streams): contacts, ground, and payload retention.

Frames: base_footprint (x forward, y left, z up), metres, radians. Gazebo does not
self-collide the links of one model, so a contact found here would NOT be stopped by
physics: the part would pass through. These checks are what keep the poses honest
(test/test_arm_sweep.py, and the mission's runtime monitor).

The retention model is static geometry (no vibration, no granular flow); the angle of
repose (30 deg) is an ASSUMPTION for loose dry sand (typically 30-35 deg).
"""
import functools
import math
import os
import subprocess
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np

ARM_JOINTS = ('boom_joint', 'stick_joint', 'bucket_joint')
ARM_LINKS = ('boom_link', 'stick_link', 'bucket_link')
MECH_JOINTS = ('gate_joint', 'pusher_joint')
MECH_LINKS = ('gate_link', 'pusher_link')
MOVERS = ARM_LINKS + MECH_LINKS
# Pairs in contact by design: each arm link hinges on the previous one; the gate hangs
# on the container and closes against the deck edge; the push plate slides on the deck.
ADJACENT = {frozenset(p) for p in (('boom_link', 'arm_mount_link'), ('stick_link', 'boom_link'),
                                   ('bucket_link', 'stick_link'), ('gate_link', 'bin_link'),
                                   ('gate_link', 'base_link'), ('pusher_link', 'base_link'))}
CLEARANCE = 0.01          # m kept between non-adjacent parts
LIP = (0.14, 0.0, -0.035)  # bucket cutting-lip point in bucket_link (urdf/arm.xacro)


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _origin(el):
    o = el.find('origin') if el is not None else None
    T = np.eye(4)
    if o is not None:
        T[:3, :3] = _rpy(*[float(v) for v in o.get('rpy', '0 0 0').split()])
        T[:3, 3] = [float(v) for v in o.get('xyz', '0 0 0').split()]
    return T


def _joint_motion(axis, kind, q):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    T = np.eye(4)
    if kind == 'prismatic':
        T[:3, 3] = a * q
        return T
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T[:3, :3] = np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K
    return T


def default_xacro_path() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('cac_sim'), 'urdf', 'rover.urdf.xacro')
    except Exception:          # source tree (tests run before installing)
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'urdf', 'rover.urdf.xacro')


@functools.lru_cache(maxsize=4)
def expand_xacro(path: str = '') -> str:
    return subprocess.run(['xacro', path or default_xacro_path()], capture_output=True, text=True,
                          check=True).stdout


@dataclass(frozen=True)
class Container:
    x0: float         # interior x range (rear gate inner face .. front wall inner face)
    x1: float
    half_width: float  # interior |y| <= half_width
    floor: float      # interior floor height (the chassis deck)
    rim: float        # wall top height

    @property
    def volume_m3(self) -> float:
        return (self.x1 - self.x0) * 2.0 * self.half_width * (self.rim - self.floor)


class RobotGeometry:

    def __init__(self, urdf_xml: str):
        root = ET.fromstring(urdf_xml)
        self.joints = {j.find('child').get('link'): j for j in root.findall('joint')}
        self.joint_by_name = {j.get('name'): j for j in root.findall('joint')}
        self.limits = {j.get('name'): (float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
                       for j in root.findall('joint') if j.find('limit') is not None
                       and j.get('type') in ('revolute', 'prismatic')}
        self.shapes = {}          # link -> [(T_link_geom, kind, dims, name)]
        self.visual_boxes = {}    # link -> [(T_link_geom, dims)]
        for link in root.findall('link'):
            name = link.get('name')
            for col in link.findall('collision'):
                g = col.find('geometry')
                if g.find('box') is not None:
                    dims = [float(v) for v in g.find('box').get('size').split()]
                    self.shapes.setdefault(name, []).append((_origin(col), 'box', dims, col.get('name') or ''))
                elif g.find('cylinder') is not None:
                    dims = [float(g.find('cylinder').get('radius')), float(g.find('cylinder').get('length'))]
                    self.shapes.setdefault(name, []).append((_origin(col), 'cyl', dims, col.get('name') or ''))
            for vis in link.findall('visual'):
                b = vis.find('geometry/box')
                if b is not None:
                    self.visual_boxes.setdefault(name, []).append(
                        (_origin(vis), [float(v) for v in b.get('size').split()]))
        self.mass = {l.get('name'): float(l.find('inertial/mass').get('value'))
                     for l in root.findall('link') if l.find('inertial') is not None}
        self.com_local = {l.get('name'): _origin(l.find('inertial'))[:3, 3]
                          for l in root.findall('link') if l.find('inertial') is not None}
        self.container = self._container()

    # ------------------------------------------------------------- kinematics

    def T(self, link: str, q: dict, _cache=None) -> np.ndarray:
        """base_footprint <- link at joint values q (joints not in q are at 0)."""
        if link == 'base_footprint':
            return np.eye(4)
        if _cache is not None and link in _cache:
            return _cache[link]
        j = self.joints[link]
        T = self.T(j.find('parent').get('link'), q, _cache) @ _origin(j)
        if j.get('type') in ('revolute', 'continuous', 'prismatic'):
            T = T @ _joint_motion([float(v) for v in j.find('axis').get('xyz').split()], j.get('type'),
                                  q.get(j.get('name'), 0.0))
        if _cache is not None:
            _cache[link] = T
        return T

    def lip(self, q: dict) -> np.ndarray:
        T = self.T('bucket_link', q)
        return T[:3, :3] @ np.array(LIP) + T[:3, 3]

    def points(self, link: str, q: dict, step: float = 0.01, _cache=None) -> np.ndarray:
        """Volume samples (grid incl. faces) of every collision box of `link`, base_footprint frame."""
        out = []
        T = self.T(link, q, _cache)
        for Tg, kind, d, _ in self.shapes.get(link, []):
            if kind != 'box':
                continue
            axes = [np.linspace(-s / 2, s / 2, max(2, int(math.ceil(s / step)) + 1)) for s in d]
            local = np.array(np.meshgrid(*axes, indexing='ij')).reshape(3, -1).T
            TT = T @ Tg
            out.append(local @ TT[:3, :3].T + TT[:3, 3])
        return np.vstack(out) if out else np.zeros((0, 3))

    def _inside(self, link, pts, q, margin, _cache=None) -> np.ndarray:
        hit = np.zeros(len(pts), bool)
        T = self.T(link, q, _cache)
        for Tg, kind, d, _ in self.shapes.get(link, []):
            TT = T @ Tg
            loc = (pts - TT[:3, 3]) @ TT[:3, :3]
            if kind == 'box':
                hit |= np.all(np.abs(loc) <= np.array(d) / 2 + margin, axis=1)
            else:
                r, h = d
                hit |= (np.hypot(loc[:, 0], loc[:, 1]) <= r + margin) & (np.abs(loc[:, 2]) <= h / 2 + margin)
        return hit

    def contacts(self, q: dict, clearance: float = CLEARANCE, step: float = 0.01, movers=MOVERS) -> list:
        """Non-adjacent link pairs closer than `clearance`, for every moving link in `movers`."""
        cache = {}
        movers = [m for m in movers if m in self.shapes]
        out = []
        for a in movers:
            pts = self.points(a, q, step, cache)
            for b in self.shapes:
                if b == a or frozenset((a, b)) in ADJACENT:
                    continue
                if b in movers and movers.index(b) < movers.index(a):
                    continue           # pair already checked from the other side
                if self._inside(b, pts, q, clearance, cache).any():
                    out.append(f'{a}/{b}')
        return out

    def min_z(self, q: dict, links=ARM_LINKS, step: float = 0.01) -> dict:
        cache = {}
        return {l: float(self.points(l, q, step, cache)[:, 2].min()) for l in links}

    def top_z(self, q: dict, step: float = 0.02) -> float:
        cache = {}
        tops = [self.points(link, q, step, cache)[:, 2] for link in self.shapes]
        return max(float(z.max()) for z in tops if len(z))

    def center_of_mass(self, q: dict, extra=()) -> tuple:
        """(total mass, CoG xyz) with optional extra point masses [(kg, xyz)]."""
        cache, m_tot, c = {}, 0.0, np.zeros(3)
        for l, m in self.mass.items():
            T = self.T(l, q, cache)
            c += m * (T[:3, :3] @ self.com_local[l] + T[:3, 3])
            m_tot += m
        for m, p in extra:
            c += m * np.asarray(p)
            m_tot += m
        return m_tot, c / m_tot

    # -------------------------------------------------------------- container

    def _container(self):
        """Interior of the onboard container from its collision panels (closed gate, plate home)."""
        if 'bin_link' not in self.shapes:
            return None
        Tb = self.T('bin_link', {})
        named = {n: (Tb @ Tg, d) for Tg, _, d, n in self.shapes['bin_link']}
        if not {'wall_front', 'wall_left', 'wall_right'} <= set(named):
            return None
        Tf, df = named['wall_front']
        Tl, dl = named['wall_left']
        if 'gate_link' in self.shapes:
            Tg = self.T('gate_link', {}) @ self.shapes['gate_link'][0][0]
            dg = self.shapes['gate_link'][0][2]
            x0 = Tg[0, 3] + dg[0] / 2
        else:
            Tr, dr = named['wall_rear']
            x0 = Tr[0, 3] + dr[0] / 2
        return Container(x0=float(x0), x1=float(Tf[0, 3] - df[0] / 2), half_width=float(Tl[1, 3] - dl[1] / 2),
                         floor=float(Tb[2, 3]), rim=float(Tf[2, 3] + df[2] / 2))


class BucketRetention:
    """Sand the open bucket holds at a pose (static geometry; see the module docstring)."""

    def __init__(self, geom: RobotGeometry, repose_deg: float = 30.0, cell: float = 0.005):
        # interior from the bucket's plates (urdf/arm.xacro visuals): floor, back, two sides;
        # open on top (+z) and front (+x)
        plates = geom.visual_boxes['bucket_link']
        floor = min(plates, key=lambda p: p[1][2])          # thinnest in z
        back = min(plates, key=lambda p: p[1][0])           # thinnest in x
        sides = [p for p in plates if p[1][1] == min(q[1][1] for q in plates)]
        self.x0 = back[0][0, 3] + back[1][0] / 2
        self.x1 = max(s[0][0, 3] + s[1][0] / 2 for s in sides)
        self.z0 = floor[0][2, 3] + floor[1][2] / 2
        self.z1 = max(s[0][2, 3] + s[1][2] / 2 for s in sides)
        self.y1 = min(abs(s[0][1, 3]) - s[1][1] / 2 for s in sides)
        self.repose_deg = repose_deg
        c = cell
        xs = np.arange(self.x0 + c / 2, self.x1, c)
        ys = np.arange(-self.y1 + c / 2, self.y1, c)
        zs = np.arange(self.z0 + c / 2, self.z1, c)
        self.cells = np.array(np.meshgrid(xs, ys, zs, indexing='ij')).reshape(3, -1).T
        self.cell_volume = c ** 3
        f = 0.01
        xs, ys, zs = (np.arange(a, b + 1e-9, f)
                      for a, b in ((self.x0, self.x1), (-self.y1, self.y1), (self.z0, self.z1)))
        top = [[x, y, self.z1] for x in xs for y in ys]
        front = [[self.x1, y, z] for y in ys for z in zs]
        self.open_faces = np.array(top + front)
        normals = [np.array([0.0, 0.0, 1.0])]
        for tilt in np.radians(np.arange(5.0, repose_deg + 1e-9, 5.0)):
            for az in np.radians(np.arange(0.0, 360.0, 15.0)):
                normals.append(np.array([math.sin(tilt) * math.cos(az), math.sin(tilt) * math.sin(az), math.cos(tilt)]))
        self.normals = np.array(normals)

    @property
    def struck_volume_m3(self) -> float:
        return (self.x1 - self.x0) * 2 * self.y1 * (self.z1 - self.z0)

    def capacity(self, T: np.ndarray) -> float:
        """m^3 held with bucket_link at pose T (base_footprint <- bucket_link)."""
        R, t = T[:3, :3], T[:3, 3]
        cw = self.cells @ R.T + t
        ow = self.open_faces @ R.T + t
        level = (ow @ self.normals.T).min(0)              # free surface through the lowest open point
        return float(((cw @ self.normals.T) <= level + 1e-12).sum(0).max() * self.cell_volume)

    def open_points(self, T: np.ndarray) -> np.ndarray:
        return self.open_faces @ T[:3, :3].T + T[:3, 3]

    def releases_into(self, T: np.ndarray, c: Container, inset: float = 0.01) -> bool:
        """True when everything leaving the bucket falls straight into the container: every
        open-face point lies over the interior (inset) and above the rim."""
        if c is None:
            return False
        ow = self.open_points(T)
        return bool(np.all((ow[:, 0] > c.x0 + inset) & (ow[:, 0] < c.x1 - inset)
                           & (np.abs(ow[:, 1]) < c.half_width - inset)) and ow[:, 2].min() > c.rim + inset)


# ------------------------------------------------------------------- paths

def interpolate(a, b, max_step: float) -> list:
    """Joint-space samples from a (excluded) to b (included), every joint moving in step
    (all arrive together), no joint moving more than max_step between samples."""
    n = max(1, int(math.ceil(max(abs(y - x) for x, y in zip(a, b)) / max_step)))
    return [tuple(x + (y - x) * k / n for x, y in zip(a, b)) for k in range(1, n + 1)]


@dataclass
class PathReport:
    samples: int = 0
    contacts: list = field(default_factory=list)      # [(q, ['a/b', ...])]
    ground: list = field(default_factory=list)        # [(q, link, z)]
    spills: list = field(default_factory=list)        # [(q, held_m3)]
    min_hold_m3: float = float('inf')                 # least held while not over the container
    min_ground_z: float = float('inf')

    @property
    def ok(self) -> bool:
        return not (self.contacts or self.ground or self.spills)


def check_path(geom: RobotGeometry, waypoints, bucket: BucketRetention = None, load_m3: float = 0.0,
               dig_segments=(), max_dq: float = 0.01, step: float = 0.01, clearance: float = CLEARANCE,
               ground_clearance: float = 0.02, dig_depth: float = 0.03, extra_q=None) -> PathReport:
    """Check the linear joint-space path through `waypoints` (tuples in ARM_JOINTS order).

    Every sample (no joint moves more than max_dq between samples; arm volume sampled every
    `step` m) must keep `clearance` from every non-adjacent rover part, keep the arm
    ground_clearance above the sand (the bucket may be dig_depth into it on segments whose
    index is in dig_segments), and -- when load_m3 > 0 -- hold at least load_m3 unless the
    bucket releases straight into the container. extra_q: other joint values (gate, plate)."""
    rep = PathReport()
    samples = [(tuple(waypoints[0]), 0)]
    for k, (a, b) in enumerate(zip(waypoints, waypoints[1:])):
        samples += [(s, k) for s in interpolate(a, b, max_dq)]
    for q3, k in samples:
        q = dict(zip(ARM_JOINTS, q3), **(extra_q or {}))
        rep.samples += 1
        hit = geom.contacts(q, clearance, step, movers=ARM_LINKS)
        if hit:
            rep.contacts.append((q3, hit))
        for link, z in geom.min_z(q, step=step).items():
            allowed = -dig_depth if (link == 'bucket_link' and k in dig_segments) else ground_clearance
            rep.min_ground_z = min(rep.min_ground_z, z)
            if z < allowed - 1e-9:
                rep.ground.append((q3, link, round(z, 4)))
        if load_m3 > 0 and bucket is not None:
            T = geom.T('bucket_link', q)
            if not bucket.releases_into(T, geom.container):
                held = bucket.capacity(T)
                rep.min_hold_m3 = min(rep.min_hold_m3, held)
                if held < load_m3 - 1e-12:
                    rep.spills.append((q3, held))
    return rep


@functools.lru_cache(maxsize=2)
def load(path: str = '') -> tuple:
    """(RobotGeometry, BucketRetention) for the installed (or given) rover xacro; cached."""
    geom = RobotGeometry(expand_xacro(path))
    return geom, BucketRetention(geom)
