"""Gravity torque models for J2 (the STM32 torque-sensing joint).

Two models, both pure Python (no numpy, no KDL), so they run anywhere:

1. UrdfModel: reads a URDF (already expanded by xacro) and computes, for every
   revolute joint, the torque the motor must apply to hold the arm still
   against gravity (tau_g). Uses each link's <inertial> mass and centre of mass.
   Only as good as the URDF masses: the AR3 URDF still has the AR4 MK1 values
   [cần kiểm chứng], which do not include the stepper motors properly.

2. J2Gravity (closed form, same form as the STM32 firmware, spec 3.2):

       g = A2 cos(q2 + P2) + A3 cos(q2 + s3*q3 + P3)
           [+ A5 cos(q2 + s3*q3 + s5*q5 + P5)] [+ C0]

   q in the FIRMWARE frame. The firmware itself has only the A2/P2/A3/P3 terms
   with s3 = +1. A5 (wrist J5), s3 = -1 and C0 are extensions used here to check
   whether the firmware form is good enough for the real arm.

   For a planar arm whose J2, J3 (and J5) axes are parallel and horizontal,
   this form is EXACT: A*cos(angle + P) is the first moment (mass x COM
   distance x g) of everything beyond that joint. J1 (vertical axis) and J6
   change it only through the small off-axis part of the wrist/tool COM.

fit_j2_gravity() identifies the parameters by linear least squares from static
samples (pose held still, tau_m averaged), see identify_gravity.py.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

G0 = 9.80665
GRAVITY = (0.0, 0.0, -G0)  # world frame, z up (URDF convention)

Vec = Tuple[float, float, float]
Mat = List[List[float]]  # 4x4 homogeneous


# ---------------------------------------------------------------- small linear algebra
def _matmul(a: Mat, b: Mat) -> Mat:
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _apply(t: Mat, p: Sequence[float]) -> Vec:
    return tuple(t[i][0] * p[0] + t[i][1] * p[1] + t[i][2] * p[2] + t[i][3] for i in range(3))


def _rot_apply(t: Mat, v: Sequence[float]) -> Vec:
    return tuple(t[i][0] * v[0] + t[i][1] * v[1] + t[i][2] * v[2] for i in range(3))


def _cross(a: Sequence[float], b: Sequence[float]) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _identity() -> Mat:
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def _origin(xyz: Sequence[float], rpy: Sequence[float]) -> Mat:
    """URDF origin: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
        [-sp, cp * sr, cp * cr, xyz[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _axis_angle(axis: Sequence[float], q: float) -> Mat:
    n = math.sqrt(_dot(axis, axis)) or 1.0
    x, y, z = (a / n for a in axis)
    c, s = math.cos(q), math.sin(q)
    C = 1.0 - c
    return [
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s, 0.0],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s, 0.0],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def solve_least_squares(rows: List[List[float]], y: List[float],
                        weights: Optional[List[float]] = None) -> Tuple[List[float], List[float]]:
    """Solve min ||W(Ax - y)|| via normal equations (n <= ~10 columns).

    Returns (x, pivots). A pivot near 0 means that column is not identifiable
    from the data (e.g. J3 was never moved, so A3 cannot be told apart from A2).
    """
    n = len(rows[0])
    w = weights or [1.0] * len(rows)
    ata = [[0.0] * n for _ in range(n)]
    aty = [0.0] * n
    for r, yi, wi in zip(rows, y, w):
        for i in range(n):
            aty[i] += wi * r[i] * yi
            for j in range(n):
                ata[i][j] += wi * r[i] * r[j]
    # Gauss-Jordan with partial pivoting
    m = [row[:] + [b] for row, b in zip(ata, aty)]
    pivots = []
    scale = max(abs(m[i][i]) for i in range(n)) or 1.0
    for c in range(n):
        p = max(range(c, n), key=lambda k: abs(m[k][c]))
        m[c], m[p] = m[p], m[c]
        piv = m[c][c]
        pivots.append(abs(piv) / scale)
        if abs(piv) < 1e-12 * scale:
            raise ValueError(f'least squares: column {c} not identifiable (singular)')
        for k in range(n):
            if k != c:
                f = m[k][c] / piv
                for j in range(c, n + 1):
                    m[k][j] -= f * m[c][j]
    return [m[i][n] / m[i][i] for i in range(n)], pivots


# ---------------------------------------------------------------- URDF model
@dataclass
class _Link:
    name: str
    mass: float = 0.0
    com: Vec = (0.0, 0.0, 0.0)  # in link frame


@dataclass
class _Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: Mat
    axis: Vec = (1.0, 0.0, 0.0)


@dataclass
class PointMass:
    """Extra mass (tool, gripper, payload) attached to a link, COM in that link's frame."""
    link: str
    mass: float
    xyz: Vec = (0.0, 0.0, 0.0)


def _floats(text: Optional[str], default: Vec) -> Vec:
    if not text:
        return default
    v = [float(s) for s in text.split()]
    return (v[0], v[1], v[2])


class UrdfModel:
    """Kinematic tree + link masses from a URDF, for static gravity torques."""

    def __init__(self, links: Dict[str, _Link], joints: List[_Joint]):
        self.links = links
        self.joints = {j.name: j for j in joints}
        self._children: Dict[str, List[_Joint]] = {}
        for j in joints:
            self._children.setdefault(j.parent, []).append(j)
        childs = {j.child for j in joints}
        roots = [n for n in links if n not in childs]
        if len(roots) != 1:
            raise ValueError(f'URDF must have exactly one root link, found {roots}')
        self.root = roots[0]

    @classmethod
    def from_string(cls, xml: str) -> 'UrdfModel':
        root = ET.fromstring(xml)
        links: Dict[str, _Link] = {}
        for el in root.findall('link'):
            lk = _Link(el.get('name'))
            inert = el.find('inertial')
            if inert is not None:
                m = inert.find('mass')
                lk.mass = float(m.get('value')) if m is not None else 0.0
                o = inert.find('origin')
                lk.com = _floats(o.get('xyz') if o is not None else None, (0.0, 0.0, 0.0))
            links[lk.name] = lk
        joints = []
        for el in root.findall('joint'):
            o = el.find('origin')
            xyz = _floats(o.get('xyz') if o is not None else None, (0.0, 0.0, 0.0))
            rpy = _floats(o.get('rpy') if o is not None else None, (0.0, 0.0, 0.0))
            ax = el.find('axis')
            joints.append(_Joint(
                name=el.get('name'), type=el.get('type'),
                parent=el.find('parent').get('link'), child=el.find('child').get('link'),
                origin=_origin(xyz, rpy),
                axis=_floats(ax.get('xyz') if ax is not None else None, (1.0, 0.0, 0.0)),
            ))
        return cls(links, joints)

    @classmethod
    def from_file(cls, path: str) -> 'UrdfModel':
        with open(path, 'r', encoding='utf-8') as f:
            return cls.from_string(f.read())

    def movable_joints(self) -> List[str]:
        return [n for n, j in self.joints.items() if j.type in ('revolute', 'continuous')]

    def forward(self, q: Dict[str, float]):
        """World transform of every link, and (position, axis) of every movable joint."""
        link_t: Dict[str, Mat] = {self.root: _identity()}
        joint_pa: Dict[str, Tuple[Vec, Vec]] = {}
        stack = [self.root]
        while stack:
            parent = stack.pop()
            tp = link_t[parent]
            for j in self._children.get(parent, []):
                tj = _matmul(tp, j.origin)
                if j.type in ('revolute', 'continuous'):
                    joint_pa[j.name] = (_apply(tj, (0, 0, 0)), _rot_apply(tj, j.axis))
                    tj = _matmul(tj, _axis_angle(j.axis, q.get(j.name, 0.0)))
                elif j.type != 'fixed':
                    raise ValueError(f'joint type {j.type} not supported ({j.name})')
                link_t[j.child] = tj
                stack.append(j.child)
        return link_t, joint_pa

    def _subtree(self, link: str) -> List[str]:
        out, stack = [], [link]
        while stack:
            k = stack.pop()
            out.append(k)
            stack.extend(j.child for j in self._children.get(k, []))
        return out

    def gravity_torques(self, q: Dict[str, float],
                        extra: Iterable[PointMass] = ()) -> Dict[str, float]:
        """Holding torque [N*m] per movable joint, URDF frame and sign.

        tau_g[i] = -axis_i . sum_k (c_k - p_i) x (m_k * g)
        i.e. the joint torque that exactly cancels gravity (motor torque at rest).
        """
        link_t, joint_pa = self.forward(q)
        masses: List[Tuple[str, float, Vec]] = []
        for name, lk in self.links.items():
            if lk.mass > 0.0:
                masses.append((name, lk.mass, _apply(link_t[name], lk.com)))
        for pm in extra:
            masses.append((pm.link, pm.mass, _apply(link_t[pm.link], pm.xyz)))
        out = {}
        for jn, (p, axis) in joint_pa.items():
            sub = set(self._subtree(self.joints[jn].child))
            tau = 0.0
            for link, m, c in masses:
                if link in sub:
                    r = (c[0] - p[0], c[1] - p[1], c[2] - p[2])
                    tau -= _dot(axis, _cross(r, (m * GRAVITY[0], m * GRAVITY[1], m * GRAVITY[2])))
            out[jn] = tau
        return out

    def mass_beyond(self, joint: str) -> float:
        return sum(self.links[k].mass for k in self._subtree(self.joints[joint].child))


# ---------------------------------------------------------------- closed form (firmware form)
@dataclass
class J2Gravity:
    """g = A2 cos(q2+P2) + A3 cos(q2+s3 q3+P3) + A5 cos(q2+s3 q3+s5 q5+P5) + C0.

    Angles in the firmware frame; P* stored in degrees like the JSET command.
    """
    a2: float = -21.26     # spec 3.5 default [cần kiểm chứng]
    p2_deg: float = -20.86
    a3: float = 0.0
    p3_deg: float = 0.0
    a5: float = 0.0
    p5_deg: float = 0.0
    c0: float = 0.0
    s3: int = 1
    s5: int = 1
    source: str = 'firmware default (spec 3.5)'

    def g(self, q2: float, q3: float = 0.0, q5: float = 0.0) -> float:
        """Firmware-frame angles in RADIANS -> holding torque [N*m] at J2."""
        x2 = q2
        x3 = q2 + self.s3 * q3
        x5 = x3 + self.s5 * q5
        return (self.a2 * math.cos(x2 + math.radians(self.p2_deg))
                + self.a3 * math.cos(x3 + math.radians(self.p3_deg))
                + self.a5 * math.cos(x5 + math.radians(self.p5_deg))
                + self.c0)

    def firmware_compatible(self) -> List[str]:
        """Reasons why the STM32 (A2,P2,A3,P3 only) cannot reproduce this model."""
        why = []
        if self.s3 != 1:
            why.append('s3 = -1: firmware computes q2+q3; flip the sign of J3 in the firmware '
                       'frame (Mega DIR / OQ) or change joint_ctrl.c to q2-q3')
        if abs(self.a5) > 0.05:
            why.append(f'A5 = {self.a5:.3f} N*m (wrist J5 term) is not in the firmware model')
        if abs(self.c0) > 0.05:
            why.append(f'C0 = {self.c0:.3f} N*m constant offset (current-sensor offset or '
                       'Km/eta asymmetry) is not in the firmware model')
        return why

    def jset_commands(self) -> List[str]:
        return [f'JSET A2 {self.a2:.4f}', f'JSET P2 {self.p2_deg:.3f}',
                f'JSET A3 {self.a3:.4f}', f'JSET P3 {self.p3_deg:.3f}']

    def to_dict(self) -> dict:
        return {k: getattr(self, k) for k in
                ('a2', 'p2_deg', 'a3', 'p3_deg', 'a5', 'p5_deg', 'c0', 's3', 's5', 'source')}

    @classmethod
    def from_dict(cls, d: dict) -> 'J2Gravity':
        g = cls()
        for k, v in (d or {}).items():
            if hasattr(g, k):
                setattr(g, k, type(getattr(g, k))(v))
        return g


def _amp_phase(c: float, s: float) -> Tuple[float, float]:
    """c*cos(x) + s*sin(x) = A cos(x + P); choose |P| <= 90 deg (A may be negative)."""
    a = math.hypot(c, s)
    p = math.degrees(math.atan2(-s, c))
    if p > 90.0:
        a, p = -a, p - 180.0
    elif p < -90.0:
        a, p = -a, p + 180.0
    return a, p


@dataclass
class Sample:
    """One static measurement, firmware frame, radians and N*m."""
    q2: float
    q3: float
    q5: float
    tau: float
    direction: int = 0   # +1 approached moving q2 up, -1 moving down, 0 unknown
    weight: float = 1.0


@dataclass
class FitResult:
    model: J2Gravity
    friction_static: float      # N*m, half the up/down difference (0 if not fitted)
    rms: float
    max_abs: float
    n: int
    residuals: List[float] = field(default_factory=list)
    weak: List[str] = field(default_factory=list)

    def summary(self) -> str:
        m = self.model
        txt = [f'  A2 = {m.a2:8.3f} N*m   P2 = {m.p2_deg:8.2f} deg',
               f'  A3 = {m.a3:8.3f} N*m   P3 = {m.p3_deg:8.2f} deg   (q2 {"+" if m.s3 > 0 else "-"} q3)']
        if m.a5 or m.p5_deg:
            txt.append(f'  A5 = {m.a5:8.3f} N*m   P5 = {m.p5_deg:8.2f} deg')
        if m.c0:
            txt.append(f'  C0 = {m.c0:8.3f} N*m')
        if self.friction_static:
            txt.append(f'  static friction (half up/down gap) = {self.friction_static:.3f} N*m')
        txt.append(f'  residual RMS = {self.rms:.3f} N*m, max = {self.max_abs:.3f} N*m, n = {self.n}')
        for w in self.weak:
            txt.append(f'  WARNING: {w}')
        return '\n'.join(txt)


def fit_j2_gravity(samples: Sequence[Sample], s3: int = 1, s5: int = 1,
                   use_j3: bool = True, use_j5: bool = False, use_offset: bool = False,
                   use_direction: bool = True) -> FitResult:
    """Linear least squares for the closed-form model (see module doc)."""
    cols = ['c2', 's2']
    if use_j3:
        cols += ['c3', 's3']
    if use_j5:
        cols += ['c5', 's5']
    if use_offset:
        cols += ['c0']
    has_dir = use_direction and any(s.direction for s in samples)
    if has_dir:
        cols += ['fs']
    rows, y, w = [], [], []
    for s in samples:
        x2 = s.q2
        x3 = s.q2 + s3 * s.q3
        x5 = x3 + s5 * s.q5
        feat = {'c2': math.cos(x2), 's2': math.sin(x2), 'c3': math.cos(x3), 's3': math.sin(x3),
                'c5': math.cos(x5), 's5': math.sin(x5), 'c0': 1.0, 'fs': float(s.direction)}
        rows.append([feat[c] for c in cols])
        y.append(s.tau)
        w.append(s.weight)
    if len(rows) < len(cols) + 2:
        raise ValueError(f'need at least {len(cols) + 2} samples for {len(cols)} parameters, '
                         f'got {len(rows)}')
    x, piv = solve_least_squares(rows, y, w)
    v = dict(zip(cols, x))
    weak = [f'parameter {c} poorly excited by the data (pivot {p:.1e}); add poses that vary it'
            for c, p in zip(cols, piv) if p < 1e-4]
    m = J2Gravity(s3=s3, s5=s5, source='identified (static poses)')
    m.a2, m.p2_deg = _amp_phase(v['c2'], v['s2'])
    if use_j3:
        m.a3, m.p3_deg = _amp_phase(v['c3'], v['s3'])
    if use_j5:
        m.a5, m.p5_deg = _amp_phase(v['c5'], v['s5'])
    m.c0 = v.get('c0', 0.0)
    fs = v.get('fs', 0.0)
    res = [yi - sum(a * b for a, b in zip(r, x)) for r, yi in zip(rows, y)]
    rms = math.sqrt(sum(e * e for e in res) / len(res))
    return FitResult(model=m, friction_static=fs, rms=rms, max_abs=max(abs(e) for e in res),
                     n=len(res), residuals=res, weak=weak)


def best_fit(samples: Sequence[Sample], use_j5: bool = False,
             use_offset: bool = False) -> Tuple[FitResult, Dict[int, FitResult]]:
    """Fit with q2+q3 and q2-q3 and keep the one with the lower residual."""
    fits = {s3: fit_j2_gravity(samples, s3=s3, use_j5=use_j5, use_offset=use_offset)
            for s3 in (1, -1)}
    best = min(fits.values(), key=lambda f: f.rms)
    return best, fits


# ---------------------------------------------------------------- URDF <-> firmware frame
def urdf_j2_gravity_fw(model: UrdfModel, joint_map, q2_fw: float, q3_fw: float = 0.0,
                       q5_fw: float = 0.0, q1_fw: float = 0.0, q6_fw: float = 0.0,
                       extra: Iterable[PointMass] = ()) -> float:
    """URDF-predicted J2 holding torque, in the FIRMWARE frame/sign (radians in)."""
    fw = {'joint_1': q1_fw, 'joint_2': q2_fw, 'joint_3': q3_fw, 'joint_5': q5_fw, 'joint_6': q6_fw}
    q = {n: joint_map.fw_to_urdf(n, v) for n, v in fw.items()}
    tau_urdf = model.gravity_torques(q, extra)['joint_2']
    # q_urdf = s*q_fw + o  ->  power s*tau_urdf*dq_fw  ->  tau_fw = s * tau_urdf
    return joint_map.sign('joint_2') * tau_urdf


def fit_from_urdf(model: UrdfModel, joint_map, use_j5: bool = True,
                  extra: Iterable[PointMass] = (),
                  q2_deg=range(-90, 91, 15), q3_deg=range(-5, 141, 15),
                  q5_deg=(-90, -45, 0, 45, 90)) -> FitResult:
    """Closed-form parameters that best match the URDF (what the URDF 'believes')."""
    extra = list(extra)
    samples = [Sample(math.radians(a), math.radians(b), math.radians(c),
                      urdf_j2_gravity_fw(model, joint_map, math.radians(a), math.radians(b),
                                         math.radians(c), extra=extra))
               for a in q2_deg for b in q3_deg for c in (q5_deg if use_j5 else (0,))]
    best, _ = best_fit(samples, use_j5=use_j5)
    best.model.source = 'fitted to URDF inertials'
    return best
