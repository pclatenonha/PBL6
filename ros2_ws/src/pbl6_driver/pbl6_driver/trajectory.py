"""Convert a ROS JointTrajectory into firmware SEG commands.

Pure Python (no rclpy), so it can be unit tested without ROS.

Firmware side (spec sections 3.4, 4, 5):
    SEG id T_ms q1 q2 q3 q5 q6 [v1 v2 v3 v5 v6]     degrees, degrees/s
Each SEG is a quintic from the previous end point (q0, v0) to (q1, v1), zero
acceleration at both ends. The first segment starts from where the joint is
holding, with v0 = 0. Queue depth is 32 segments.

ROS side: positions in radians, URDF zero convention (AR4 MK1 geometric zero).
The mapping per joint is  urdf_deg = sign * fw_deg + offset_deg  (from
ar3_description/config/ar3.yaml), so  fw_deg = (urdf_deg - offset_deg) * sign.

Values marked GUESS are not from the spec and should be checked on the robot.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

# Firmware joint order inside a SEG line.
FW_JOINTS = ("joint_1", "joint_2", "joint_3", "joint_5", "joint_6")

QUEUE_DEPTH = 32          # spec 3.2: STM32 queue holds 32 segments. Mega assumed same (GUESS).
MIN_SEG_S = 0.05          # GUESS: shortest segment we send. Firmware runs at 1 kHz.
START_TOL_DEG = 2.0       # GUESS: trajectory start must match current position within this.
SAMPLES_PER_SEG = 24      # samples used to check the quintic against vmax/amax.


class TrajectoryError(ValueError):
    """The trajectory cannot be executed (bad joints, limits, start mismatch)."""


@dataclass
class JointSpec:
    """Per-joint conversion and limits, firmware units (deg, deg/s, deg/s^2)."""

    sign: float = 1.0
    offset_deg: float = 0.0
    qmin: float = -180.0
    qmax: float = 180.0
    vmax: float = 30.0
    amax: float = 60.0

    def urdf_rad_to_fw_deg(self, q_rad: float) -> float:
        return (math.degrees(q_rad) - self.offset_deg) * self.sign

    def urdf_vel_to_fw(self, v_rad: float) -> float:
        return math.degrees(v_rad) * self.sign

    def fw_deg_to_urdf_rad(self, q_deg: float) -> float:
        return math.radians(self.sign * q_deg + self.offset_deg)


# Defaults from spec section 4 (Mega CFG table) and 3.5 (J2). All "[cần kiểm chứng]".
# J2 vmax/amax are not in the spec: GUESS 20 deg/s, 40 deg/s^2 (conservative).
DEFAULT_SPECS: Dict[str, JointSpec] = {
    "joint_1": JointSpec(qmin=-165, qmax=165, vmax=40, amax=80),
    "joint_2": JointSpec(qmin=-100, qmax=100, vmax=20, amax=40),
    "joint_3": JointSpec(offset_deg=-90.0, qmin=-5, qmax=140, vmax=25, amax=50),
    "joint_5": JointSpec(qmin=-100, qmax=100, vmax=40, amax=80),
    "joint_6": JointSpec(qmin=-150, qmax=150, vmax=60, amax=120),
}


def load_specs_from_yaml(path: str) -> Dict[str, JointSpec]:
    """Read ar3_description/config/ar3.yaml.

    Accepted layout (keys we do not know are ignored, missing keys keep defaults):
        joints:
          joint_1: {sign: 1, offset_deg: 0, qmin_deg: -165, qmax_deg: 165,
                    vmax_deg_s: 40, amax_deg_s2: 80}
    Alternative key names min_deg/max_deg, vmax/amax, lower/upper are accepted too.
    """
    import yaml  # local import: only needed when a file is used

    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    joints = data.get("joints", data)
    specs = {name: JointSpec(**vars(spec)) for name, spec in DEFAULT_SPECS.items()}
    aliases = {
        "sign": ("sign", "dir"),
        "offset_deg": ("offset_deg", "offset"),
        "qmin": ("qmin_deg", "min_deg", "qmin", "lower_deg", "fw_min_deg"),
        "qmax": ("qmax_deg", "max_deg", "qmax", "upper_deg", "fw_max_deg"),
        "vmax": ("vmax_deg_s", "vmax", "vmax_deg"),
        "amax": ("amax_deg_s2", "amax", "amax_deg"),
    }
    for name in FW_JOINTS:
        entry = joints.get(name)
        if not isinstance(entry, dict):
            continue
        for attr, keys in aliases.items():
            for k in keys:
                if k in entry and entry[k] is not None:
                    setattr(specs[name], attr, float(entry[k]))
                    break
    return specs


@dataclass
class Segment:
    seg_id: int
    duration_s: float
    q_end: List[float]            # firmware deg, FW_JOINTS order
    v_end: List[float]            # firmware deg/s

    def to_line(self) -> str:
        t_ms = int(round(self.duration_s * 1000.0))
        nums = " ".join(_fmt(x) for x in list(self.q_end) + list(self.v_end))
        return f"SEG {self.seg_id} {t_ms} {nums}"


@dataclass
class Plan:
    segments: List[Segment]
    time_scale: float = 1.0       # >1 means we slowed the trajectory down
    warnings: List[str] = field(default_factory=list)

    @property
    def last_id(self) -> int:
        return self.segments[-1].seg_id if self.segments else 0

    @property
    def total_s(self) -> float:
        return sum(s.duration_s for s in self.segments)

    def lines(self) -> List[str]:
        return [s.to_line() for s in self.segments]


def _fmt(x: float) -> str:
    # Mega RX buffer is 64 bytes (spec 4); keep numbers short. 0.01 deg resolution.
    s = f"{x:.2f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


# ----------------------------------------------------------------- quintic math
def quintic_eval(q0, v0, q1, v1, T, tau):
    """Return (q, v, a) of the firmware quintic at tau in [0, 1]."""
    t2, t3, t4, t5 = tau ** 2, tau ** 3, tau ** 4, tau ** 5
    hp = 10 * t3 - 15 * t4 + 6 * t5
    h0 = tau - 6 * t3 + 8 * t4 - 3 * t5
    h1 = -4 * t3 + 7 * t4 - 3 * t5
    dhp = 30 * t2 - 60 * t3 + 30 * t4
    dh0 = 1 - 18 * t2 + 32 * t3 - 15 * t4
    dh1 = -12 * t2 + 28 * t3 - 15 * t4
    ddhp = 60 * tau - 180 * t2 + 120 * t3
    ddh0 = -36 * tau + 96 * t2 - 60 * t3
    ddh1 = -24 * tau + 84 * t2 - 60 * t3
    dq = q1 - q0
    q = q0 + dq * hp + T * (v0 * h0 + v1 * h1)
    v = dq * dhp / T + (v0 * dh0 + v1 * dh1)
    a = dq * ddhp / T ** 2 + (v0 * ddh0 + v1 * ddh1) / T
    return q, v, a


def _peak_ratio(q0, v0, q1, v1, T, vmax, amax):
    """Largest of |v|/vmax and sqrt(|a|/amax) over the segment.

    Slowing time by k divides v by k and a by k^2, so k = this ratio fixes it.
    """
    worst = 0.0
    for i in range(SAMPLES_PER_SEG + 1):
        _, v, a = quintic_eval(q0, v0, q1, v1, T, i / SAMPLES_PER_SEG)
        worst = max(worst, abs(v) / vmax, math.sqrt(abs(a) / amax))
    return worst


# ------------------------------------------------------------------ main entry
def plan_segments(
    joint_names: Sequence[str],
    times_s: Sequence[float],
    positions_rad: Sequence[Sequence[float]],
    velocities_rad: Optional[Sequence[Optional[Sequence[float]]]],
    current_fw_deg: Sequence[float],
    specs: Dict[str, JointSpec] = None,
    first_seg_id: int = 1,
    queue_depth: int = QUEUE_DEPTH,
    min_seg_s: float = MIN_SEG_S,
    start_tol_deg: float = START_TOL_DEG,
    allow_slowdown: bool = True,
) -> Plan:
    """Turn trajectory points into at most `queue_depth` SEG segments.

    joint_names     names in the trajectory (any order, must be the 5 FW joints)
    times_s         time_from_start of each point, strictly increasing
    positions_rad   per point, values in joint_names order (URDF radians)
    velocities_rad  per point or None (rad/s); missing -> estimated
    current_fw_deg  current firmware angles in FW_JOINTS order
    """
    specs = specs or DEFAULT_SPECS
    names = list(joint_names)
    if sorted(names) != sorted(FW_JOINTS):
        missing = set(FW_JOINTS) - set(names)
        extra = set(names) - set(FW_JOINTS)
        raise TrajectoryError(f"joint set mismatch, missing={sorted(missing)} extra={sorted(extra)}")
    if len(times_s) == 0 or len(times_s) != len(positions_rad):
        raise TrajectoryError("trajectory has no points or times/positions length differ")
    idx = [names.index(j) for j in FW_JOINTS]
    warnings: List[str] = []

    # 1. convert all points to firmware units, FW order
    pts_q, pts_v, pts_t = [], [], []
    for k, (t, q) in enumerate(zip(times_s, positions_rad)):
        if len(q) != len(names):
            raise TrajectoryError(f"point {k}: {len(q)} positions for {len(names)} joints")
        qf = [specs[j].urdf_rad_to_fw_deg(q[i]) for j, i in zip(FW_JOINTS, idx)]
        vel = velocities_rad[k] if velocities_rad is not None and k < len(velocities_rad) else None
        if vel is not None and len(vel) == len(names):
            vf = [specs[j].urdf_vel_to_fw(vel[i]) for j, i in zip(FW_JOINTS, idx)]
        else:
            vf = None
        pts_t.append(float(t))
        pts_q.append(qf)
        pts_v.append(vf)
    for k in range(1, len(pts_t)):
        if pts_t[k] <= pts_t[k - 1]:
            raise TrajectoryError(f"time_from_start not increasing at point {k}")

    # 2. position limits on every point
    for k, qf in enumerate(pts_q):
        for j, val in zip(FW_JOINTS, qf):
            s = specs[j]
            if not (s.qmin - 1e-6 <= val <= s.qmax + 1e-6):
                raise TrajectoryError(
                    f"point {k}: {j} = {val:.2f} deg (firmware) outside [{s.qmin}, {s.qmax}]")

    # 3. start point. MoveIt puts the current state at t=0; drop it after checking.
    cur = list(current_fw_deg)
    if pts_t[0] <= 1e-9:
        err = max(abs(a - b) for a, b in zip(pts_q[0], cur))
        if err > start_tol_deg:
            raise TrajectoryError(
                f"trajectory starts {err:.2f} deg away from the current position (tol {start_tol_deg})")
        pts_t, pts_q, pts_v = pts_t[1:], pts_q[1:], pts_v[1:]
    if not pts_t:
        return Plan(segments=[], warnings=["trajectory has only the start point"])
    knots_t = [0.0] + pts_t
    knots_q = [cur] + pts_q
    knots_v = [[0.0] * 5] + pts_v

    # 4. pick knots: at least min_seg_s apart and at most queue_depth segments
    total = knots_t[-1]
    gap = min_seg_s
    if total / queue_depth > gap:
        gap = total / queue_depth
    while True:
        keep = _decimate(knots_t, gap)
        if len(keep) - 1 <= queue_depth:
            break
        gap *= 1.1
    if len(keep) < len(knots_t):
        warnings.append(f"decimated {len(knots_t) - 1} points to {len(keep) - 1} segments")

    sel_t = [knots_t[i] for i in keep]
    sel_q = [knots_q[i] for i in keep]
    sel_v = [knots_v[i] for i in keep]
    # durations; a final segment shorter than min_seg_s gets stretched
    durs = [max(sel_t[i + 1] - sel_t[i], min_seg_s) for i in range(len(sel_t) - 1)]
    # velocities: given ones, else estimated (spec 5 rule); always stop at the end
    for i in range(1, len(sel_v)):
        if sel_v[i] is None or i == len(sel_v) - 1:
            sel_v[i] = _estimate_vel(sel_q, durs, i)
    sel_v[-1] = [0.0] * 5
    sel_v[0] = [0.0] * 5

    # 5. limits: slow the whole trajectory down uniformly if needed
    k = 1.0
    for i, T in enumerate(durs):
        for jn, j in enumerate(FW_JOINTS):
            s = specs[j]
            k = max(k, _peak_ratio(sel_q[i][jn], sel_v[i][jn], sel_q[i + 1][jn],
                                   sel_v[i + 1][jn], T, s.vmax, s.amax))
    if k > 1.0 + 1e-6:
        if not allow_slowdown:
            raise TrajectoryError(f"trajectory exceeds joint vmax/amax by factor {k:.2f}")
        k *= 1.02  # small margin against sampling
        warnings.append(f"slowed trajectory down by factor {k:.2f} to respect vmax/amax")
        durs = [T * k for T in durs]
        sel_v = [[v / k for v in vv] for vv in sel_v]

    segs = [
        Segment(first_seg_id + i, durs[i], list(sel_q[i + 1]), list(sel_v[i + 1]))
        for i in range(len(durs))
    ]
    return Plan(segments=segs, time_scale=k, warnings=warnings)


def _decimate(t: Sequence[float], gap: float) -> List[int]:
    """Indices to keep: first, last, and points at least `gap` after the last kept."""
    keep = [0]
    for i in range(1, len(t) - 1):
        if t[i] - t[keep[-1]] >= gap - 1e-9 and t[-1] - t[i] >= gap * 0.5:
            keep.append(i)
    keep.append(len(t) - 1)
    return keep


def _estimate_vel(q: List[List[float]], durs: List[float], i: int) -> List[float]:
    """Spec 5: 0 if the joint reverses at knot i, else mean of adjacent slopes."""
    if i >= len(q) - 1:
        return [0.0] * 5
    out = []
    for j in range(5):
        s1 = (q[i][j] - q[i - 1][j]) / durs[i - 1]
        s2 = (q[i + 1][j] - q[i][j]) / durs[i]
        out.append(0.0 if s1 * s2 <= 0 else 0.5 * (s1 + s2))
    return out
