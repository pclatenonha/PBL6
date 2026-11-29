"""Combine latest J (STM32) and M (Mega) telemetry into one joint state (no ROS).

Output is in the URDF frame (via JointMap), radians / rad/s / N*m.
- joint_2: position q, velocity dq, effort tau_m (from STM32).
- joint_1/3/5/6: position from Mega pulse counts (open loop). Velocity is a
  finite difference of successive M samples on MCU time, low-pass filtered.
  Effort is NaN (no torque sensing on those joints).
Joints whose source has gone stale are left out.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from .joint_map import JointMap
from .protocol import JTelemetry, MTelemetry

MEGA_JOINTS = (('joint_1', 'q1'), ('joint_3', 'q3'), ('joint_5', 'q5'), ('joint_6', 'q6'))
ORDER = ('joint_1', 'joint_2', 'joint_3', 'joint_5', 'joint_6')


@dataclass
class JointStateArrays:
    name: List[str] = field(default_factory=list)
    position: List[float] = field(default_factory=list)
    velocity: List[float] = field(default_factory=list)
    effort: List[float] = field(default_factory=list)


class StateAggregator:
    def __init__(self, joint_map: JointMap, stale_timeout: float = 0.5,
                 mega_vel_alpha: float = 0.3):
        self.joint_map = joint_map
        self.stale_timeout = stale_timeout
        self.alpha = mega_vel_alpha
        self.j: Optional[JTelemetry] = None
        self.m: Optional[MTelemetry] = None
        self.j_time: Optional[float] = None  # host time (s) of last J
        self.m_time: Optional[float] = None
        self._m_prev: Optional[MTelemetry] = None
        self._m_vel: Dict[str, float] = {n: 0.0 for n, _ in MEGA_JOINTS}

    def update_j(self, t: JTelemetry, host_time: float) -> None:
        self.j, self.j_time = t, host_time

    def update_m(self, t: MTelemetry, host_time: float) -> None:
        p = self._m_prev
        if p is not None:
            dt_ms = (t.mcu_ms - p.mcu_ms) & 0xFFFFFFFF  # tolerate u32 wrap
            if 0 < dt_ms < 1000:
                dt = dt_ms / 1000.0
                for name, attr in MEGA_JOINTS:
                    v = (getattr(t, attr) - getattr(p, attr)) / dt
                    self._m_vel[name] += self.alpha * (v - self._m_vel[name])
            else:  # MCU reset or long gap
                for name in self._m_vel:
                    self._m_vel[name] = 0.0
        self._m_prev = t
        self.m, self.m_time = t, host_time

    def j_fresh(self, now: float) -> bool:
        return self.j_time is not None and now - self.j_time <= self.stale_timeout

    def m_fresh(self, now: float) -> bool:
        return self.m_time is not None and now - self.m_time <= self.stale_timeout

    def build(self, now: float) -> JointStateArrays:
        jm = self.joint_map
        vals = {}
        if self.j_fresh(now):
            j = self.j
            vals['joint_2'] = (jm.fw_to_urdf('joint_2', j.q),
                               jm.vel_fw_to_urdf('joint_2', j.dq),
                               jm.effort_fw_to_urdf('joint_2', j.tau_m))
        if self.m_fresh(now):
            m = self.m
            for name, attr in MEGA_JOINTS:
                vals[name] = (jm.fw_to_urdf(name, getattr(m, attr)),
                              jm.vel_fw_to_urdf(name, self._m_vel[name]),
                              math.nan)
        out = JointStateArrays()
        for name in ORDER:
            if name in vals:
                p, v, e = vals[name]
                out.name.append(name)
                out.position.append(p)
                out.velocity.append(v)
                out.effort.append(e)
        return out
