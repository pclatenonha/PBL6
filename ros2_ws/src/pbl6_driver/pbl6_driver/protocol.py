"""Pure parsers for the PBL6 serial protocols (no ROS, no serial).

STM32 (J2) and Arduino Mega both speak line-based ASCII. Telemetry lines are
comma separated and carry integer fixed-point values:
  - angles in milli-degrees (m deg), angular rates in m deg/s
  - currents in mA, torques in mN*m

Parsers return dataclasses in SI units (rad, rad/s, A, N*m), still in the
FIRMWARE angle frame. Mapping to the URDF frame is done by joint_map.JointMap.

Spec: PBL6_CORE_CONTEXT_ROS2.md sections 3.4 and 4.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Union

MDEG_TO_RAD = math.pi / 180000.0
MA_TO_A = 1e-3
MNM_TO_NM = 1e-3

# STM32 joint-layer states (spec 3.3)
J_STATES = {
    0: 'OFF', 1: 'HOLD', 2: 'ARMED', 3: 'TRAJ',
    4: 'JOG', 5: 'TORQUE', 6: 'CALENC', 7: 'STOP',
}
J_FLAGS = {
    0x1: 'COLL', 0x2: 'FOLLOW', 0x4: 'SOFTLIM', 0x8: 'ENC', 0x10: 'QFULL',
    0x20: 'CALFAIL', 0x40: 'HW', 0x80: 'ABORTED', 0x100: 'NOCAL',
    0x200: 'NOHOME',
}
# Mega states / flags (spec 4)
M_STATES = {
    0: 'IDLE', 1: 'HOMING', 2: 'JOG', 3: 'RUN', 4: 'STOPPING', 5: 'FAULT',
    6: 'SETTLE',
}
M_FLAGS = {0x1: 'LIMIT', 0x2: 'J2_FAULT', 0x4: 'QFULL', 0x8: 'SOFTLIM',
           0x10: 'FOLLOW'}

J_FIELD_COUNT = 18  # J + 17 values
M_FIELD_COUNT = 13  # M + 12 values


class ParseError(ValueError):
    pass


@dataclass
class JTelemetry:
    """STM32 'J' line: J,ms,st,flags,q,qd,dq,iq,id,iq*,tm,g,r,tf,seg_id,qlen,isr_us,q3cmd"""
    mcu_ms: int
    state: int
    flags: int
    q: float        # rad, measured
    q_des: float    # rad. GUESS: firmware 'qd' = desired position (GUI plots q vs qd)
    dq: float       # rad/s. GUESS: firmware 'dq' = velocity in m deg/s
    iq: float       # A
    id: float       # A
    iq_cmd: float   # A
    tau_m: float    # N*m
    g: float        # N*m
    r: float        # N*m
    tau_f: float    # N*m
    seg_id: int
    qlen: int
    isr_us: int
    q3_cmd: float   # rad
    stamp: object = None  # filled by the node (rclpy Time)


@dataclass
class MTelemetry:
    """Mega 'M' line: M,ms,state,flags,q1,q3,q5,q6,lim,homed,qlen,seg_id,cpu%"""
    mcu_ms: int
    state: int
    flags: int
    q1: float  # rad
    q3: float
    q5: float
    q6: float
    lim: int
    homed: int
    qlen: int
    seg_id: int
    cpu_percent: int
    stamp: object = None


@dataclass
class Event:
    """'EV,<kind>,args...' line from either MCU."""
    kind: str
    args: List[str] = field(default_factory=list)
    raw: str = ''


@dataclass
class Reply:
    """'OK <cmd>' or 'E,<err>' reply."""
    ok: bool
    text: str
    raw: str = ''


Parsed = Union[JTelemetry, MTelemetry, Event, Reply, None]


def _ints(parts: List[str], line: str) -> List[int]:
    try:
        # firmware prints integers; accept floats defensively
        return [int(p) if p.lstrip('+-').isdigit() else int(round(float(p)))
                for p in parts]
    except ValueError as e:
        raise ParseError(f'bad number in {line!r}: {e}') from None


def parse_j(line: str) -> JTelemetry:
    parts = line.strip().split(',')
    if parts[0].upper() != 'J' or len(parts) < J_FIELD_COUNT:
        raise ParseError(f'not a J line ({len(parts)} fields): {line!r}')
    v = _ints(parts[1:J_FIELD_COUNT], line)
    return JTelemetry(
        mcu_ms=v[0], state=v[1], flags=v[2],
        q=v[3] * MDEG_TO_RAD, q_des=v[4] * MDEG_TO_RAD, dq=v[5] * MDEG_TO_RAD,
        iq=v[6] * MA_TO_A, id=v[7] * MA_TO_A, iq_cmd=v[8] * MA_TO_A,
        tau_m=v[9] * MNM_TO_NM, g=v[10] * MNM_TO_NM, r=v[11] * MNM_TO_NM,
        tau_f=v[12] * MNM_TO_NM,
        seg_id=v[13], qlen=v[14], isr_us=v[15], q3_cmd=v[16] * MDEG_TO_RAD,
    )


def parse_m(line: str) -> MTelemetry:
    parts = line.strip().split(',')
    if parts[0].upper() != 'M' or len(parts) < M_FIELD_COUNT:
        raise ParseError(f'not an M line ({len(parts)} fields): {line!r}')
    v = _ints(parts[1:M_FIELD_COUNT], line)
    return MTelemetry(
        mcu_ms=v[0], state=v[1], flags=v[2],
        q1=v[3] * MDEG_TO_RAD, q3=v[4] * MDEG_TO_RAD,
        q5=v[5] * MDEG_TO_RAD, q6=v[6] * MDEG_TO_RAD,
        lim=v[7], homed=v[8], qlen=v[9], seg_id=v[10], cpu_percent=v[11],
    )


def parse_line(line: str) -> Parsed:
    """Classify and parse one line. Returns None for lines we ignore
    (T telemetry, P parameter dumps, VER text, empty lines)."""
    s = line.strip()
    if not s:
        return None
    head = s.split(',', 1)[0].upper()
    if head == 'J':
        return parse_j(s)
    if head == 'M':
        return parse_m(s)
    if head == 'EV':
        parts = s.split(',')
        if len(parts) < 2:
            raise ParseError(f'bad event {s!r}')
        return Event(kind=parts[1].upper(), args=parts[2:], raw=s)
    if head == 'E':
        return Reply(ok=False, text=s[2:], raw=s)
    if s.upper().startswith('OK'):
        return Reply(ok=True, text=s[2:].strip(), raw=s)
    return None


def flag_names(flags: int, table: dict) -> List[str]:
    return [name for bit, name in table.items() if flags & bit]


def state_name(state: int, table: dict) -> str:
    return table.get(state, f'UNKNOWN({state})')


def describe_j(t: Optional[JTelemetry]) -> str:
    if t is None:
        return 'no data'
    f = '|'.join(flag_names(t.flags, J_FLAGS)) or '-'
    return f'{state_name(t.state, J_STATES)} flags={f}'


def describe_m(t: Optional[MTelemetry]) -> str:
    if t is None:
        return 'no data'
    f = '|'.join(flag_names(t.flags, M_FLAGS)) or '-'
    return f'{state_name(t.state, M_STATES)} flags={f} homed=0x{t.homed:x}'
