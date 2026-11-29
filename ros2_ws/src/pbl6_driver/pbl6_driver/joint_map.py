"""Firmware angle frame <-> URDF angle frame.

    urdf_deg = sign * fw_deg + offset_deg

Values come from ar3_description/config/ar3.yaml (keys jN_fw_sign,
jN_fw_offset_deg, N in 1,2,3,5,6). The keys may sit at any nesting level of
the YAML; the first match found is used. Missing keys default to sign 1,
offset 0. All values are still to be verified on the real robot.
"""

from __future__ import annotations

import math
from typing import Dict, Optional, Tuple

JOINT_NAMES = ('joint_1', 'joint_2', 'joint_3', 'joint_5', 'joint_6')


def _find_keys(node, out: Dict[str, object]) -> None:
    if isinstance(node, dict):
        for k, v in node.items():
            if isinstance(k, str) and k not in out and not isinstance(v, (dict, list)):
                out[k] = v
            _find_keys(v, out)
    elif isinstance(node, list):
        for v in node:
            _find_keys(v, out)


class JointMap:
    def __init__(self, entries: Optional[Dict[str, Tuple[float, float]]] = None):
        # joint name -> (sign, offset_rad)
        self._m: Dict[str, Tuple[float, float]] = {n: (1.0, 0.0) for n in JOINT_NAMES}
        for name, (sign, off_deg) in (entries or {}).items():
            self.set(name, sign, off_deg)

    def set(self, name: str, sign: float, offset_deg: float) -> None:
        sign = float(sign)
        if sign not in (1.0, -1.0):
            raise ValueError(f'{name}: sign must be +1 or -1, got {sign}')
        self._m[name] = (sign, math.radians(float(offset_deg)))

    @classmethod
    def from_dict(cls, data: dict) -> 'JointMap':
        flat: Dict[str, object] = {}
        _find_keys(data, flat)
        jm = cls()
        for name in JOINT_NAMES:
            n = name.split('_')[1]
            sign = flat.get(f'j{n}_fw_sign', 1.0)
            off = flat.get(f'j{n}_fw_offset_deg', 0.0)
            jm.set(name, sign, off)
        return jm

    @classmethod
    def from_yaml(cls, path: str) -> 'JointMap':
        import yaml
        with open(path, 'r', encoding='utf-8') as f:
            return cls.from_dict(yaml.safe_load(f) or {})

    def sign(self, name: str) -> float:
        return self._m[name][0]

    def offset_rad(self, name: str) -> float:
        return self._m[name][1]

    def fw_to_urdf(self, name: str, fw_rad: float) -> float:
        s, o = self._m[name]
        return s * fw_rad + o

    def urdf_to_fw(self, name: str, urdf_rad: float) -> float:
        s, o = self._m[name]
        return s * (urdf_rad - o)

    def vel_fw_to_urdf(self, name: str, v: float) -> float:
        return self._m[name][0] * v

    vel_urdf_to_fw = vel_fw_to_urdf  # sign is its own inverse

    # effort (torque) transforms like velocity
    effort_fw_to_urdf = vel_fw_to_urdf

    def __repr__(self) -> str:
        items = ', '.join(f'{n}: s={s:+.0f} off={math.degrees(o):.1f}deg'
                          for n, (s, o) in self._m.items())
        return f'JointMap({items})'
