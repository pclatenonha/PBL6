"""J2 gravity identification tools.

    ros2 run pbl6_driver j2_gravity urdf            # what the URDF predicts
    ros2 run pbl6_driver j2_gravity_collect         # ROBOT MOVES: hold poses, log tau_m
    ros2 run pbl6_driver j2_gravity fit FILE.csv    # fit A2 P2 A3 P3, print JSET lines

Method (static poses, spec 3.2 model g = A2 cos(q2+P2) + A3 cos(q2+q3+P3)):
  At rest the J2 motor torque is tau_m = g(q) + friction (+ cogging noise).
  Each pose is reached twice, once from above and once from below; friction
  then has opposite signs and the fit separates it (column 'direction').
  Everything is in the FIRMWARE frame and in tau_m units, so errors in Km or
  eta scale g and tau_m the same way and cancel in the observer residual r.

The 'fit' and 'urdf' subcommands need no ROS (plain python3 works too).
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import subprocess
import sys
import threading
import time
from typing import List, Optional

from .gravity import (J2Gravity, PointMass, Sample, UrdfModel, best_fit, fit_from_urdf,
                      fit_j2_gravity, urdf_j2_gravity_fw)
from .joint_map import JointMap

CSV_FIELDS = ['q2_deg', 'q3_deg', 'q5_deg', 'direction', 'tau_m', 'tau_std', 'g_fw', 'r',
              'dq_dps', 'n', 'q2_target_deg', 'q3_target_deg', 'q5_target_deg']


# ---------------------------------------------------------------- shared helpers
def _share(pkg: str) -> Optional[str]:
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory(pkg)
    except Exception:
        return None


def default_joint_map_file() -> Optional[str]:
    d = _share('ar3_description')
    p = os.path.join(d, 'config', 'ar3.yaml') if d else None
    return p if p and os.path.exists(p) else None


def load_urdf(path: Optional[str]) -> UrdfModel:
    """URDF from a .urdf file, a .xacro file (runs xacro) or the installed ar3_description."""
    if not path:
        d = _share('ar3_description')
        if not d:
            raise SystemExit('ar3_description not found: source the workspace or pass --urdf')
        path = os.path.join(d, 'urdf', 'ar3.urdf.xacro')
    if path.endswith('.xacro'):
        xml = subprocess.run(['xacro', path], check=True, capture_output=True, text=True).stdout
        return UrdfModel.from_string(xml)
    return UrdfModel.from_file(path)


def load_joint_map(path: Optional[str]) -> JointMap:
    path = path or default_joint_map_file()
    if not path:
        print('WARNING: ar3.yaml not found, using sign +1 / offset 0 for all joints')
        return JointMap()
    return JointMap.from_yaml(path)


def read_samples(paths: List[str], max_dq_dps: float = 0.5) -> List[Sample]:
    out = []
    for p in paths:
        with open(p, newline='', encoding='utf-8') as f:
            for row in csv.DictReader(f):
                if abs(float(row.get('dq_dps') or 0.0)) > max_dq_dps:
                    continue  # arm was still moving: not a static sample
                out.append(Sample(
                    q2=math.radians(float(row['q2_deg'])),
                    q3=math.radians(float(row.get('q3_deg') or 0.0)),
                    q5=math.radians(float(row.get('q5_deg') or 0.0)),
                    tau=float(row['tau_m']),
                    direction=int(float(row.get('direction') or 0)),
                ))
    return out


def _extra_masses(spec: List[str]) -> List[PointMass]:
    """--tool link_6:0.35:0,0,0.05  (link:mass_kg:x,y,z)"""
    out = []
    for s in spec or []:
        link, mass, *xyz = s.split(':')
        v = tuple(float(c) for c in xyz[0].split(',')) if xyz else (0.0, 0.0, 0.0)
        out.append(PointMass(link, float(mass), v))
    return out


# ---------------------------------------------------------------- 'urdf' subcommand
def cmd_urdf(a) -> int:
    model = load_urdf(a.urdf)
    jm = load_joint_map(a.joint_map)
    extra = _extra_masses(a.tool)
    print('Mass in the URDF beyond each joint (kg):')
    for j in ('joint_2', 'joint_3', 'joint_5'):
        print(f'  {j}: {model.mass_beyond(j):.3f}')
    print('\nJ2 holding torque predicted by the URDF [N*m], firmware frame:')
    q3s = (0, 45, 90, 140)
    print('  q2\\q3 ' + ''.join(f'{b:>8d}' for b in q3s))
    for q2 in (-90, -60, -30, 0, 30, 60, 90):
        vals = [urdf_j2_gravity_fw(model, jm, math.radians(q2), math.radians(b), extra=extra)
                for b in q3s]
        print(f'  {q2:5d} ' + ''.join(f'{v:8.2f}' for v in vals))
    fit = fit_from_urdf(model, jm, extra=extra)
    print('\nEquivalent closed-form parameters (what JSET would need if the URDF were right):')
    print(fit.summary())
    fw = J2Gravity()
    print(f'\nFirmware default (spec 3.5): A2 = {fw.a2} N*m, P2 = {fw.p2_deg} deg, A3 = 0.')
    if abs(fit.model.a2) > 1e-6:
        print(f'Ratio |A2 default| / |A2 URDF| = {abs(fw.a2) / abs(fit.model.a2):.1f}')
    print('\nThe URDF masses are AR4 MK1 values [cần kiểm chứng]; identify on the real arm '
          'with j2_gravity_collect + j2_gravity fit.')
    return 0


# ---------------------------------------------------------------- 'fit' subcommand
def cmd_fit(a) -> int:
    samples = read_samples(a.csv, a.max_dq)
    if not samples:
        print('no static samples found')
        return 1
    q3_span = math.degrees(max(s.q3 for s in samples) - min(s.q3 for s in samples))
    q5_span = math.degrees(max(s.q5 for s in samples) - min(s.q5 for s in samples))
    print(f'{len(samples)} static samples, J3 span {q3_span:.0f} deg, J5 span {q5_span:.0f} deg')
    use_j5 = a.j5 and q5_span > 20.0
    if a.j5 and not use_j5:
        print('J5 term skipped: J5 was moved less than 20 deg in the data')
    if q3_span < 30.0:
        print('J3 was moved less than 30 deg: fitting A2/P2 only (A3 not identifiable)')
        best = fit_j2_gravity(samples, use_j3=False, use_offset=a.offset)
        fits = {1: best}
    else:
        best, fits = best_fit(samples, use_j5=use_j5, use_offset=a.offset)
        for s3, f in fits.items():
            print(f'\nModel with q2 {"+" if s3 > 0 else "-"} q3:')
            print(f.summary())
    m = best.model
    print('\n=== Chosen model ===')
    print(best.summary())

    # how good are the firmware-compatible model and the URDF?
    fw_form = fit_j2_gravity(samples, s3=m.s3, use_j3=q3_span >= 30.0)
    print(f'\nFirmware-compatible form (A2,P2,A3,P3 only): RMS {fw_form.rms:.3f} N*m, '
          f'max {fw_form.max_abs:.3f} N*m')
    if a.urdf_check:
        model = load_urdf(a.urdf)
        jm = load_joint_map(a.joint_map)
        err = [s.tau - urdf_j2_gravity_fw(model, jm, s.q2, s.q3, s.q5) for s in samples]
        print(f'URDF (AR4 inertials) vs measured: RMS {math.sqrt(sum(e * e for e in err) / len(err)):.3f} N*m')
    for why in m.firmware_compatible():
        print('NOTE: ' + why)
    rth = 1.5
    if fw_form.max_abs > rth / 2:
        print(f'NOTE: model error up to {fw_form.max_abs:.2f} N*m is more than half of RTH '
              f'{rth} N*m: expect false collisions or raise RTH')

    jset = (fw_form.model if m.firmware_compatible() else m).jset_commands()
    print('\nSend to the STM32 (GUI console, or driver parameter j2_gravity_file):')
    for line in jset:
        print('  ' + line)
    if a.out:
        import yaml
        data = {'jset': jset,
                'j2_gravity': m.to_dict(),
                'firmware_form': fw_form.model.to_dict(),
                'fit': {'rms_nm': best.rms, 'max_nm': best.max_abs, 'n': best.n,
                        'static_friction_nm': best.friction_static,
                        'firmware_form_rms_nm': fw_form.rms, 'files': a.csv,
                        'date': time.strftime('%Y-%m-%d %H:%M')}}
        with open(a.out, 'w', encoding='utf-8') as f:
            yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
        print(f'\nsaved {a.out}')
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog='j2_gravity', description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    u = sub.add_parser('urdf', help='gravity torque at J2 predicted by the URDF')
    u.add_argument('--urdf', help='.urdf or .xacro (default: installed ar3_description)')
    u.add_argument('--joint-map', help='ar3.yaml (default: installed ar3_description)')
    u.add_argument('--tool', action='append', help='extra mass link:kg:x,y,z (repeatable)')
    f = sub.add_parser('fit', help='fit A2 P2 A3 P3 from j2_gravity_collect CSV files')
    f.add_argument('csv', nargs='+')
    f.add_argument('--j5', action='store_true', help='also fit a J5 (wrist) term')
    f.add_argument('--offset', action='store_true', help='also fit a constant offset C0')
    f.add_argument('--max-dq', type=float, default=0.5, help='drop rows with |dq| above (deg/s)')
    f.add_argument('--out', help='save result as YAML')
    f.add_argument('--urdf-check', action='store_true', help='also compare with the URDF')
    f.add_argument('--urdf')
    f.add_argument('--joint-map')
    a = ap.parse_args(argv)
    return cmd_urdf(a) if a.cmd == 'urdf' else cmd_fit(a)


# ---------------------------------------------------------------- collection node (ROS)
DEFAULT_Q2 = [-40.0, -20.0, 0.0, 20.0, 40.0]   # firmware deg [cần kiểm chứng: an toàn?]
DEFAULT_Q3 = [20.0, 70.0, 120.0]
DEFAULT_Q5 = [0.0]


def make_pose_list(q2s, q3s, q5s) -> List[List[float]]:
    """Snake order so consecutive poses are close (short, safe moves)."""
    poses = []
    for i, q3 in enumerate(q3s):
        row = q2s if i % 2 == 0 else list(reversed(q2s))
        for q5 in q5s:
            poses += [[q2, q3, q5] for q2 in row]
    return poses


def collect_main(args=None):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from control_msgs.action import FollowJointTrajectory
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    from pbl6_interfaces.msg import J2Observer, MegaStatus

    class Collector(Node):
        def __init__(self):
            super().__init__('j2_gravity_collect')
            p = self.declare_parameter
            self.q2s = list(p('q2_deg', DEFAULT_Q2).value)
            self.q3s = list(p('q3_deg', DEFAULT_Q3).value)
            self.q5s = list(p('q5_deg', DEFAULT_Q5).value)
            self.approach = p('approach_deg', 4.0).value     # [cần kiểm chứng] > backlash
            self.speed = p('speed_dps', 8.0).value
            self.settle = p('settle_s', 1.5).value
            self.hold = p('hold_s', 2.0).value
            self.out = p('output', '').value or time.strftime('j2_gravity_%Y%m%d_%H%M%S.csv')
            self.assume_yes = p('yes', False).value
            self.dry_run = p('dry_run', False).value
            self.action = p('action_name', 'arm_controller/follow_joint_trajectory').value
            jm_file = p('joint_map_file', '').value or default_joint_map_file()
            self.jm = JointMap.from_yaml(jm_file) if jm_file else JointMap()
            self.js: Optional[JointState] = None
            self.obs: List = []
            self.mega: Optional[MegaStatus] = None
            self.recording = False
            self.lock = threading.Lock()
            self.create_subscription(JointState, 'joint_states', self._js, 10)
            self.create_subscription(J2Observer, 'j2/observer', self._obs, 50)
            self.create_subscription(MegaStatus, 'mega/status', self._mega, 10)
            self.client = ActionClient(self, FollowJointTrajectory, self.action)

        def _js(self, m):
            self.js = m

        def _mega(self, m):
            self.mega = m

        def _obs(self, m):
            with self.lock:
                if self.recording:
                    q3 = self.mega.q3 if self.mega else m.q3_cmd
                    q5 = self.mega.q5 if self.mega else 0.0
                    self.obs.append((m.q, q3, q5, m.tau_m, m.g, m.r, m.dq))

        # -- motion
        def move_fw(self, q2, q3, q5) -> bool:
            """Move J2/J3/J5 to firmware angles (deg); J1/J6 stay where they are."""
            js = self.js
            if js is None:
                self.get_logger().error('no /joint_states')
                return False
            cur = dict(zip(js.name, js.position))
            names = ['joint_1', 'joint_2', 'joint_3', 'joint_5', 'joint_6']
            tgt = dict(cur)
            for n, v in (('joint_2', q2), ('joint_3', q3), ('joint_5', q5)):
                tgt[n] = self.jm.fw_to_urdf(n, math.radians(v))
            dmax = max(abs(tgt[n] - cur.get(n, 0.0)) for n in names)
            T = max(1.0, math.degrees(dmax) / self.speed + 0.5)
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = names
            pt = JointTrajectoryPoint()
            pt.positions = [float(tgt[n]) for n in names]
            pt.velocities = [0.0] * len(names)
            pt.time_from_start = Duration(sec=int(T), nanosec=int((T % 1) * 1e9))
            goal.trajectory.points = [pt]
            fut = self.client.send_goal_async(goal)
            while rclpy.ok() and not fut.done():
                time.sleep(0.02)
            gh = fut.result()
            if gh is None or not gh.accepted:
                self.get_logger().error('trajectory goal rejected')
                return False
            rf = gh.get_result_async()
            while rclpy.ok() and not rf.done():
                time.sleep(0.05)
            res = rf.result()
            ok = res is not None and res.result.error_code == 0
            if not ok:
                self.get_logger().error(f'trajectory failed: {getattr(res.result, "error_string", "")}')
            return ok

        def record(self):
            time.sleep(self.settle)
            with self.lock:
                self.obs = []
                self.recording = True
            time.sleep(self.hold)
            with self.lock:
                self.recording = False
                data = list(self.obs)
            if not data:
                return None
            n = len(data)
            mean = [sum(d[i] for d in data) / n for i in range(7)]
            std = math.sqrt(sum((d[3] - mean[3]) ** 2 for d in data) / n)
            return mean, std, n

        def run(self):
            poses = make_pose_list(self.q2s, self.q3s, self.q5s)
            log = self.get_logger()
            log.info(f'{len(poses)} poses x 2 approaches, about '
                     f'{len(poses) * 2 * (self.settle + self.hold + 3):.0f} s. Firmware frame (deg):')
            for p_ in poses:
                log.info(f'  J2 {p_[0]:7.1f}  J3 {p_[1]:7.1f}  J5 {p_[2]:7.1f}')
            if self.dry_run:
                return
            if not self.client.wait_for_server(timeout_sec=10.0):
                log.error(f'action server {self.action} not found: is control_node running?')
                return
            t0 = time.time()
            while self.js is None and time.time() - t0 < 5.0:
                time.sleep(0.1)
            if not self.assume_yes:
                ans = input('ROBOT WILL MOVE. Clear area, hand on E-STOP. Type "yes" to start: ')
                if ans.strip().lower() != 'yes':
                    log.info('cancelled')
                    return
            with open(self.out, 'w', newline='', encoding='utf-8') as f:
                w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
                w.writeheader()
                for i, (q2, q3, q5) in enumerate(poses):
                    for direction in (-1, +1):   # -1: come down from above, +1: come up from below
                        pre = q2 - direction * self.approach
                        if not (self.move_fw(pre, q3, q5) and self.move_fw(q2, q3, q5)):
                            log.error('motion failed, stopping (data so far is saved)')
                            return
                        r = self.record()
                        if r is None:
                            log.warn('no /j2/observer data during hold')
                            continue
                        mean, std, n = r
                        row = {'q2_deg': math.degrees(mean[0]), 'q3_deg': math.degrees(mean[1]),
                               'q5_deg': math.degrees(mean[2]), 'direction': direction,
                               'tau_m': mean[3], 'tau_std': std, 'g_fw': mean[4], 'r': mean[5],
                               'dq_dps': math.degrees(mean[6]), 'n': n,
                               'q2_target_deg': q2, 'q3_target_deg': q3, 'q5_target_deg': q5}
                        w.writerow({k: (f'{v:.5f}' if isinstance(v, float) else v)
                                    for k, v in row.items()})
                        f.flush()
                        log.info(f'[{i + 1}/{len(poses)}] dir {direction:+d}  q2 {row["q2_deg"]:7.2f}  '
                                 f'tau_m {mean[3]:7.3f} +- {std:.3f}  g_fw {mean[4]:7.3f}')
            log.info(f'done: {self.out}\nnext: ros2 run pbl6_driver j2_gravity fit {self.out}')

    rclpy.init(args=args)
    node = Collector()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
