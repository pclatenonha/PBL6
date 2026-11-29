"""FollowJointTrajectory action, home/stop/estop services and /collision.

Attaches to the read-only driver node (driver_node.py), which owns the two
serial links (node.stm32, node.mega), the latest telemetry (node.latest_j,
node.latest_m, firmware frame, SI units) and node.joint_map (URDF <-> firmware).

Execution follows spec section 5 (wiring option A, two USB ports):
    QCLR both -> OQ to STM32 -> each SEG to Mega then STM32 (wait OK SEG id)
    -> ARM (STM32) -> RUN (Mega raises SYNC) -> wait EV,DONE,<last id> on both.
If the STM32 is still ARMED 0.5 s after RUN, the queue is cleared and the
goal aborted.

Untested on hardware and not yet run under ROS: written without a ROS install.
Items marked GUESS are assumptions to check.
"""

from __future__ import annotations

import math
import threading
import time
from typing import List, Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from pbl6_interfaces.msg import Collision

from .trajectory import (FW_JOINTS, JointSpec, DEFAULT_SPECS, Plan, TrajectoryError,
                         load_specs_from_yaml, plan_segments, quintic_eval)

# STM32 joint states (spec 3.3) and Mega states (spec 4)
J2_HOLD, J2_ARMED, J2_TRAJ = 1, 2, 3
MEGA_IDLE, MEGA_RUN = 0, 3
MEGA_ALL_HOMED = 0x0F


def _get(obj, *names, default=None):
    """Read the first existing attribute; telemetry field names may differ."""
    for n in names:
        if obj is not None and hasattr(obj, n):
            return getattr(obj, n)
    return default


class TrajectoryExecutor:
    def __init__(self, node: Node):
        self.node = node
        self.log = node.get_logger()
        if node.stm32 is None or node.mega is None:
            raise RuntimeError("trajectory execution needs both serial links "
                               "(enable_stm32 and enable_mega must be true)")
        self.cb = ReentrantCallbackGroup()

        p = node.declare_parameter
        self.action_name = p("trajectory.action_name",
                             "arm_controller/follow_joint_trajectory").value
        self.require_homed = p("trajectory.require_homed", True).value
        self.min_seg_s = p("trajectory.min_segment_s", 0.05).value          # GUESS
        self.start_tol_deg = p("trajectory.start_tolerance_deg", 2.0).value  # GUESS
        self.goal_tol_rad = p("trajectory.default_goal_tolerance_rad", 0.02).value  # GUESS
        self.allow_slowdown = p("trajectory.allow_slowdown", True).value
        self.seg_timeout = p("trajectory.seg_ack_timeout_s", 1.0).value
        self.home_timeout = p("home.timeout_s", 120.0).value                  # GUESS
        self.home_enable_first = p("home.enable_drivers_first", True).value  # GUESS
        # Limits in the firmware frame (deg, deg/s, deg/s^2): ar3_description/config/ar3.yaml,
        # then per-joint parameter overrides. node.joint_map does the URDF<->fw mapping.
        limits_file = p("trajectory.limits_file", "").value or _default_limits_file()
        base = dict(DEFAULT_SPECS)
        if limits_file:
            try:
                base = load_specs_from_yaml(limits_file, with_mapping=False)
                self.log.info(f"joint limits from {limits_file}")
            except OSError as e:
                self.log.warn(f"cannot read {limits_file} ({e}), using built-in limits")
        self.specs = {}
        for j in FW_JOINTS:
            d = base[j]
            self.specs[j] = JointSpec(
                sign=1.0, offset_deg=0.0,
                qmin=p(f"limits.{j}.qmin_deg", float(d.qmin)).value,
                qmax=p(f"limits.{j}.qmax_deg", float(d.qmax)).value,
                vmax=p(f"limits.{j}.vmax_deg_s", float(d.vmax)).value,
                amax=p(f"limits.{j}.amax_deg_s2", float(d.amax)).value,
            )
            self.log.info(f"{j}: fw [{self.specs[j].qmin:.0f}, {self.specs[j].qmax:.0f}] deg, "
                          f"vmax {self.specs[j].vmax:.0f}, amax {self.specs[j].amax:.0f}")

        self._busy = threading.Lock()      # one goal or home at a time
        self._ev_lock = threading.Lock()
        self._done = {"stm32": 0, "mega": 0}
        self._fault: Optional[str] = None
        self._homed_events: List[str] = []
        self._homefail: Optional[str] = None
        self._next_seg_id = 1

        self.collision_pub = node.create_publisher(Collision, "collision", 10)
        node.stm32.add_line_callback("EV,", self._on_stm32_event)
        node.mega.add_line_callback("EV,", self._on_mega_event)

        self.server = ActionServer(
            node, FollowJointTrajectory, self.action_name,
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=self.cb)
        node.create_service(Trigger, "home", self._srv_home, callback_group=self.cb)
        node.create_service(Trigger, "stop", self._srv_stop, callback_group=self.cb)
        node.create_service(Trigger, "estop", self._srv_estop, callback_group=self.cb)
        self.log.info(f"trajectory action ready on {self.action_name}")

    # ------------------------------------------------------------------ events
    def _on_stm32_event(self, line: str):
        parts = line.strip().split(",")
        kind = parts[1].upper() if len(parts) > 1 else ""
        with self._ev_lock:
            if kind == "DONE" and len(parts) > 2:
                self._done["stm32"] = _int(parts[2])
            elif kind == "COLL":
                r_nm = _int(parts[2]) / 1000.0 if len(parts) > 2 else 0.0
                cact = _int(parts[3]) if len(parts) > 3 else 0
                self._publish_collision(r_nm, cact)
                if cact != 0:
                    self._fault = f"collision on J2, r = {r_nm:.2f} N·m (CACT {cact})"
            elif kind in ("FAULT", "ABORT"):
                self._fault = f"STM32 {kind} flags={parts[2] if len(parts) > 2 else '?'}"

    def _on_mega_event(self, line: str):
        parts = line.strip().split(",")
        kind = parts[1].upper() if len(parts) > 1 else ""
        with self._ev_lock:
            if kind == "DONE" and len(parts) > 2:
                self._done["mega"] = _int(parts[2])
            elif kind == "FAULT":
                self._fault = f"Mega FAULT flags={parts[2] if len(parts) > 2 else '?'}"
            elif kind == "HOMED" and len(parts) > 2:
                self._homed_events.append(parts[2].upper())
            elif kind == "HOMEFAIL":
                self._homefail = parts[2] if len(parts) > 2 else "?"

    def _publish_collision(self, r_nm: float, cact: int):
        msg = Collision()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.joint_name = "joint_2"
        msg.residual = float(r_nm)
        msg.action = int(cact)
        self.collision_pub.publish(msg)  # publish is thread safe in rclpy

    # ------------------------------------------------------------- telemetry
    def _current_fw_deg(self) -> List[float]:
        j, m = self.node.latest_j, self.node.latest_m
        if j is None or m is None:
            raise TrajectoryError("no telemetry yet from STM32 and/or Mega")
        now = self.node.get_clock().now()
        for name, t in (("STM32", j), ("Mega", m)):
            age = (now - t.stamp).nanoseconds * 1e-9
            if age > 0.5:
                raise TrajectoryError(f"{name} telemetry is {age:.1f} s old")
        q = [_get(m, "q1"), _get(j, "q"), _get(m, "q3"), _get(m, "q5"), _get(m, "q6")]
        return [math.degrees(x) for x in q]

    def _preflight(self):
        j, m = self.node.latest_j, self.node.latest_m
        st = _get(j, "state", "st")
        if st != J2_HOLD:
            raise TrajectoryError(f"J2 must be in HOLD (st=1) before a trajectory, it is st={st}")
        mst = _get(m, "state", "st")
        if mst != MEGA_IDLE:
            raise TrajectoryError(f"Mega must be IDLE (0), it is state={mst}")
        if self.require_homed and (_get(m, "homed", default=0) & MEGA_ALL_HOMED) != MEGA_ALL_HOMED:
            raise TrajectoryError("Mega joints not all homed; call /home first "
                                  "(or set trajectory.require_homed false)")

    # ----------------------------------------------------------------- action
    def _on_goal(self, goal):
        if self._busy.locked():
            self.log.warn("rejecting goal: another trajectory or homing is running")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, gh):
        result = FollowJointTrajectory.Result()
        if not self._busy.acquire(blocking=False):
            result.error_code = result.INVALID_GOAL
            result.error_string = "busy"
            gh.abort()
            return result
        self._sent = False
        try:
            return self._run_goal(gh, result)
        except Exception as e:  # never leave the robot armed on an exception
            self.log.error(f"trajectory failed: {e}")
            if self._sent:
                self._halt(soft=True)
            result.error_code = result.INVALID_GOAL if isinstance(e, TrajectoryError) \
                else result.PATH_TOLERANCE_VIOLATED
            result.error_string = str(e)
            gh.abort()
            return result
        finally:
            self._busy.release()

    def _run_goal(self, gh, result):
        traj = gh.request.trajectory
        names = list(traj.joint_names)
        jm = self.node.joint_map
        self._preflight()
        cur = self._current_fw_deg()

        # URDF rad -> firmware rad with the driver's JointMap; trajectory.py does rad->deg.
        times, pos, vel = [], [], []
        for pt in traj.points:
            times.append(pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9)
            pos.append([jm.urdf_to_fw(n, q) for n, q in zip(names, pt.positions)])
            vel.append([jm.vel_urdf_to_fw(n, v) for n, v in zip(names, pt.velocities)]
                       if len(pt.velocities) == len(names) else None)
        plan = plan_segments(names, times, pos, vel, cur, specs=self.specs,
                             first_seg_id=self._next_seg_id, min_seg_s=self.min_seg_s,
                             start_tol_deg=self.start_tol_deg,
                             allow_slowdown=self.allow_slowdown)
        for w in plan.warnings:
            self.log.warn(w)
        if not plan.segments:
            result.error_code = result.SUCCESSFUL
            gh.succeed()
            return result
        # ids grow across goals so a late EV,DONE from an old goal is not mistaken
        self._next_seg_id = (plan.last_id + 1) if plan.last_id < 30000 else 1

        with self._ev_lock:
            self._done = {"stm32": 0, "mega": 0}
            self._fault = None

        self._load_and_start(plan, cur)
        return self._monitor(gh, result, plan, cur, names)

    def _load_and_start(self, plan: Plan, cur_deg: List[float]):
        stm, mega = self.node.stm32, self.node.mega
        self._sent = True
        mega.send_and_wait("QCLR", "OK QCLR")
        stm.send_and_wait("QCLR", "OK QCLR")
        q1, _, q3, q5, q6 = cur_deg
        stm.send(f"OQ {q1:.2f} {q3:.2f} {q5:.2f} {q6:.2f}")  # no reply (spec 3.4)
        for seg in plan.segments:
            line = seg.to_line()
            mega.send_and_wait(line, f"OK SEG {seg.seg_id}", self.seg_timeout)
            stm.send_and_wait(line, f"OK SEG {seg.seg_id}", self.seg_timeout)
        stm.send_and_wait("ARM", "OK ARM")
        try:
            mega.send_and_wait("RUN", "OK RUN", 1.0)
        except Exception:
            stm.send("QCLR")
            raise
        # spec 5 step 6: STM32 must leave ARMED quickly once SYNC rises
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.5:
            if _get(self.node.latest_j, "state", "st") == J2_TRAJ:
                return
            time.sleep(0.02)
        if _get(self.node.latest_j, "state", "st") == J2_ARMED:
            self._halt(soft=True)
            raise TrajectoryError("STM32 still ARMED 0.5 s after RUN (no SYNC edge?)")

    def _monitor(self, gh, result, plan: Plan, start_deg, names):
        total = plan.total_s
        deadline = time.monotonic() + total * 1.5 + 2.0  # GUESS margin
        t_start = time.monotonic()
        fb = FollowJointTrajectory.Feedback()
        fb.joint_names = list(FW_JOINTS)
        while rclpy.ok():
            if gh.is_cancel_requested:
                self._halt(soft=True)
                gh.canceled()
                result.error_code = result.SUCCESSFUL
                result.error_string = "canceled"
                return result
            with self._ev_lock:
                fault = self._fault
                done = self._done["stm32"] >= plan.last_id and self._done["mega"] >= plan.last_id
            if fault:
                self._halt(soft=True)
                result.error_code = result.PATH_TOLERANCE_VIOLATED
                result.error_string = fault
                gh.abort()
                return result
            elapsed = time.monotonic() - t_start
            if not done and elapsed > total:
                # fallback if EV,DONE is per segment only or got lost: both back at rest
                done = (_get(self.node.latest_j, "state", "st") == J2_HOLD and
                        _get(self.node.latest_m, "state", "st") == MEGA_IDLE)
            if done:
                break
            if time.monotonic() > deadline:
                self._halt(soft=True)
                result.error_code = result.PATH_TOLERANCE_VIOLATED
                result.error_string = f"timeout: not done after {deadline - t_start:.1f} s"
                gh.abort()
                return result
            self._publish_feedback(gh, fb, plan, start_deg, elapsed)
            time.sleep(0.05)

        # goal tolerance on the final point
        target = plan.segments[-1].q_end
        tol = {t.name: t.position for t in gh.request.goal_tolerance if t.position > 0}
        try:
            actual = self._current_fw_deg()
        except TrajectoryError:
            actual = target
        for j, a, b in zip(FW_JOINTS, actual, target):
            lim = tol.get(j, self.goal_tol_rad)
            if abs(math.radians(a - b)) > lim:
                result.error_code = result.GOAL_TOLERANCE_VIOLATED
                result.error_string = f"{j} ended {a - b:+.2f} deg from target"
                gh.abort()
                return result
        result.error_code = result.SUCCESSFUL
        gh.succeed()
        return result

    def _publish_feedback(self, gh, fb, plan: Plan, start_deg, elapsed):
        jm = self.node.joint_map
        desired = _plan_eval(plan, start_deg, elapsed)
        try:
            actual = self._current_fw_deg()
        except TrajectoryError:
            return
        fb.header.stamp = self.node.get_clock().now().to_msg()
        to_urdf = [jm.fw_to_urdf(j, math.radians(d)) for j, d in zip(FW_JOINTS, desired)]
        act_urdf = [jm.fw_to_urdf(j, math.radians(a)) for j, a in zip(FW_JOINTS, actual)]
        fb.desired = JointTrajectoryPoint(positions=to_urdf)
        fb.actual = JointTrajectoryPoint(positions=act_urdf)
        fb.error = JointTrajectoryPoint(positions=[a - d for a, d in zip(act_urdf, to_urdf)])
        gh.publish_feedback(fb)

    # ------------------------------------------------------------------ stops
    def _halt(self, soft: bool):
        """Stop both boards. soft: Mega decelerates (STOP); else ESTOP."""
        for fn in (lambda: self.node.mega.send("STOP" if soft else "ESTOP"),
                   lambda: self.node.stm32.send("ABORT"),
                   lambda: self.node.mega.send("QCLR"),
                   lambda: self.node.stm32.send("QCLR")):
            try:
                fn()
            except Exception as e:  # keep going: the other board must still stop
                self.log.error(f"halt: {e}")

    def _srv_stop(self, _req, res):
        self._halt(soft=True)
        with self._ev_lock:
            self._fault = "stopped by /stop"
        res.success, res.message = True, "STOP sent to Mega, ABORT to STM32"
        return res

    def _srv_estop(self, _req, res):
        self._halt(soft=False)
        with self._ev_lock:
            self._fault = "stopped by /estop"
        res.success = True
        res.message = "ESTOP sent (software only, does not replace the hardware E-stop)"
        return res

    def _srv_home(self, _req, res):
        """Home the four Mega joints (HOME ALL: J6 -> J5 -> J3 -> J1).

        J2 is not homed here: it needs the FOC start-up (CALENC/ECAL + FOC) and the
        jog-to-switch + HOMESET sequence from robot_gui.py. TODO separate service.
        """
        if not self._busy.acquire(blocking=False):
            res.success, res.message = False, "busy: a trajectory or homing is running"
            return res
        try:
            with self._ev_lock:
                self._homed_events, self._homefail = [], None
            mega = self.node.mega
            if self.home_enable_first:
                mega.send_and_wait("EN 1", "OK EN")
            mega.send_and_wait("HOME ALL", "OK HOME", 2.0)
            deadline = time.monotonic() + self.home_timeout
            while time.monotonic() < deadline:
                with self._ev_lock:
                    fail, homed = self._homefail, set(self._homed_events)
                if fail:
                    res.success, res.message = False, f"homing failed on {fail}"
                    return res
                if {"J1", "J3", "J5", "J6"} <= homed:
                    res.success, res.message = True, "J1, J3, J5, J6 homed (J2 not included)"
                    return res
                time.sleep(0.1)
            mega.send("STOP")
            res.success, res.message = False, f"homing timeout after {self.home_timeout:.0f} s"
            return res
        except Exception as e:
            res.success, res.message = False, f"homing error: {e}"
            return res
        finally:
            self._busy.release()


def _default_limits_file() -> str:
    try:
        import os
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("ar3_description"), "config", "ar3.yaml")
    except Exception:
        return ""


def _plan_eval(plan: Plan, start_deg, t: float) -> List[float]:
    q0, v0, t0 = list(start_deg), [0.0] * 5, 0.0
    for s in plan.segments:
        if t <= t0 + s.duration_s:
            tau = max(0.0, (t - t0) / s.duration_s)
            return [quintic_eval(q0[i], v0[i], s.q_end[i], s.v_end[i], s.duration_s, tau)[0]
                    for i in range(5)]
        q0, v0, t0 = s.q_end, s.v_end, t0 + s.duration_s
    return list(q0)


def _int(s: str) -> int:
    try:
        return int(float(s))
    except ValueError:
        return 0
