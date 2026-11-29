"""Fake arm for trying MoveIt without hardware.

Accepts FollowJointTrajectory on arm_controller/follow_joint_trajectory, runs it
through the same SEG planner as the real driver (so decimation and vmax/amax
slow-down are visible), and publishes /joint_states from the quintic segments.
URDF frame is used directly (identity JointMap).
"""
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState

from .trajectory import FW_JOINTS, JointSpec, DEFAULT_SPECS, TrajectoryError, plan_segments
from .trajectory_action import _plan_eval


class FakeArm(Node):
    def __init__(self):
        super().__init__("fake_arm")
        self.q = [0.0] * 5  # deg, URDF frame
        self.lock = threading.Lock()
        # wide limits: URDF limits are enforced by MoveIt already
        self.specs = {j: JointSpec(qmin=-360, qmax=360, vmax=DEFAULT_SPECS[j].vmax,
                                   amax=DEFAULT_SPECS[j].amax) for j in FW_JOINTS}
        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.create_timer(0.02, self._publish)
        ActionServer(self, FollowJointTrajectory, "arm_controller/follow_joint_trajectory",
                     execute_callback=self._execute,
                     cancel_callback=lambda _g: CancelResponse.ACCEPT,
                     callback_group=ReentrantCallbackGroup())

    def _publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(FW_JOINTS)
        with self.lock:
            msg.position = [math.radians(x) for x in self.q]
        self.pub.publish(msg)

    def _execute(self, gh):
        res = FollowJointTrajectory.Result()
        traj = gh.request.trajectory
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points]
        pos = [list(p.positions) for p in traj.points]
        vel = [list(p.velocities) if p.velocities else None for p in traj.points]
        with self.lock:
            start = list(self.q)
        try:
            plan = plan_segments(traj.joint_names, times, pos, vel, start, specs=self.specs)
        except TrajectoryError as e:
            res.error_code, res.error_string = res.INVALID_GOAL, str(e)
            gh.abort()
            return res
        for w in plan.warnings:
            self.get_logger().info(w)
        self.get_logger().info(f"{len(plan.segments)} SEG, {plan.total_s:.2f} s")
        t0 = time.monotonic()
        while (t := time.monotonic() - t0) < plan.total_s:
            if gh.is_cancel_requested:
                gh.canceled()
                return res
            with self.lock:
                self.q = _plan_eval(plan, start, t)
            time.sleep(0.01)
        with self.lock:
            self.q = list(plan.segments[-1].q_end) if plan.segments else start
        res.error_code = res.SUCCESSFUL
        gh.succeed()
        return res


def main(args=None):
    rclpy.init(args=args)
    node = FakeArm()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
