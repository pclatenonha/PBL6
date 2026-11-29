"""Unit tests for pbl6_driver.trajectory (no ROS needed)."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from pbl6_driver.trajectory import (  # noqa: E402
    DEFAULT_SPECS, FW_JOINTS, JointSpec, TrajectoryError, plan_segments, quintic_eval)

IDENT = {j: JointSpec(qmin=-170, qmax=170, vmax=s.vmax, amax=s.amax)
         for j, s in DEFAULT_SPECS.items()}
ROS_ORDER = ["joint_1", "joint_2", "joint_3", "joint_5", "joint_6"]


def dense_traj(target_deg, T=4.0, n=40):
    """Smooth rest-to-rest move from 0 like a MoveIt trajectory, with velocities."""
    times, pos, vel = [], [], []
    for k in range(n + 1):
        t = T * k / n
        tau = t / T
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        ds = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / T
        times.append(t)
        pos.append([math.radians(d * s) for d in target_deg])
        vel.append([math.radians(d * ds) for d in target_deg])
    return times, pos, vel


def test_quintic_endpoints():
    q, v, a = quintic_eval(0, 1, 10, 2, 2.0, 0.0)
    assert (q, v, a) == pytest.approx((0, 1, 0))
    q, v, a = quintic_eval(0, 1, 10, 2, 2.0, 1.0)
    assert (q, v, a) == pytest.approx((10, 2, 0), abs=1e-9)


def test_dense_trajectory_fits_queue_and_ends_at_target():
    target = [30, 10, 20, -15, 45]
    t, p, v = dense_traj(target, T=4.0, n=200)
    plan = plan_segments(ROS_ORDER, t, p, v, [0] * 5, specs=IDENT)
    assert 1 <= len(plan.segments) <= 32
    assert plan.segments[-1].q_end == pytest.approx(target)
    assert plan.segments[-1].v_end == [0.0] * 5
    assert plan.total_s == pytest.approx(4.0, abs=0.05)
    assert plan.time_scale == 1.0
    ids = [s.seg_id for s in plan.segments]
    assert ids == list(range(1, len(ids) + 1))


def test_joint_order_is_remapped():
    order = ["joint_6", "joint_5", "joint_3", "joint_2", "joint_1"]
    target = {"joint_1": 10, "joint_2": 20, "joint_3": 30, "joint_5": 40, "joint_6": 50}
    p = [[0] * 5, [math.radians(target[j]) for j in order]]
    plan = plan_segments(order, [0.0, 10.0], p, None, [0] * 5, specs=IDENT)
    assert plan.segments[-1].q_end == pytest.approx([target[j] for j in FW_JOINTS])


def test_too_fast_is_slowed_down_and_respects_limits():
    target = [90, 0, 0, 0, 0]  # 90 deg on J1 in 0.5 s >> vmax 40
    t, p, v = dense_traj(target, T=0.5, n=20)
    plan = plan_segments(ROS_ORDER, t, p, v, [0] * 5, specs=IDENT)
    assert plan.time_scale > 1.0
    assert plan.total_s >= 1.875 * 90 / 40  # quintic peak vel bound
    with pytest.raises(TrajectoryError):
        plan_segments(ROS_ORDER, t, p, v, [0] * 5, specs=IDENT, allow_slowdown=False)


def test_rejects_start_mismatch_limits_and_joint_set():
    t, p, v = dense_traj([10] * 5)
    with pytest.raises(TrajectoryError, match="away from the current"):
        plan_segments(ROS_ORDER, t, p, v, [5, 0, 0, 0, 0], specs=IDENT)
    t2, p2, v2 = dense_traj([200, 0, 0, 0, 0], T=20)
    with pytest.raises(TrajectoryError, match="outside"):
        plan_segments(ROS_ORDER, t2, p2, v2, [0] * 5, specs=IDENT)
    with pytest.raises(TrajectoryError, match="mismatch"):
        plan_segments(ROS_ORDER[:4] + ["joint_4"], t, p, v, [0] * 5, specs=IDENT)


def test_sign_offset_conversion():
    specs = dict(IDENT)
    specs["joint_3"] = JointSpec(sign=-1, offset_deg=-90, qmin=-170, qmax=170, vmax=25, amax=50)
    # URDF joint_3 = -60 deg  ->  fw = (-60 - -90) * -1 = -30
    p = [[0, 0, math.radians(-90), 0, 0], [0, 0, math.radians(-60), 0, 0]]
    plan = plan_segments(ROS_ORDER, [0.0, 5.0], p, None, [0, 0, 0, 0, 0], specs=specs)
    assert plan.segments[-1].q_end[2] == pytest.approx(-30)


def test_seg_line_format_is_short():
    t, p, v = dense_traj([-123.45, -99.99, 139.99, -99.99, -149.99], T=20, n=100)
    specs = {j: JointSpec(qmin=-170, qmax=170, vmax=100, amax=200) for j in FW_JOINTS}
    plan = plan_segments(ROS_ORDER, t, p, v, [0] * 5, specs=specs)
    for line in plan.lines():
        assert line.startswith("SEG ")
        assert len(line.split()) == 13
        assert len(line) + 1 <= 96, line  # one line well under 2x the 64 B Mega buffer


def test_load_specs_from_ar3_yaml(tmp_path):
    from pbl6_driver.trajectory import load_specs_from_yaml
    f = tmp_path / "ar3.yaml"
    f.write_text("j2_vmax_dps: 30.0\nj2_amax_dps2: 60.0\nj3_fw_min_deg: -5\n"
                 "j3_fw_offset_deg: -90.0\nj6_fw_sign: -1\n")
    s = load_specs_from_yaml(str(f))
    assert (s["joint_2"].vmax, s["joint_2"].amax, s["joint_3"].qmin) == (30, 60, -5)
    assert (s["joint_3"].offset_deg, s["joint_6"].sign) == (-90, -1)
    s = load_specs_from_yaml(str(f), with_mapping=False)
    assert (s["joint_3"].offset_deg, s["joint_6"].sign) == (0, 1)
