"""Unit tests for pbl6_driver.gravity and the j2_gravity CLI (no ROS needed)."""
import csv
import math
import os
import random
import shutil
import subprocess
import sys

import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..'))
from pbl6_driver.gravity import (G0, J2Gravity, PointMass, Sample, UrdfModel,  # noqa: E402
                                 best_fit, fit_from_urdf, fit_j2_gravity, urdf_j2_gravity_fw)
from pbl6_driver.identify_gravity import CSV_FIELDS, main as cli_main, make_pose_list  # noqa: E402
from pbl6_driver.joint_map import JointMap  # noqa: E402

# Planar 2-link arm, both axes along y (horizontal). At q = 0 the links point up (+z).
PLANAR = """<robot name="t">
  <link name="base"/>
  <link name="l1"><inertial><origin xyz="0 0 0.2"/><mass value="2.0"/></inertial></link>
  <link name="l2"><inertial><origin xyz="0 0 0.1"/><mass value="1.0"/></inertial></link>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/><axis xyz="0 1 0"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0 0 0.3" rpy="0 0 0"/><axis xyz="0 1 0"/></joint>
</robot>"""


def test_planar_gravity_matches_hand_formula():
    m = UrdfModel.from_string(PLANAR)
    for q1, q2 in [(0, 0), (0.5, 0), (0.3, -0.7), (1.57, 1.0), (-2.0, 0.4)]:
        tau = m.gravity_torques({'j1': q1, 'j2': q2})
        # rotation about +y moves +z toward +x; gravity pulls -z.
        # holding torque about +y = -(r_x * F_z) * (-1) ... worked out: tau = -g * sum m*x
        x1 = 0.2 * math.sin(q1)
        x2 = 0.3 * math.sin(q1) + 0.1 * math.sin(q1 + q2)
        exp1 = -G0 * (2.0 * x1 + 1.0 * x2)
        exp2 = -G0 * (1.0 * 0.1 * math.sin(q1 + q2))
        assert tau['j1'] == pytest.approx(exp1, abs=1e-9)
        assert tau['j2'] == pytest.approx(exp2, abs=1e-9)


def test_point_mass_adds_torque():
    m = UrdfModel.from_string(PLANAR)
    q = {'j1': 0.4, 'j2': 0.2}
    base = m.gravity_torques(q)['j2']
    more = m.gravity_torques(q, [PointMass('l2', 0.5, (0, 0, 0.2))])['j2']
    assert more - base == pytest.approx(-G0 * 0.5 * 0.2 * math.sin(0.6), abs=1e-9)


def _synthetic(true: J2Gravity, fs=0.6, noise=0.05, seed=1):
    rnd = random.Random(seed)
    out = []
    for q2, q3, q5 in make_pose_list([-60, -30, 0, 30, 60], [0, 50, 100, 140], [-60, 0, 60]):
        for d in (-1, 1):
            r = [math.radians(v) for v in (q2, q3, q5)]
            # friction opposes the last motion: coming up (+1) the motor pushed up
            tau = true.g(*r) + d * fs + rnd.gauss(0, noise)
            out.append(Sample(*r, tau=tau, direction=d))
    return out


def test_fit_recovers_firmware_form():
    true = J2Gravity(a2=-18.0, p2_deg=-15.0, a3=-4.0, p3_deg=10.0)
    fit = fit_j2_gravity(_synthetic(true), s3=1)
    assert fit.model.a2 == pytest.approx(true.a2, abs=0.1)
    assert fit.model.p2_deg == pytest.approx(true.p2_deg, abs=0.5)
    assert fit.model.a3 == pytest.approx(true.a3, abs=0.1)
    assert fit.model.p3_deg == pytest.approx(true.p3_deg, abs=1.5)
    assert fit.friction_static == pytest.approx(0.6, abs=0.03)
    assert fit.rms < 0.08
    assert not fit.model.firmware_compatible()


def test_best_fit_detects_reversed_j3_and_j5():
    true = J2Gravity(a2=-18.0, p2_deg=-15.0, a3=-4.0, p3_deg=10.0, a5=-0.4, p5_deg=0.0, s3=-1)
    data = _synthetic(true)
    best, fits = best_fit(data, use_j5=True)
    assert best.model.s3 == -1
    assert fits[1].rms > 5 * fits[-1].rms
    assert best.model.a5 == pytest.approx(-0.4, abs=0.06)
    assert best.model.firmware_compatible()  # s3 = -1 and A5: needs a firmware change


def test_amplitude_phase_convention_matches_firmware_default():
    # A2 -21.26, P2 -20.86 (spec 3.5) must survive a round trip through the fit
    true = J2Gravity()
    fit = fit_j2_gravity(_synthetic(true, fs=0.0, noise=0.0), s3=1)
    assert fit.model.a2 == pytest.approx(-21.26, abs=1e-6)
    assert fit.model.p2_deg == pytest.approx(-20.86, abs=1e-6)
    assert fit.model.jset_commands()[0] == 'JSET A2 -21.2600'


def test_fit_from_planar_urdf_is_exact():
    # fit_from_urdf on the planar model with an identity joint map: closed form is exact
    m = UrdfModel.from_string(PLANAR.replace('"j1"', '"joint_2"').replace('"j2"', '"joint_3"'))
    jm = JointMap()
    r = fit_from_urdf(m, jm, use_j5=False)
    assert r.rms < 1e-9
    # A2 term = (2*0.2 + 1*0.3) * g, A3 term = 1*0.1*g
    assert abs(r.model.a2) == pytest.approx(0.7 * G0, rel=1e-6)
    assert abs(r.model.a3) == pytest.approx(0.1 * G0, rel=1e-6)
    assert urdf_j2_gravity_fw(m, jm, 0.3, 0.2) == pytest.approx(r.model.g(0.3, 0.2), abs=1e-9)


def test_cli_fit_on_csv(tmp_path, capsys):
    true = J2Gravity(a2=-20.0, p2_deg=-20.0, a3=-3.0, p3_deg=5.0)
    path = tmp_path / 'd.csv'
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        w.writeheader()
        for s in _synthetic(true):
            w.writerow({'q2_deg': math.degrees(s.q2), 'q3_deg': math.degrees(s.q3),
                        'q5_deg': math.degrees(s.q5), 'direction': s.direction,
                        'tau_m': s.tau, 'tau_std': 0.05, 'g_fw': 0.0, 'r': 0.0,
                        'dq_dps': 0.0, 'n': 200})
    out = tmp_path / 'j2.yaml'
    assert cli_main(['fit', str(path), '--out', str(out)]) == 0
    txt = capsys.readouterr().out
    assert 'JSET A2 -20.0' in txt or 'JSET A2 -19.9' in txt
    import yaml
    data = yaml.safe_load(out.read_text())
    assert [x.split()[1] for x in data['jset']] == ['A2', 'P2', 'A3', 'P3']


AR3_XACRO = os.path.join(HERE, '..', '..', 'ar3_description', 'urdf', 'ar3.urdf.xacro')


@pytest.mark.skipif(shutil.which('xacro') is None, reason='xacro not installed')
def test_ar3_urdf_loads_and_j2_is_horizontal(tmp_path):
    desc = os.path.abspath(os.path.join(HERE, '..', '..', 'ar3_description'))
    files = {}
    for name in ('ar3.urdf.xacro', 'ar3_macro.xacro'):
        with open(os.path.join(desc, 'urdf', name)) as f:
            files[name] = f.read().replace('$(find ar3_description)', desc)
    files['ar3.urdf.xacro'] = files['ar3.urdf.xacro'].replace(
        desc + '/urdf/ar3_macro.xacro', str(tmp_path / 'ar3_macro.xacro'))
    for name, txt in files.items():
        (tmp_path / name).write_text(txt)
    xml = subprocess.run(['xacro', str(tmp_path / 'ar3.urdf.xacro')], check=True,
                         capture_output=True, text=True).stdout
    m = UrdfModel.from_string(xml)
    assert m.movable_joints() == ['joint_1', 'joint_2', 'joint_3', 'joint_5', 'joint_6']
    _, pa = m.forward({})
    assert abs(pa['joint_2'][1][2]) < 1e-3  # J2 axis horizontal
    # J1 (vertical axis) has no effect on J2 gravity
    jm = JointMap.from_yaml(os.path.join(desc, 'config', 'ar3.yaml'))
    a = urdf_j2_gravity_fw(m, jm, 0.5, 0.8, 0.2, q1_fw=0.0)
    b = urdf_j2_gravity_fw(m, jm, 0.5, 0.8, 0.2, q1_fw=1.2)
    assert a == pytest.approx(b, abs=1e-9)
