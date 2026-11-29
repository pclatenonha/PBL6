import math

import pytest

from pbl6_driver import protocol
from pbl6_driver.joint_map import JointMap
from pbl6_driver.state import StateAggregator
from pbl6_driver.sim_robot import j_line, m_line, reply_for

J = 'J,12345,1,512,10000,10500,-2000,1200,-5,1300,-21000,-20500,300,400,7,3,14,45000'
M = 'M,999,3,0,-90000,45000,1000,-2000,16,15,4,7,23'


def test_parse_j_units():
    t = protocol.parse_j(J)
    assert t.mcu_ms == 12345 and t.state == 1 and t.flags == 512
    assert t.q == pytest.approx(math.radians(10.0))
    assert t.q_des == pytest.approx(math.radians(10.5))
    assert t.dq == pytest.approx(math.radians(-2.0))
    assert t.iq == pytest.approx(1.2) and t.id == pytest.approx(-0.005)
    assert t.iq_cmd == pytest.approx(1.3)
    assert t.tau_m == pytest.approx(-21.0) and t.g == pytest.approx(-20.5)
    assert t.r == pytest.approx(0.3) and t.tau_f == pytest.approx(0.4)
    assert (t.seg_id, t.qlen, t.isr_us) == (7, 3, 14)
    assert t.q3_cmd == pytest.approx(math.radians(45.0))
    assert protocol.flag_names(t.flags, protocol.J_FLAGS) == ['NOHOME']


def test_parse_m_units():
    t = protocol.parse_m(M)
    assert t.state == 3 and t.lim == 16 and t.homed == 15 and t.cpu_percent == 23
    assert t.q1 == pytest.approx(math.radians(-90))
    assert t.q6 == pytest.approx(math.radians(-2))


@pytest.mark.parametrize('line', ['J,1,2,3', 'M,1,2', 'J,a,b,c,d,e,f,g,h,i,j,k,l,m,n,o,p,q'])
def test_bad_lines_raise(line):
    with pytest.raises(protocol.ParseError):
        protocol.parse_line(line)


def test_parse_line_kinds():
    assert isinstance(protocol.parse_line(J), protocol.JTelemetry)
    assert isinstance(protocol.parse_line(M + '\r\n'), protocol.MTelemetry)
    ev = protocol.parse_line('EV,COLL,2100,1')
    assert ev.kind == 'COLL' and ev.args == ['2100', '1']
    assert protocol.parse_line('OK SEG 3').ok
    e = protocol.parse_line('E,NOTFOC')
    assert not e.ok and e.text == 'NOTFOC'
    assert protocol.parse_line('T,1,2,3') is None
    assert protocol.parse_line('') is None
    assert protocol.parse_line('j,' + J[2:]).mcu_ms == 12345  # case-insensitive


def test_joint_map_roundtrip_and_yaml(tmp_path):
    f = tmp_path / 'ar3.yaml'
    f.write_text('ar3:\n  joints:\n    j3_fw_sign: -1\n    j3_fw_offset_deg: -90\n')
    jm = JointMap.from_yaml(str(f))
    assert jm.fw_to_urdf('joint_3', math.radians(30)) == pytest.approx(math.radians(-120))
    for v in (-1.0, 0.0, 0.7):
        assert jm.urdf_to_fw('joint_3', jm.fw_to_urdf('joint_3', v)) == pytest.approx(v)
    assert jm.fw_to_urdf('joint_1', 0.5) == 0.5
    assert jm.vel_fw_to_urdf('joint_3', 1.0) == -1.0


def test_aggregator_merges_and_drops_stale():
    agg = StateAggregator(JointMap(), stale_timeout=0.5)
    assert agg.build(0.0).name == []
    agg.update_j(protocol.parse_j(J), 10.0)
    agg.update_m(protocol.parse_m(M), 10.0)
    s = agg.build(10.1)
    assert s.name == ['joint_1', 'joint_2', 'joint_3', 'joint_5', 'joint_6']
    i2 = s.name.index('joint_2')
    assert s.effort[i2] == pytest.approx(-21.0)
    assert math.isnan(s.effort[0])
    # Mega goes stale, STM32 keeps coming
    agg.update_j(protocol.parse_j(J), 10.8)
    assert agg.build(10.9).name == ['joint_2']


def test_aggregator_mega_velocity():
    agg = StateAggregator(JointMap(), mega_vel_alpha=1.0)
    agg.update_m(protocol.parse_m('M,1000,0,0,0,0,0,0,0,0,0,0,0'), 0.0)
    agg.update_m(protocol.parse_m('M,1020,0,0,200,0,0,0,0,0,0,0,0'), 0.02)
    s = agg.build(0.03)
    assert s.velocity[s.name.index('joint_1')] == pytest.approx(math.radians(10.0))


def test_sim_lines_parse():
    assert isinstance(protocol.parse_line(j_line(5, 1.0)), protocol.JTelemetry)
    assert isinstance(protocol.parse_line(m_line(5, 1.0)), protocol.MTelemetry)
    assert reply_for('PING') is None and reply_for('SEG 4 100 0 0 0 0 0') == 'OK SEG 4'
