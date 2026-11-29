"""SerialLink against the pty fake robot (no ROS needed)."""
import threading
import time

import pytest

from pbl6_driver import protocol
from pbl6_driver.serial_link import SerialLink
from pbl6_driver import sim_robot


@pytest.fixture
def sim(tmp_path):
    stm, mega = str(tmp_path / 'stm32'), str(tmp_path / 'mega')
    th = threading.Thread(target=sim_robot.main,
                          args=(['--stm32', stm, '--mega', mega, '--duration', '4'],),
                          daemon=True)
    th.start()
    for _ in range(100):
        import os
        if os.path.exists(stm) and os.path.exists(mega):
            break
        time.sleep(0.02)
    yield stm, mega
    th.join(timeout=6)


def test_reads_telemetry_and_events(sim):
    stm_path, mega_path = sim
    got = {'J': 0, 'M': 0, 'EV': []}
    stm = SerialLink('STM32', stm_path, ping_period=0.2)
    mega = SerialLink('MEGA', mega_path, 250000, boot_delay=0.2)

    def on(line):
        item = protocol.parse_line(line)
        if isinstance(item, protocol.JTelemetry):
            got['J'] += 1
        elif isinstance(item, protocol.MTelemetry):
            got['M'] += 1
        elif isinstance(item, protocol.Event):
            got['EV'].append(item.kind)

    stm.add_line_callback('', on)
    mega.add_line_callback('', on)
    stm.start()
    mega.start()
    try:
        assert stm.wait_connected(2) and mega.wait_connected(2)
        assert stm.send_and_wait('VER', 'OK', timeout=1.0) == 'OK VER'
        assert mega.send_and_wait('SEG 5 200 0 0 0 0 0', 'OK SEG', 1.0) == 'OK SEG 5'
        time.sleep(1.5)
    finally:
        stm.stop()
        mega.stop()
    # ~100 Hz and ~50 Hz over >1.5 s
    assert got['J'] > 120, got
    assert got['M'] > 55, got
    assert 'DONE' in got['EV'] and 'HOMED' in got['EV']


def test_reconnects_when_port_appears(tmp_path):
    path = str(tmp_path / 'late')
    link = SerialLink('LATE', path, reconnect_period=0.1)
    lines = []
    link.add_line_callback('J', lines.append)
    link.start()
    try:
        time.sleep(0.3)
        assert not link.connected
        dev = sim_robot.FakeMcu('LATE', path)
        try:
            assert link.wait_connected(2)
            time.sleep(0.1)
            dev.write(sim_robot.j_line(1, 0.0))
            for _ in range(50):
                if lines:
                    break
                time.sleep(0.02)
            assert lines and lines[0].startswith('J,')
        finally:
            dev.close()
    finally:
        link.stop()
