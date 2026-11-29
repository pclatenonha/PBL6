"""Fake PBL6 robot on two pseudo-terminals, for testing without hardware.

    ros2 run pbl6_driver sim_robot            # or: python3 -m pbl6_driver.sim_robot
    ros2 run pbl6_driver driver_node --ros-args \
        -p stm32_port:=/tmp/pbl6_stm32 -p mega_port:=/tmp/pbl6_mega

Creates /tmp/pbl6_stm32 and /tmp/pbl6_mega (symlinks to pty slaves) and
streams J (100 Hz) and M (50 Hz) telemetry with slow sine motion on every
joint. Replies 'OK <cmd>' to any command except PING/JOG/OQ (no reply), like
the firmware. It does not model the robot; it only exercises the protocol.
No ROS dependency.
"""

from __future__ import annotations

import argparse
import math
import os
import pty
import select
import sys
import time
import tty

NO_REPLY = {'PING', 'JOG', 'OQ'}


class FakeMcu:
    def __init__(self, name: str, link_path: str):
        self.name = name
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.slave_name = os.ttyname(slave)
        # keep slave fd open so the pty does not hang up when the client closes
        self._slave_fd = slave
        self.link_path = link_path
        if os.path.islink(link_path) or os.path.exists(link_path):
            os.remove(link_path)
        os.symlink(self.slave_name, link_path)
        self.rxbuf = bytearray()
        self.commands = []

    def write(self, line: str) -> None:
        try:
            os.write(self.master, (line + '\n').encode('ascii'))
        except OSError:
            pass

    def poll_commands(self):
        out = []
        while True:
            r, _, _ = select.select([self.master], [], [], 0)
            if not r:
                break
            try:
                data = os.read(self.master, 1024)
            except OSError:
                break
            if not data:
                break
            self.rxbuf.extend(data)
        while b'\n' in self.rxbuf:
            i = self.rxbuf.index(b'\n')
            line = self.rxbuf[:i].decode('ascii', 'replace').strip()
            del self.rxbuf[:i + 1]
            if line:
                out.append(line)
                self.commands.append(line)
        return out

    def close(self):
        for fd in (self.master, self._slave_fd):
            try:
                os.close(fd)
            except OSError:
                pass
        try:
            os.remove(self.link_path)
        except OSError:
            pass


def reply_for(cmd: str):
    word = cmd.split()[0].upper()
    if word in NO_REPLY:
        return None
    if word == 'SEG':
        parts = cmd.split()
        return f'OK SEG {parts[1] if len(parts) > 1 else ""}'.rstrip()
    return f'OK {word}'


def j_line(ms: int, t: float) -> str:
    q = 20.0 * math.sin(0.5 * t)                     # deg
    dq = 20.0 * 0.5 * math.cos(0.5 * t)              # deg/s
    g = -21.26 * math.cos(math.radians(q - 20.86))   # N*m
    tau_m = g + 0.5 * math.tanh(dq / 0.57) + 0.02 * math.sin(40 * t)
    iq = tau_m / (50 * 0.8 * 0.318)
    r = tau_m - g - 0.5 * math.tanh(dq / 0.57)
    vals = [ms, 1, 0,
            round(q * 1000), round(q * 1000), round(dq * 1000),
            round(iq * 1000), 0, round(iq * 1000),
            round(tau_m * 1000), round(g * 1000), round(r * 1000),
            round(0.5 * math.tanh(dq / 0.57) * 1000),
            -1, 0, 12, 0]
    return 'J,' + ','.join(str(v) for v in vals)


def m_line(ms: int, t: float) -> str:
    qs = [30 * math.sin(0.3 * t), 45 + 30 * math.sin(0.4 * t),
          20 * math.sin(0.6 * t), 60 * math.sin(0.2 * t)]
    vals = [ms, 0, 0] + [round(q * 1000) for q in qs] + [0, 0xF, 0, -1, 7]
    return 'M,' + ','.join(str(v) for v in vals)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--stm32', default='/tmp/pbl6_stm32')
    ap.add_argument('--mega', default='/tmp/pbl6_mega')
    ap.add_argument('--duration', type=float, default=0.0, help='seconds, 0 = forever')
    ap.add_argument('--j-rate', type=float, default=100.0)
    ap.add_argument('--m-rate', type=float, default=50.0)
    a = ap.parse_args(argv)

    stm = FakeMcu('STM32', a.stm32)
    mega = FakeMcu('MEGA', a.mega)
    print(f'sim: STM32 on {a.stm32} -> {stm.slave_name}', flush=True)
    print(f'sim: Mega  on {a.mega} -> {mega.slave_name}', flush=True)

    t0 = time.monotonic()
    next_j = next_m = t0
    sent_ev = False
    try:
        while True:
            now = time.monotonic()
            t = now - t0
            if a.duration and t > a.duration:
                break
            ms = int(t * 1000)
            if now >= next_j:
                next_j += 1.0 / a.j_rate
                stm.write(j_line(ms, t))
            if now >= next_m:
                next_m += 1.0 / a.m_rate
                mega.write(m_line(ms, t))
            if not sent_ev and t > 1.0:
                sent_ev = True
                stm.write('EV,DONE,0')
                mega.write('EV,HOMED,J1,-170000')
            for dev in (stm, mega):
                for cmd in dev.poll_commands():
                    rep = reply_for(cmd)
                    if rep:
                        dev.write(rep)
            time.sleep(0.001)
    except KeyboardInterrupt:
        pass
    finally:
        stm.close()
        mega.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
