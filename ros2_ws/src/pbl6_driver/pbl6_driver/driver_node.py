"""pbl6_driver node: read-only driver for the PBL6 AR3 (phase A wiring, 2 USB).

Opens the STM32 (J2, USB CDC) and Arduino Mega (J1/J3/J5/J6, 250000 baud)
ports, parses telemetry and publishes:
  /joint_states   sensor_msgs/JointState  (URDF frame; joint_2 effort = tau_m)
  /j2/observer    pbl6_interfaces/J2Observer  (every J line, firmware frame)
  /mega/status    pbl6_interfaces/MegaStatus  (every M line, firmware frame)
  /pbl6/events    std_msgs/String  ("STM32 EV,..." / "MEGA EV,..." / "... E,...")

It sends nothing to the MCUs except the optional PING keepalive and, if
forward_oq is set, 'OQ q1 q3 q5 q6' to the STM32.
Other modules (trajectory action) use node.stm32 / node.mega (SerialLink),
node.latest_j / node.latest_m and node.joint_map.
"""

from __future__ import annotations

import math
import os
import threading
import time
from typing import Optional

import rclpy
try:  # present in Humble and later
    from rclpy.executors import ExternalShutdownException
except ImportError:  # pragma: no cover
    class ExternalShutdownException(Exception):
        pass
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from pbl6_interfaces.msg import J2Observer, MegaStatus

from . import protocol
from .joint_map import JointMap
from .serial_link import SerialLink
from .state import StateAggregator


def _default_joint_map_file() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('ar3_description'), 'config', 'ar3.yaml')
        return p if os.path.isfile(p) else ''
    except Exception:
        return ''


class Pbl6Driver(Node):
    def __init__(self, **kwargs):
        super().__init__('pbl6_driver', **kwargs)
        p = self.declare_parameter
        p('enable_stm32', True)
        p('stm32_port', '/dev/ttyACM0')
        p('stm32_baud', 115200)          # ignored by USB CDC
        p('stm32_ping_period', 0.2)      # s, 0 = off
        p('enable_mega', True)
        p('mega_port', '/dev/ttyACM1')
        p('mega_baud', 250000)
        p('mega_boot_delay', 2.0)        # s, Mega resets when the port opens
        p('mega_ping_period', 0.2)
        p('publish_rate', 100.0)         # Hz, /joint_states
        p('stale_timeout', 0.5)          # s, drop joints with no fresh telemetry
        p('joint_map_file', '')          # '' = ar3_description/config/ar3.yaml if installed
        p('frame_id', '')
        # Send 'OQ q1 q3 q5 q6' (deg, firmware frame) to the STM32 at this rate
        # from Mega telemetry so J2 gravity compensation sees the real J3.
        # The GUI does this at 10 Hz. Off by default: this node is read-only.
        p('forward_oq', False)
        p('forward_oq_rate', 10.0)
        # YAML written by 'j2_gravity fit --out': its 'jset' lines (JSET A2/P2/A3/P3)
        # are sent to the STM32 every time the port (re)connects. '' = off.
        p('j2_gravity_file', '')
        gp = lambda n: self.get_parameter(n).value  # noqa: E731

        path = gp('joint_map_file') or _default_joint_map_file()
        if path:
            self.joint_map = JointMap.from_yaml(path)
            self.get_logger().info(f'joint map from {path}: {self.joint_map}')
        else:
            self.joint_map = JointMap()
            self.get_logger().warn('no joint map file (ar3_description not found): '
                                   'publishing firmware angles as URDF angles')

        self._lock = threading.Lock()
        self._agg = StateAggregator(self.joint_map, stale_timeout=gp('stale_timeout'))
        self._frame_id = gp('frame_id')
        self.parse_errors = 0

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub_js = self.create_publisher(JointState, 'joint_states', qos)
        self.pub_obs = self.create_publisher(J2Observer, 'j2/observer', qos)
        self.pub_mega = self.create_publisher(MegaStatus, 'mega/status', qos)
        self.pub_ev = self.create_publisher(String, 'pbl6/events', QoSProfile(depth=50))

        self.stm32: Optional[SerialLink] = None
        self.mega: Optional[SerialLink] = None
        if gp('enable_stm32'):
            self.stm32 = SerialLink('STM32', gp('stm32_port'), gp('stm32_baud'),
                                    boot_delay=0.0, ping_period=gp('stm32_ping_period'),
                                    log=self._log)
            self.stm32.add_line_callback('', self._on_stm32_line)
        if gp('enable_mega'):
            self.mega = SerialLink('MEGA', gp('mega_port'), gp('mega_baud'),
                                   boot_delay=gp('mega_boot_delay'),
                                   ping_period=gp('mega_ping_period'), log=self._log)
            self.mega.add_line_callback('', self._on_mega_line)

        self._t_start = time.monotonic()
        self._last_j_state = None
        self._last_m_state = None
        self.create_timer(1.0 / gp('publish_rate'), self._publish_joint_states)
        self.create_timer(2.0, self._watchdog)
        if gp('forward_oq') and self.stm32 is not None and self.mega is not None:
            self.create_timer(1.0 / gp('forward_oq_rate'), self._forward_oq)
            self.get_logger().info('forward_oq enabled: sending OQ to STM32')
        self._jset_lines = self._load_jset(gp('j2_gravity_file'))
        self._jset_sent = False
        if self._jset_lines and self.stm32 is not None:
            self.create_timer(0.5, self._send_jset)
        for link in (self.stm32, self.mega):
            if link is not None:
                link.start()

    def _load_jset(self, path: str):
        if not path:
            return []
        import yaml
        try:
            with open(path, 'r', encoding='utf-8') as f:
                lines = [str(x) for x in (yaml.safe_load(f) or {}).get('jset', [])]
        except OSError as e:
            self.get_logger().error(f'j2_gravity_file: {e}')
            return []
        bad = [x for x in lines if not x.upper().startswith('JSET ')]
        if bad:
            self.get_logger().error(f'j2_gravity_file: only JSET lines allowed, got {bad}')
            return []
        self.get_logger().info(f'J2 gravity parameters from {path}: {lines}')
        return lines

    def _send_jset(self) -> None:
        if not self.stm32.connected:
            self._jset_sent = False  # send again after a reconnect
            return
        if self._jset_sent:
            return
        try:
            for line in self._jset_lines:
                self.stm32.send_and_wait(line, 'OK', timeout=1.0)
            self._jset_sent = True
            self.get_logger().info('J2 gravity parameters sent to STM32')
        except Exception as e:
            self.get_logger().warn(f'JSET failed, retrying: {e}', throttle_duration_sec=5.0)

    # ------------------------------------------------------------ public API
    @property
    def latest_j(self) -> Optional[protocol.JTelemetry]:
        with self._lock:
            return self._agg.j

    @property
    def latest_m(self) -> Optional[protocol.MTelemetry]:
        with self._lock:
            return self._agg.m

    def destroy_node(self):
        for link in (self.stm32, self.mega):
            if link is not None:
                link.stop()
        super().destroy_node()

    # ------------------------------------------------------------- internals
    def _log(self, level: str, msg: str) -> None:
        lg = self.get_logger()
        {'debug': lg.debug, 'info': lg.info, 'warn': lg.warn,
         'error': lg.error}.get(level, lg.info)(msg)

    def _parse(self, src: str, line: str):
        try:
            return protocol.parse_line(line)
        except protocol.ParseError as e:
            self.parse_errors += 1
            self.get_logger().warn(f'{src}: {e}', throttle_duration_sec=2.0)
            return None

    def _event(self, src: str, item) -> None:
        self.pub_ev.publish(String(data=f'{src} {item.raw}'))
        if isinstance(item, protocol.Event):
            if item.kind in ('FAULT', 'COLL', 'ABORT', 'HOMEFAIL'):
                self.get_logger().warn(f'{src} event: {item.raw}')
            else:
                self.get_logger().info(f'{src} event: {item.raw}')
        elif isinstance(item, protocol.Reply) and not item.ok:
            self.get_logger().warn(f'{src} error reply: {item.raw}')

    def _on_stm32_line(self, line: str) -> None:
        item = self._parse('STM32', line)
        if isinstance(item, protocol.JTelemetry):
            stamp = self.get_clock().now()
            item.stamp = stamp
            with self._lock:
                self._agg.update_j(item, time.monotonic())
            self.pub_obs.publish(self._to_observer(item, stamp))
            st = (item.state, item.flags)
            if st != self._last_j_state:
                self._last_j_state = st
                self.get_logger().info(f'J2 state: {protocol.describe_j(item)}')
        elif isinstance(item, protocol.MTelemetry):
            self.get_logger().warn('STM32 port is sending M lines: ports swapped?',
                                   throttle_duration_sec=5.0)
        elif isinstance(item, (protocol.Event, protocol.Reply)):
            self._event('STM32', item)

    def _on_mega_line(self, line: str) -> None:
        item = self._parse('MEGA', line)
        if isinstance(item, protocol.MTelemetry):
            stamp = self.get_clock().now()
            item.stamp = stamp
            with self._lock:
                self._agg.update_m(item, time.monotonic())
            self.pub_mega.publish(self._to_mega_status(item, stamp))
            st = (item.state, item.flags, item.homed)
            if st != self._last_m_state:
                self._last_m_state = st
                self.get_logger().info(f'Mega state: {protocol.describe_m(item)}')
        elif isinstance(item, protocol.JTelemetry):
            self.get_logger().warn('Mega port is sending J lines: ports swapped?',
                                   throttle_duration_sec=5.0)
        elif isinstance(item, (protocol.Event, protocol.Reply)):
            self._event('MEGA', item)

    def _to_observer(self, t: protocol.JTelemetry, stamp) -> J2Observer:
        m = J2Observer()
        m.header.stamp = stamp.to_msg()
        m.header.frame_id = self._frame_id
        m.mcu_ms = t.mcu_ms & 0xFFFFFFFF
        m.state = t.state & 0xFF
        m.flags = t.flags & 0xFFFF
        m.q, m.q_des, m.dq = t.q, t.q_des, t.dq
        m.iq, m.id, m.iq_cmd = t.iq, t.id, t.iq_cmd
        m.tau_m, m.g, m.r, m.tau_f = t.tau_m, t.g, t.r, t.tau_f
        m.seg_id = t.seg_id
        m.qlen = t.qlen & 0xFFFF
        m.isr_us = t.isr_us & 0xFFFF
        m.q3_cmd = t.q3_cmd
        return m

    def _to_mega_status(self, t: protocol.MTelemetry, stamp) -> MegaStatus:
        m = MegaStatus()
        m.header.stamp = stamp.to_msg()
        m.header.frame_id = self._frame_id
        m.mcu_ms = t.mcu_ms & 0xFFFFFFFF
        m.state = t.state & 0xFF
        m.flags = t.flags & 0xFF
        m.q1, m.q3, m.q5, m.q6 = t.q1, t.q3, t.q5, t.q6
        m.lim = t.lim & 0xFF
        m.homed = t.homed & 0xFF
        m.qlen = t.qlen & 0xFFFF
        m.seg_id = t.seg_id
        m.cpu_percent = max(0, min(255, t.cpu_percent))
        return m

    def _publish_joint_states(self) -> None:
        with self._lock:
            arr = self._agg.build(time.monotonic())
        if not arr.name:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.name = arr.name
        msg.position = arr.position
        msg.velocity = arr.velocity
        msg.effort = arr.effort
        self.pub_js.publish(msg)

    def _forward_oq(self) -> None:
        now = time.monotonic()
        with self._lock:
            m = self._agg.m if self._agg.m_fresh(now) else None
        if m is None or not self.stm32.connected:
            return
        deg = [math.degrees(v) for v in (m.q1, m.q3, m.q5, m.q6)]
        try:
            self.stm32.send('OQ ' + ' '.join(f'{d:.3f}' for d in deg))
        except Exception as e:
            self.get_logger().warn(f'OQ send failed: {e}', throttle_duration_sec=5.0)

    def _watchdog(self) -> None:
        now = time.monotonic()
        if now - self._t_start < self.get_parameter('mega_boot_delay').value + 2.0:
            return  # startup grace (Mega bootloader)
        with self._lock:
            jf, mf = self._agg.j_fresh(now), self._agg.m_fresh(now)
        if self.stm32 is not None and not jf:
            self.get_logger().warn(
                f'no J telemetry from STM32 ({"connected" if self.stm32.connected else "port not open"}'
                f' {self.stm32.port})', throttle_duration_sec=10.0)
        if self.mega is not None and not mf:
            self.get_logger().warn(
                f'no M telemetry from Mega ({"connected" if self.mega.connected else "port not open"}'
                f' {self.mega.port})', throttle_duration_sec=10.0)


def main(args=None):
    rclpy.init(args=args)
    node = Pbl6Driver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
