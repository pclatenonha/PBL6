# pbl6_driver — read-only ROS2 driver for the PBL6 AR3

Stage 1 of the ROS2 plan (spec: `PBL6_CORE_CONTEXT_ROS2.md` §9). Wiring option A:
laptop with two USB ports, STM32 (J2, FOC) + Arduino Mega (J1, J3, J5, J6). J4 is broken
and is not published.

## Topics

| Topic | Type | Content |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | `joint_1,2,3,5,6`, URDF frame, rad. `joint_2` effort = τm [N·m]; other efforts NaN. 100 Hz |
| `/j2/observer` | `pbl6_interfaces/J2Observer` | every `J` line: q, q_des, dq, iq, id, iq*, τm, g, r, τf, flags... (firmware frame, SI) |
| `/mega/status` | `pbl6_interfaces/MegaStatus` | every `M` line: state, flags, q1/q3/q5/q6, lim, homed, qlen |
| `/pbl6/events` | `std_msgs/String` | `STM32 EV,...`, `MEGA EV,...`, and `E,...` error replies |

The node sends nothing to the robot except `PING` (5 Hz, can be turned off) and, only if
`forward_oq:=true`, `OQ q1 q3 q5 q6` to the STM32 at 10 Hz (as the GUI does, so J2 gravity
compensation sees the real J3).

## Run

```bash
# build (Ubuntu 22.04 + ROS2 Humble, Python 3.10)
git clone <this repo> PBL6 && cd PBL6/ros2_ws
sudo apt install python3-serial
colcon build --packages-select pbl6_interfaces pbl6_driver && source install/setup.bash

# without hardware: pty fake robot + driver
ros2 launch pbl6_driver driver.launch.py sim:=true
ros2 topic echo /joint_states

# real robot (use /dev/serial/by-id/... so the ports never swap)
ros2 launch pbl6_driver driver.launch.py \
    stm32_port:=/dev/serial/by-id/usb-STMicro...  mega_port:=/dev/serial/by-id/usb-Arduino...
```

Firmware → URDF angles: `urdf_deg = sign·fw_deg + offset_deg`, read from
`ar3_description/config/ar3.yaml` (`jN_fw_sign`, `jN_fw_offset_deg`) when that package is
installed, or from `joint_map_file:=...`. Without it, firmware angles are published as-is.

## Tests (no ROS needed)

```bash
pip install pyserial pytest pyyaml
cd ros2_ws/src/pbl6_driver && python3 -m pytest -q test
```

`test_serial_pty.py` runs the pty fake robot and checks J ≈ 100 Hz, M ≈ 50 Hz, events,
`send_and_wait`, and reconnect when the port appears later.

## Guesses to verify on the robot

- `J` fields `qd` = desired position and `dq` = velocity (m°/s). Spec does not say.
- Mega joint velocity is a finite difference of open-loop pulse counts, not a measurement.
- PING keepalive at 5 Hz: copied from the GUI; firmware may not need it.
- STM32 baud rate is ignored by USB CDC; Mega needs 250000 and ~2 s after opening.
- Sign/offset per joint come from `ar3_description` and are not measured yet.

## API for other modules

`Pbl6Driver` (in `driver_node.py`) exposes `node.stm32` / `node.mega` (`SerialLink`:
`send`, `send_and_wait(line, expect_prefix, timeout)`, `add_line_callback(prefix, cb)`),
`node.latest_j` / `node.latest_m` (firmware frame, SI, with `.stamp`), and `node.joint_map`.

## J2 gravity model (momentum observer)

See [GRAVITY_J2.md](GRAVITY_J2.md) (Vietnamese): `j2_gravity urdf`, `j2_gravity_collect`, `j2_gravity fit`, driver parameter `j2_gravity_file`.
