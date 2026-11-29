# ar3_moveit_config

MoveIt 2 (ROS 2 Humble, Ubuntu 22.04) cho AR3 5 khớp (J4 cố định). Nhóm `arm`: chuỗi `base_link` → `ee_link`,
khớp `joint_1, joint_2, joint_3, joint_5, joint_6`. IK: KDL, chỉ vị trí (`position_only_ik`),
vì 5 bậc tự do không đạt tư thế 6D tùy ý.

Cài phụ thuộc (Humble):

```bash
sudo apt install ros-humble-moveit ros-humble-control-msgs ros-humble-xacro \
  ros-humble-robot-state-publisher python3-serial
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
```

| Lệnh | Việc |
|---|---|
| `ros2 launch ar3_moveit_config demo.launch.py` | Thử MoveIt không cần robot (`fake_arm_node` chạy cùng bộ lập SEG) |
| `ros2 launch ar3_moveit_config robot.launch.py driver_params:=<file>.yaml` | Robot thật: `pbl6_driver control_node` + move_group + RViz |
| `ros2 service call /home std_srvs/srv/Trigger` | Về gốc J1, J3, J5, J6 (`HOME ALL`). J2 chưa có |
| `ros2 service call /stop std_srvs/srv/Trigger` | `STOP` Mega + `ABORT` STM32. **Không thay E-stop** |
| `ros2 service call /estop std_srvs/srv/Trigger` | `ESTOP` Mega + `ABORT` STM32 |
| `ros2 topic echo /collision` | `pbl6_interfaces/msg/Collision` từ `EV,COLL` |

Action: `/arm_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`).

## Cách action chạy (spec mục 5)
1. Kiểm tra: J2 ở HOLD, Mega IDLE, đã về gốc đủ 4 khớp, telemetry < 0,5 s, điểm đầu lệch < 2°.
2. Đổi URDF → firmware bằng `JointMap`, rad → độ.
3. Rút gọn còn ≤ 32 đoạn (mỗi đoạn ≥ 50 ms), giữ vận tốc MoveIt ở các điểm nút, dừng ở cuối.
4. Kiểm tra vmax/amax của từng quintic; vượt thì làm chậm cả quỹ đạo (cảnh báo trong log).
5. `QCLR` cả hai → `OQ` → từng `SEG` tới Mega rồi STM32 (chờ `OK SEG id`) → `ARM` → `RUN`.
6. STM32 còn ARMED sau 0,5 s → dừng. Chờ `EV,DONE,<id cuối>` từ cả hai.
7. Hủy / va chạm (CACT ≠ 0) / `EV,FAULT` / `EV,ABORT` / quá giờ → `STOP` + `ABORT` + `QCLR`.

## Giả định cần kiểm chứng (GUESS)
- Giới hạn khớp đọc từ `ar3_description/config/ar3.yaml` (J2 vmax 30 °/s, amax 60 °/s² là đoán).
- `joint_limits.yaml` = 80 % giới hạn firmware; nên đồng bộ với `ar3_description/config/ar3.yaml`.
- Hàng đợi Mega cũng 32 đoạn. Đoạn ngắn nhất 50 ms. Dung sai điểm đầu 2°, điểm cuối 0,02 rad.
- Mega trả `OK SEG id`, `OK RUN`, `OK HOME`, `OK EN`; `EV,DONE,id` báo đoạn đã xong.
- Dòng `SEG` dài tới ~80 byte, hơn bộ đệm 64 byte của Mega; GUI cũ vẫn gửi được nên giữ nguyên.
- Bắt mỗi điểm nút có gia tốc 0 (đặc tính quintic) làm gia tốc giữa đoạn cao hơn MoveIt tính,
  nên quỹ đạo có thể bị làm chậm ~1,2 lần.
- `/home` gửi `EN 1` trước `HOME ALL`. Về gốc J2 chưa làm (cần CALENC/FOC + jog tới công tắc).
- SRDF tắt va chạm theo AR4; nên chạy lại MoveIt Setup Assistant khi mesh AR3 xong.
