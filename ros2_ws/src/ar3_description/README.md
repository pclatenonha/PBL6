# ar3_description

URDF cho robot Annin AR3 của đề tài PBL6: **5 khớp** (J1, J2, J3, J5, J6), **J4 hỏng nên là joint `fixed` tại 0°**.
Dựa trên `annin_ar4_description` nhánh `humble` của [ycheng517/ar4_ros_driver](https://github.com/ycheng517/ar4_ros_driver/tree/humble) (MIT, xem `LICENSE.ar4_ros_driver`), dùng mesh và kích thước AR4 MK1 (trùng động học AR3).

## Chạy thử (Ubuntu 22.04 + ROS 2 Humble)

```bash
sudo apt install ros-humble-xacro ros-humble-joint-state-publisher-gui ros-humble-robot-state-publisher ros-humble-rviz2
cd ros2_ws
colcon build --packages-select ar3_description
source install/setup.bash
ros2 launch ar3_description display.launch.py
```

Cửa sổ `joint_state_publisher_gui` chỉ có 5 thanh trượt (không có joint_4).

## Thông tin cho các gói khác

| Mục | Giá trị |
|---|---|
| File chính | `urdf/ar3.urdf.xacro` (macro: `urdf/ar3_macro.xacro`, `xacro:ar3_robot`) |
| Tên robot | `ar3` |
| Cây link | `world` → `base_link` → `link_1` … `link_6` → `ee_link` |
| Khớp chuyển động | `joint_1`, `joint_2`, `joint_3`, `joint_5`, `joint_6` |
| Khớp khóa | `joint_4` (fixed) |
| Tip cho MoveIt | `ee_link` (tâm mặt bích link_6) |
| Tham số | `config/ar3.yaml` (độ); đổi bằng arg `robot_parameters_file:=...` |

## Quy ước góc (quan trọng cho driver)

URDF dùng gốc 0 hình học của AR4 MK1 (tay dựng đứng, cẳng tay nằm ngang). Firmware dùng góc riêng. Quan hệ:

```
q_urdf_deg = jN_fw_sign * q_fw_deg + jN_fw_offset_deg
```

Giới hạn trong URDF được tính từ giới hạn firmware (mục 3.5, 4 của `PBL6_CORE_CONTEXT_ROS2.md`) qua công thức này. Driver phải đọc cùng `sign`/`offset` từ `config/ar3.yaml`.

| Khớp | Firmware (°) | sign / offset | URDF (°) | vmax (°/s) | amax (°/s²) | effort |
|---|---|---|---|---|---|---|
| J1 | −165 … 165 | 1 / 0 | −165 … 165 | 40 | 80 | — |
| J2 | −100 … 100 | 1 / 0 | −100 … 100 | 30\* | 60\* | 35,6 N·m |
| J3 | −5 … 140 | 1 / −90\* | −95 … 50 | 25 | 50 | — |
| J5 | −100 … 100 | 1 / 0 | −100 … 100 | 40 | 80 | — |
| J6 | −150 … 150 | 1 / 0 | −150 … 150 | 60 | 120 | — |

\* đoán. **Tất cả sign/offset đều [cần kiểm chứng]** trên robot thật: jog từng khớp theo chiều dương firmware và so với rviz2.

## Việc còn phải kiểm chứng

- `sign`/`offset` cả 5 khớp, nhất là J2 (phụ thuộc góc gán ở `HOMESET`) và J3 (−90° là đoán từ phần mềm gốc AR3).
- vmax/amax của J2 (tài liệu không ghi).
- Dải J2 ±100° rộng hơn hành trình cơ khí AR4 MK1 (−42 … 90°), cần so với tay thật.
- Khối lượng, quán tính là số AR4 MK1, chưa cân AR3.
