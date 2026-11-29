# ar3_description

URDF cho robot Annin AR3 của đề tài PBL6: **5 khớp** (J1, J2, J3, J5, J6), **J4 hỏng nên là joint `fixed` tại 0°**.
Dựa trên `annin_ar4_description` nhánh `humble` của [ycheng517/ar4_ros_driver](https://github.com/ycheng517/ar4_ros_driver/tree/humble) (MIT, xem `LICENSE.ar4_ros_driver`). Mesh và vị trí các khớp lấy từ [ongdexter/ar3_core](https://github.com/ongdexter/ar3_core) (MIT, xem `LICENSE.ar3_core`), tức hình dạng chi tiết AR3 thật.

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

URDF dùng gốc 0 của ar3_core: tất cả bằng 0 là tay và cẳng tay đều dựng đứng; J3 = 90° là cẳng tay nằm ngang. Firmware dùng góc riêng. Quan hệ:

```
q_urdf_deg = jN_fw_sign * q_fw_deg + jN_fw_offset_deg
```

Giới hạn trong URDF được tính từ giới hạn firmware (mục 3.5, 4 của `PBL6_CORE_CONTEXT_ROS2.md`) qua công thức này. Driver phải đọc cùng `sign`/`offset` từ `config/ar3.yaml`.

| Khớp | Firmware (°) | sign / offset | URDF (°) | vmax (°/s) | amax (°/s²) | effort |
|---|---|---|---|---|---|---|
| J1 | −165 … 165 | 1 / 0 | −165 … 165 | 40 | 80 | — |
| J2 | −100 … 100 | 1 / 0 | −100 … 100 | 30\* | 60\* | 35,6 N·m |
| J3 | −5 … 140 | 1 / 0 | −5 … 140 | 25 | 50 | — |
| J5 | −100 … 100 | 1 / 0 | −100 … 100 | 40 | 80 | — |
| J6 | −150 … 150 | 1 / 0 | −150 … 150 | 60 | 120 | — |

\* đoán. **Tất cả sign/offset đều [cần kiểm chứng]** trên robot thật: jog từng khớp theo chiều dương firmware và so với rviz2.

## Việc còn phải kiểm chứng

- `sign`/`offset` cả 5 khớp, nhất là J2 (phụ thuộc góc gán ở `HOMESET`) và J3 (offset 0 vì dải ar3_core 1…143,7° gần trùng dải firmware).
- vmax/amax của J2 (tài liệu không ghi).
- Dải J2 ±100° rộng hơn hành trình trong ar3_core (−39,6 … 90°), cần so với tay thật.
- Khối lượng, quán tính là số AR4 MK1 (ar3_core và rpetrasch dùng y hệt), tổng ~2,8 kg; mô-men trọng lực ở J2 tính ra thấp hơn mô hình firmware (~21 N·m) nhiều. Cần cân từng khâu hoặc nhận dạng.

## So với các URDF AR3 khác

- `ongdexter/ar3_core`: nguồn của mesh và vị trí khớp hiện tại. Khác AR4 MK1: 5/7 mesh khác, kích thước lệch < 1 mm, mặt bích J6 ngắn hơn (21,2 mm so với 36,25 mm), J3 lệch gốc 90°.
- `rpetrasch/AR_Robotic_Arm_Cockpit` (`src/ar3_description/urdf`): lấy từ AR4 MK1, mesh/kích thước/khối lượng trùng bản AR4 cũ; khác ở tên `tool0` thay cho `ee_link` và phần bàn, khay, camera.
