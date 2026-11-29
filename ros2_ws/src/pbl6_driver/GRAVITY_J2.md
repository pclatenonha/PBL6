# Bù trọng trường J2 cho bộ quan sát động lượng

## 1. URDF hiện tại mô hình gì, chưa mô hình gì

| Phần | Có trong URDF | Nguồn | Tin được không |
|---|---|---|---|
| Động học (vị trí trục, chiều dài khâu) | Có, 5 khớp (J4 khóa ở 0) | AR4 MK1, cùng kích thước AR3 | Gần đúng. Cần kiểm chiều/offset góc (`ar3.yaml`) |
| Khối lượng, tâm khối, quán tính | Có | Chép nguyên AR4 MK1 | **Không.** Tổng khối lượng sau J2 chỉ 1,24 kg |
| Dụng cụ / tải ở đầu | Không | | |
| Ma sát, mô-men răng | Không (URDF không có chỗ cho các thứ này) | | |

Kiểm tra bằng `j2_gravity urdf`: URDF dự đoán mô-men trọng trường J2 lớn nhất chỉ
khoảng **3,1 N·m**. Firmware đang giả định **21,26 N·m** (mục 3.5). Lệch khoảng 8 lần, nên
**không dùng khối lượng URDF cho bộ quan sát**. Phải nhận dạng trên robot thật.

Tin tốt: với tay có trục J2, J3, J5 song song và nằm ngang, mô-men trọng trường tại J2
có dạng chính xác

    g = A2·cos(q2 + P2) + A3·cos(q2 + q3 + P3) + A5·cos(q2 + q3 + q5 + P5)

J1 (trục đứng) không ảnh hưởng. Firmware đã dùng hai số hạng đầu. Chỉ cần đo đúng 4 số
A2, P2, A3, P3 (và kiểm xem A5 có đáng kể không). Không cần biết khối lượng từng khâu.

Số liệu đo trong đơn vị tau_m của firmware, nên sai số Km và hiệu suất hộp số tự triệt
tiêu trong r = tau_m − g − tau_f.

## 2. Công cụ

| Lệnh | Việc làm | Cần robot |
|---|---|---|
| `ros2 run pbl6_driver j2_gravity urdf` | In bảng mô-men URDF dự đoán | Không |
| `ros2 run pbl6_driver j2_gravity_collect` | Robot đi qua các tư thế, giữ yên, ghi tau_m ra CSV | **Có, robot chạy** |
| `ros2 run pbl6_driver j2_gravity fit FILE.csv --out j2_gravity.yaml` | Tính A2 P2 A3 P3, in lệnh `JSET` | Không |
| tham số driver `j2_gravity_file` | Tự gửi các lệnh `JSET` xuống STM32 mỗi lần kết nối | Có |

Mỗi tư thế được tới hai lần: một lần đi xuống từ trên, một lần đi lên từ dưới. Ma sát hai
lần ngược dấu nên phép fit tách được ma sát ra khỏi trọng trường. Phép fit cũng thử cả
`q2 + q3` và `q2 − q3`, để phát hiện trường hợp chiều J3 của firmware ngược với chiều thật
(khi đó công thức trong firmware sai và cần sửa).

## 3. Làm từng bước

### Bước 0. Cập nhật code và build (một lần)

```bash
cd ~/PBL6
git pull
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### Bước 1. Xem URDF dự đoán gì (không cần robot)

```bash
ros2 run pbl6_driver j2_gravity urdf
```

### Bước 2. Chuẩn bị robot

1. Bật nguồn, cắm 2 cổng USB. Tay cầm sẵn nút dừng khẩn.
2. Dùng GUI như thường lệ: CALENC (đỡ tay), FOC, về gốc J2 (`HOMESET`) và về gốc 4 khớp Mega.
3. Trong console của GUI gửi `JSET CACT 0` (chỉ báo va chạm, không dừng), vì mô hình g
   chưa đúng nên r sẽ lớn.
4. Đóng GUI để nhả cổng COM cho ROS.

### Bước 3. Chạy driver có điều khiển quỹ đạo (cửa sổ terminal 1)

```bash
ros2 run pbl6_driver control_node --ros-args --params-file \
  ~/PBL6/ros2_ws/src/pbl6_driver/config/driver.yaml
```

### Bước 4. Xem trước danh sách tư thế (cửa sổ terminal 2, robot chưa chạy)

```bash
ros2 run pbl6_driver j2_gravity_collect --ros-args -p dry_run:=true
```

Mặc định (góc firmware, độ): J2 ∈ {−40, −20, 0, 20, 40}, J3 ∈ {20, 70, 120}, J5 = 0.
**Hãy tự kiểm tra các tư thế này không va vào bàn hay thân robot** [cần kiểm chứng].
Muốn đổi, thêm ví dụ `-p q2_deg:="[-30.0, 0.0, 30.0]" -p q3_deg:="[30.0, 100.0]"`.
Muốn đo ảnh hưởng của J5, thêm `-p q5_deg:="[-60.0, 0.0, 60.0]"`.

### Bước 5. Đo (robot sẽ chạy, khoảng 3–4 phút)

```bash
cd ~
ros2 run pbl6_driver j2_gravity_collect
```

Gõ `yes` khi được hỏi. Kết quả lưu vào file `~/j2_gravity_<ngày_giờ>.csv`.

### Bước 6. Tính tham số

```bash
ros2 run pbl6_driver j2_gravity fit ~/j2_gravity_*.csv --out ~/j2_gravity.yaml
```

Thêm `--j5` nếu đã đo nhiều góc J5. Màn hình in ra:
- A2 P2 A3 P3, sai số RMS và lớn nhất (N·m). Sai số lớn nhất nên nhỏ hơn RTH/2 = 0,75 N·m.
- Ma sát tĩnh ước lượng.
- `NOTE:` nếu chiều J3 ngược hoặc J5 đáng kể (cần sửa firmware).
- Các lệnh `JSET A2 ...` để gửi xuống STM32.

### Bước 7. Dùng tham số mới

Cách 1: dán các dòng `JSET` vào console GUI (và lưu vào cấu hình GUI).

Cách 2: để driver ROS tự gửi mỗi khi kết nối:

```bash
ros2 run pbl6_driver control_node --ros-args --params-file \
  ~/PBL6/ros2_ws/src/pbl6_driver/config/driver.yaml -p j2_gravity_file:=$HOME/j2_gravity.yaml
```

Sau đó giữ robot ở vài tư thế khác nhau và xem `ros2 topic echo /j2/observer --field r`.
r phải gần 0 (dưới khoảng 0,5 N·m) khi không ai chạm vào tay. Khi đó mới đặt lại `CACT 1`.

## 4. Các điểm còn đoán [cần kiểm chứng]

- Danh sách tư thế mặc định có an toàn với bàn đặt robot hay không.
- `approach_deg` = 4°: phải lớn hơn độ rơ hộp số J2.
- q3 lấy từ số xung Mega (vòng hở). Nếu J3 mất bước thì dữ liệu sai.
- Chưa mô hình quán tính, Coriolis khi J3 chạy nhanh (hạn chế 3 trong mục 8 của tài liệu).
- Khối lượng trong URDF vẫn là của AR4. Chỉ ảnh hưởng hiển thị/MoveIt, không ảnh hưởng
  bộ quan sát vì firmware dùng A2 P2 A3 P3 đo được.
