# Tài liệu Data Generator — Phiên bản nâng cấp 3D (Team-5A)

> Ngày hoàn thiện: 18.12.2026 · Mã nguồn: `ins_gps_3d/` · Dữ liệu chuẩn: `data/advanced/S1..S4/`

---

## 1. Mục tiêu nâng cấp so với Baseline
Phiên bản Data Generator 3D nâng cấp được thiết kế để tái hiện sát các lỗi cảm biến ngoài thực tế nhằm "thử lửa" thuật toán hợp nhất đa cảm biến, đảm bảo một bộ lọc đơn giản (như Kalman cơ bản hoặc Factor Graph bỏ qua bias/robust) sẽ lộ rõ điểm yếu:
1. **Chuyển động 6-DoF đầy đủ trong hệ ENU:** Tích hợp động học nghiêng thân xe khi vào cua (`roll`), leo/xuống dốc (`pitch`), đổi hướng (`yaw`) và đứng yên `5 s` đầu–cuối để kiểm tra khả năng tự khởi tạo không dùng đáp án.
2. **Mô hình sai số IMU đầy đủ 6 thành phần:** Không chỉ dừng ở nhiễu trắng + bias hằng như Baseline mà bổ sung đầy đủ sai số theo thời gian thực và sai số cơ khí.
3. **Thử thách GPS khắc nghiệt cho các nhóm khác:** Phối hợp cùng lúc nhiễu trắng dị hướng (dọc gấp đôi ngang), nhiễu tương quan chậm (Gauss–Markov bậc 1), độ lệch vị trí gắn ăng-ten (**lever arm**), mất sóng dài (**tunnel outage 15–30 s**) và **outlier mật độ cao (~10%, nhảy 15–40 m)**.

---

## 2. Mô hình cảm biến & Tham số dựa trên Datasheet thật

### 2.1. Sai số IMU 100 Hz (`imu_params.m` & `imu_generate.m`)
Gia tốc kế đo lực riêng $\tilde{\mathbf{f}}_b = R_{wb}^T(\mathbf{a}_w - \mathbf{g}) + \mathbf{b}_a(t) + \dots$ và con quay đo $\tilde{\boldsymbol{\omega}}_b$ chịu tác động của 6 thành phần sai số:

| Thành phần sai số | Cấp `consumer` (MPU-6050) | Cấp `tactical` (ADIS16490) | Nguồn / Ý nghĩa vật lý |
|---|---|---|---|
| **Nhiễu trắng (`noiseDensity`)** | Acc `400 µg/√Hz`, Gyro `0.005 °/s/√Hz` | Acc `30 µg/√Hz`, Gyro `0.0015 °/s/√Hz` | Đúng theo datasheet phần cứng MEMS |
| **Lệch lúc bật máy (`turn-on bias`)** | Acc `[15, -10, 20] mg`, Gyro `[0.3, -0.2, 0.25] °/s` | Acc `[1, -0.8, 1.2] mg`, Gyro `[5, -4, 6] °/h` | Thủ phạm chính gây trôi vị trí $\approx \frac{1}{2}bt^2$ |
| **Trôi ngẫu nhiên (`randomWalk`)** | Acc `20 µg·√Hz`, Gyro `0.0005 °/s·√Hz` | Acc `1 µg·√Hz`, Gyro `1e-5 °/s·√Hz` | Biến đổi chậm không bị chặn theo $\sqrt{t}$ |
| **Bất ổn định bias (`biasInstability`)** | Acc `0.1 mg`, Gyro `0.003 °/s` ($\tau = 100\text{ s}$) | Acc `0.01 mg`, Gyro `0.5 °/h` ($\tau = 300\text{ s}$) | Mô hình Gauss–Markov bậc 1 có giới hạn |
| **Sai hệ số tỉ lệ (`scaleFactor`)** | `0.5%` | `100 ppm` (`1e-4`) | Sai tỉ lệ biên độ đo |
| **Lệch trục lắp đặt (`misalign`)** | `0.5°` | `0.02°` | Trục chip không vuông góc hoàn hảo → rò trọng lực sang trục ngang |

### 2.2. Sai số GPS 1 Hz (`gps_generate.m`)
- **Nhiễu trắng đo vị trí:** Ngang $\sigma_H = 1.5\text{ m}$, đứng $\sigma_V = 3.0\text{ m}$.
- **Nhiễu tương quan chậm (Gauss–Markov AR-1):** Ngang $\sigma_{c,H} = 1.0\text{ m}$, đứng $\sigma_{c,V} = 2.0\text{ m}$, hằng số thời gian $\tau = 30\text{ s}$ (mô phỏng trôi tầng điện ly / đa đường chậm).
- **Lever Arm:** Ăng-ten GPS gắn lệch tâm IMU $\mathbf{l}_b = [0.3, 0.0, 0.5]^T\text{ m}$ trong hệ body, đòi hỏi thuật toán phải biết xoay $R_{wb}(t)\mathbf{l}_b$.
- **Nhiễu vận tốc GPS:** $\sigma_v = 0.1\text{ m/s}$ (dữ liệu thật `gps.csv` cung cấp cả vị trí LLA và vận tốc ENU).
- **Outliers:** Nhảy biên độ ngẫu nhiên trong $[15, 40]\text{ m}$ trên hệ ENU.

---

### 3.1. Bộ 4 kịch bản chuẩn (`data/advanced/`, seed `2026`, dài `120 s`)

| Kịch bản | IMU | Số mẫu IMU / GPS | Mất sóng GPS (Outage) | Outliers | Mục đích thử thách |
|---|---|---|---|---|---|
| **`S1_figure8_ideal`** | `ideal` | 12,001 / 121 | Không (0 s) | 0 | Sanity check tích phân vòng kín & chuyển đổi hệ tọa độ |
| **`S2_figure8_consumer`** | `consumer` | 12,001 / 105 | `40–55 s` (15 s) | 4 mẫu (`17.3–31.1 m`) | Kịch bản chuẩn có đầy đủ nhiễu + mất sóng + outlier |
| **`S3_figure8_tunnel`** | `consumer` | 12,001 / 90 | `40–70 s` (30 s) | 4 mẫu (`17.3–31.1 m`) | Thử thách chui hầm 30 s — kiểm tra khả năng giữ quỹ đạo nhờ bias |
| **`S4_figure8_outliers`** | `consumer` | 12,001 / 121 | Không (0 s) | 12 mẫu (`16.6–40.3 m`) | Mật độ outlier ~10% — đánh gục thuật toán không có Robust Kernel |

Ngoài 4 kịch bản chính, hàm `generate_scenario_suite.m` còn mở rộng bộ Monte Carlo với 10 bộ seed (`201–210`) cho mỗi kịch bản `S2, S3, S4` (tổng 30 lượt thử).

### 3.2. Bộ Challenge nâng cao của Team-5A (`C1_hill_tunnel_sync`, tham khảo hướng thử thách Nhóm 5B)
Tiếp thu các điểm thử thách thực tế từ bộ dữ liệu của Nhóm 5B (động học thay đổi độ cao 3D mạnh, GPS 2 Hz kèm trễ đồng bộ thời gian, và nhiều khoảng mất sóng), Team-5A bổ sung trường `cfg.gps.timeOffset` vào bộ sinh (`default_config.m`, `gps_generate.m`) và tạo thêm kịch bản Challenge tổng hợp **`data/challenge/C1_hill_tunnel_sync/`** (`seed = 202605`, dài `120 s`):
- **Quỹ đạo 3D dốc đồi:** Hình số 8 kết hợp biên độ độ cao `hillHeight = 20 m` (pitch/roll thay đổi liên tục).
- **Lệch đồng bộ thời gian & tần số GPS:** GPS phát ở **`2 Hz`** và trễ đồng hồ **`timeOffset = 0.03 s`** (các thuật toán khớp thời gian cứng hoặc bỏ qua trễ sẽ rơi toàn bộ mẫu GPS).
- **Mất sóng kép + Outlier dày:** 2 khoảng mất GPS liên tiếp (`30–50 s` và `75–95 s`, tổng `40 s`), mật độ outlier **`8%`** (`15–40 m`), lever arm 3 trục `[0.35, -0.12, 0.50] m`, kết hợp IMU `consumer` 6 thành phần sai số và nhiễu GPS tương quan AR-1.
- **Kết quả kiểm định thực tế trên MATLAB Online (`[0a]–[5c]` đều ĐẠT):** `159` mẫu GPS, `9` outliers (max `36.61 m`), mất sóng đúng `40 s` (`0` mẫu lọt), vòng kín IMU lý tưởng 120 s trên địa hình dốc đồi lệch tối đa **`0.001418 m`**, mức nhiễu Acc `0.959×`, Gyro `1.012×`, GPS ngang `0.931×`.

---

## 4. Kiểm định chất lượng dữ liệu tự động (`check_dataset.m`)
Hàm kiểm định kiểm tra tự động **10 tiêu chí `[0a]–[5c]`** trước khi đóng gói dữ liệu:
- `[0a]` Không có `NaN` / `Inf` trên toàn bộ bảng dữ liệu.
- `[0b]` Đúng kích thước ma trận `N×3` / `M×3` và nhịp lấy mẫu IMU đồng đều (`100 Hz`, sai lệch chu kỳ $< 10^{-14}\text{ s}$).
- `[1]` Chuyển đổi khứ hồi `ENU → LLA → ENU` lệch tối đa $\approx 2.8\text{–}3.3 \times 10^{-9}\text{ m}$.
- `[2]` Gia tốc kế lý tưởng lúc đứng yên đúng `[0, 0, 9.81] m/s²` (lệch $2.49 \times 10^{-14}$).
- `[3]` Vòng kín tích phân IMU lý tưởng 120 s trên quỹ đạo động lệch tối đa **`0.001432 m`**.
- `[4a–4b]` Độ lệch chuẩn nhiễu trắng Acc/Gyro thực đo khớp lý thuyết (`0.997×` / `1.002×`).
- `[5, 5b, 5c]` Mức nhiễu GPS ngang (`0.93–0.94×` lý thuyết), **0 mẫu GPS lọt vào vùng mất sóng**, và biên độ toàn bộ outliers nằm đúng trong dải `[15, 40] m` (`31.1 m` ở S2/S3 và `40.28 m` ở S4).

---

## 5. Hướng dẫn sử dụng & Cấu trúc lưu trữ
```matlab
cd ins_gps_3d
generate_group_data          % Sinh S1..S4 (seed 2026) và chạy check_dataset tự động
generate_challenge_data      % Sinh C1_hill_tunnel_sync vào data/challenge/ và benchmark
```
Mỗi thư mục `data/advanced/S*/` gồm:
- **Đầu vào cho thuật toán:** `imu.csv`, `gps.csv`, `config.json`.
- **Chân trị dùng riêng cho chấm điểm:** `ground_truth.csv`, `gps_truth.csv` (tách biệt rõ, thuật toán không được đọc).
- **Bảo mật & Phạm vi công khai:** Toàn bộ cấu hình và bộ sinh không chứa thông tin cá nhân hoặc dữ liệu nhạy cảm.
