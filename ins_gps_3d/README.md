# INS/GPS Factor Graph - Data Generator + Baseline (MATLAB)

Sinh data mô phỏng IMU (3 gia tốc kế + 3 con quay) và GPS cho một xe chạy
quỹ đạo **hình số 8**, rồi chạy **factor graph baseline** (`fg_simple.m`).

Chỉ dùng MATLAB cơ bản, **không cần toolbox**.

## Chạy thế nào

1. Mở MATLAB, chuyển Current Folder vào thư mục này.
2. Chạy **`run_all.m`**: sinh 4 kịch bản, chạy baseline trên cả 4, in bảng so sánh.

Hoặc chạy từng bước:
- `generate_scenario_suite.m` → sinh 4 kịch bản vào `datasets/`
- `run_fg_simple_all.m` → chạy baseline trên cả 4 + bảng tổng hợp
- Chỉ 1 kịch bản: `main_generate_dataset.m` (sinh S2) rồi `fg_simple('datasets/S2_figure8_consumer')`

## Kịch bản

Chung cho cả 4: quỹ đạo **hình số 8** rộng 200 m (khoảng 1.75 vòng), 120 s
(đứng yên 5 s đầu và cuối), IMU 100 Hz, GPS 1 Hz nhiễu ~1.8 m ngang.

| Kịch bản | IMU | GPS outlier | Mất GPS | Vai trò |
|---|---|---|---|---|
| **S1_figure8_ideal** | Lý tưởng | 0% | Không | Kiểm tra code đúng |
| **S2_figure8_consumer** | Rẻ (có bias) | 3% | Giây 40–55 | **Kịch bản chính** |
| **S3_figure8_tunnel** | Rẻ | 3% | Giây 40–70 (30 s) | Thử chịu mất sóng |
| **S4_figure8_outliers** | Rẻ | 10% | Không | Thử chống outlier |

Muốn đổi thông số thì sửa trong `generate_scenario_suite.m` (hoặc `default_config.m`).

## Các file

| Phần | File | Nhiệm vụ |
|---|---|---|
| Chạy | `run_all.m` | Chạy tất cả: sinh 4 kịch bản + baseline + bảng so sánh |
| Chạy | `generate_scenario_suite.m` | Sinh 4 kịch bản |
| Chạy | `run_fg_simple_all.m` | Chạy baseline trên 4 kịch bản, in bảng tổng hợp |
| Chạy | `main_generate_dataset.m` | Sinh 1 kịch bản (S2) |
| Chung | `default_config.m` | Thông số mặc định |
| 1. Quỹ đạo | `traj_generate.m` | Quỹ đạo thật: vị trí, vận tốc, gia tốc, hướng, tốc độ xoay |
| 2. IMU | `imu_params.m`, `imu_generate.m` | Thông số sai số + sinh số đo IMU |
| 2. IMU | `ins_integrate.m` | Tích phân chỉ dùng IMU (để so sánh, minh họa trôi) |
| 2. IMU | `compare_with_imuSensor.m` | (Tùy chọn, cần toolbox) đối chiếu với `imuSensor` của MATLAB |
| 3. GPS | `gps_generate.m` | Sinh số đo GPS |
| 4. Tọa độ | `Frames.m` | Đổi hệ tọa độ, biểu diễn hướng |
| 4. Kiểm tra | `check_dataset.m`, `save_dataset.m`, `plot_dataset.m` | Kiểm tra data, xuất file, vẽ hình |
| **Baseline** | **`fg_simple.m`** | **Factor graph baseline** |

## Data xuất ra (mỗi kịch bản một thư mục `datasets/<tên kịch bản>/`)

| File | Nội dung | Ai dùng |
|---|---|---|
| `imu.csv` | t, acc_x..z [m/s²], gyro_x..z [rad/s] | Đầu vào thuật toán |
| `gps.csv` | t, lat, lon, alt, E, N, U [m], vE, vN, vU [m/s] | Đầu vào thuật toán |
| `ground_truth.csv` | vị trí, vận tốc, roll/pitch/yaw, quaternion, bias thật | Chấm điểm |
| `gps_truth.csv` | vị trí ăng-ten thật, cờ outlier | Chấm điểm |
| `config.json`, `dataset.mat` | thông số đã dùng, toàn bộ dữ liệu | Lưu lại |
| `fig1..4_*.png` | hình data | Báo cáo |

## Factor graph baseline (`fg_simple.m`)

- **Nút:** mỗi giây 1 nút (121 nút). Mỗi nút: hướng R, vị trí p, vận tốc v (9 ẩn)
- **Factor:** 1 prior (trạng thái đầu) + 120 IMU (preintegration) + GPS vị trí (mỗi giây có sóng)
- **Tổng phạt:** J = ‖prior‖² + Σ‖IMU‖² + Σ‖GPS‖² (mỗi số hạng chia cho độ tin cậy σ)
- **Giải:** Levenberg-Marquardt, dựng graph dần từng 10 nút rồi giải toàn bộ
- **Giả định:** không ước lượng bias IMU, biết trạng thái đầu, nhiễu GPS coi như trắng,
  không chống outlier, không bù lever arm, không dùng vận tốc GPS

**Output** (trong thư mục của từng kịch bản):
`fg_simple_map.png`, `fg_simple_error.png`, `fg_simple_attitude.png`, `fg_simple_estimate.csv`.
Bảng RMSE từng kịch bản và **bảng tổng hợp 4 kịch bản** in ở Command Window.

## Luật chung

| Mục | Quy ước |
|---|---|
| Hệ tọa độ | ENU (Đông, Bắc, Lên), gốc = điểm xuất phát |
| Hệ thân xe | x trước, y trái, z lên |
| Đơn vị | m, m/s, m/s², rad, rad/s |
| Trọng lực | g = [0 0 −9.81] → IMU đứng yên đo acc z = +9.81 |
