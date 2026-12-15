# Advanced 3D Dataset (`data/advanced/`) — Task 2 Documentation

Bộ dữ liệu 3D chuẩn của **Team-5A** cho bài toán Factor-Graph INS/GPS Fusion (`ins_gps_3d/`), sinh bằng [generate_group_data.m](../../ins_gps_3d/generate_group_data.m) với seed riêng **2026** (chọn cố định trước khi xem kết quả).

- **Quỹ đạo chung:** Hình số 8 (`figure8`), kích thước `100 m` (tổng bề rộng 200 m), thời lượng `120 s` (đứng yên `5 s` đầu và `5 s` cuối để phục vụ khởi tạo hướng/bias), chu kỳ 1 vòng `60 s`.
- **Tần số & hệ quy chiếu:** IMU `100 Hz`, GPS `1 Hz`, hệ tọa độ ENU cục bộ (gốc `lla0 = [21.0049, 105.8433, 20]`), hệ thân xe FLU (`x` trước, `y` trái, `z` lên).

---

## 1. Mô hình sai số IMU & Nguồn tham chiếu Datasheet (Task 2.1)

Cài đặt tại [imu_params.m](../../ins_gps_3d/imu_params.m) và [imu_generate.m](../../ins_gps_3d/imu_generate.m). Ngoài **nhiễu trắng** và **bias cố định lúc bật máy**, mô hình bổ sung đủ 4 hiệu ứng thực tế mà Baseline bỏ qua:

1. **`randomWalk`:** Bias trôi tích lũy theo thời gian (bước ngẫu nhiên không bị chặn).
2. **`biasInstability`:** Bias dao động chậm có xu hướng kéo về mức nền (Gauss-Markov bậc 1, `tau = 100 s` cho consumer, `300 s` cho tactical).
3. **`scaleFactor`:** Sai số nhân tỉ lệ theo biên độ tín hiệu đầu vào.
4. **`misalign`:** Sai số lệch trục / lắp đặt không vuông góc hoàn hảo giữa 3 trục.

| Cấp IMU | Nguồn datasheet tham chiếu | Gia tốc kế (`acc`) | Con quay (`gyro`) |
|---|---|---|---|
| `ideal` | Không sai số (sanity check) | Toàn bộ bằng 0 | Toàn bộ bằng 0 |
| `consumer` | **InvenSense MPU-6050** (TDK InvenSense PS-MPU-6000A) | Turn-on bias `[15, -10, 20] mg`; noise density `400 µg/√Hz` (datasheet); VRW `20 µg·√Hz`; BI `0.1 mg` (`τ=100 s`); SF `0.5%`; misalign `0.5°` | Turn-on bias `[0.3, -0.2, 0.25] °/s`; noise density `0.005 °/s/√Hz` (datasheet); ARW `0.0005 °/s·√Hz`; BI `0.003 °/s` (`τ=100 s`); SF `0.5%`; misalign `0.5°` |
| `tactical` | **Analog Devices ADIS16490 / STIM300** (cấp công nghiệp/tactical) | Bias `~1 mg`; noise `30 µg/√Hz`; VRW `1 µg·√Hz`; BI `0.01 mg` (`τ=300 s`); SF `100 ppm`; misalign `0.02°` | Bias `~5 °/h`; noise `0.0015 °/s/√Hz`; ARW `1e-5 °/s·√Hz`; BI `0.5 °/h` (`τ=300 s`); SF `100 ppm`; misalign `0.02°` |

---

## 2. Mô hình sai số GPS (Task 2.2)

Cài đặt tại [gps_generate.m](../../ins_gps_3d/gps_generate.m) và [default_config.m](../../ins_gps_3d/default_config.m):

- **Nhiễu trắng đo vị trí:** `sigmaH = 1.5 m` (ngang), `sigmaV = 3.0 m` (đứng — gấp đôi phương ngang do hình học vệ tinh chỉ nằm phía trên đầu, VDOP > HDOP).
- **Nhiễu tương quan theo thời gian (Gauss-Markov bậc 1):** `corrSigmaH = 1.0 m`, `corrSigmaV = 2.0 m`, `corrTau = 30 s` — phản ánh sai số tầng điện ly và đa đường thay đổi chậm trong thực tế, tránh việc bộ lọc tưởng trung bình nhiều mẫu GPS sẽ triệt tiêu hết sai số.
- **Lệch vị trí ăng-ten (`leverArm`):** `[0.3, 0.0, 0.5] m` trong hệ thân xe (ăng-ten gắn lệch trước 0.3 m, cao hơn tâm IMU 0.5 m).
- **Vận tốc GPS (Doppler):** `sigmaVel = 0.1 m/s`. *(Hạn chế đã biết: generator hiện xuất vận tốc tại tâm IMU, chưa cộng thành phần xoay `ω × l` tại ăng-ten).*
- **Outlier & Outage:** Điểm nhảy bậy lệch ngang ngẫu nhiên `15–40 m` (mô phỏng multipath đô thị); mất sóng loại bỏ hoàn toàn mẫu GPS trong cửa sổ `[t_start, t_end]`.

---

## 3. Bốn kịch bản chuẩn `S1–S4` & Kết quả kiểm định (Task 2.3 & 2.4)

Kiểm định tự động bằng [check_dataset.m](../../ins_gps_3d/check_dataset.m) (đổi hệ ENU↔LLA vòng kín, trọng lực lúc đứng yên, tích phân vòng kín IMU lý tưởng, kiểm tra `NaN`/`Inf`, kích thước, tỷ lệ nhiễu IMU/GPS, vùng outage và biên độ outlier).

Kết quả kiểm tra trực tiếp trên các file CSV đang lưu tại `data/advanced/` (seed `2026`):

| Thư mục kịch bản | Cấp IMU | Số mẫu IMU / GPS | `NaN`/`Inf` | Outlier (cấu hình → thực tế) | Biên độ lệch outlier (ngang) | Mất GPS (cấu hình → khoảng trống thực tế) | Mục đích kiểm thử |
|---|---|---|---|---|---|---|---|
| `S1_figure8_ideal` | `ideal` | 12,001 / 121 | 0 | 0% → **0** (0.0%) | — | Không | Sanity check pipeline & solver |
| `S2_figure8_consumer` | `consumer` | 12,001 / 105 | 0 | 3% → **4** (3.8%) | 17.3 – 31.1 m | 40–55 s → trống 39–56 s (17 s) | **Kịch bản chính** (MEMS + outage + outlier) |
| `S3_figure8_tunnel` | `consumer` | 12,001 / 90 | 0 | 3% → **4** (4.4%) | 17.3 – 31.1 m | 40–70 s → trống 39–71 s (32 s) | Chịu mất sóng GPS kéo dài 30 s (chui hầm) |
| `S4_figure8_outliers` | `consumer` | 12,001 / 121 | 0 | 10% → **12** (9.9%) | 16.6 – 40.3 m | Không | Chống outlier dày đặc (robust kernel) |

### Cấu trúc file trong mỗi thư mục kịch bản

- **Đầu vào thuật toán:** `imu.csv`, `gps.csv`, `config.json` (thuật toán **chỉ** được phép đọc 3 file này).
- **Chấm điểm & lưu trữ:** `ground_truth.csv` (100 Hz), `gps_truth.csv` (GPS epochs + cờ `is_outlier`), `dataset.mat`, `est.csv` (kết quả chạy `fg_fusion`).

> **Lưu ý tái lập:** Dữ liệu trong `data/advanced/` dùng định dạng CSV/JSON 3D của `ins_gps_3d/` (không phải `.mat` 2D của `docs/interface.md`). Bộ file hiện tại được sinh bằng trình chạy Python cho mã `.m` và đã được kiểm chứng trên MATLAB ngày 2026-12-07; nếu chạy lại `generate_group_data` trong MATLAB, chuỗi nhiễu ngẫu nhiên sẽ khác dù cùng seed `2026`.
