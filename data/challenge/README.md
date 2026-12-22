# Team-5A — Challenge Datasets (`data/challenge/`)

Manifest mô tả bộ dữ liệu Challenge của **Team-5A** (Project 5 — Factor-Graph INS/GPS Fusion) dùng để thử thách thuật toán của các nhóm khác và upload lên thư mục Google Drive chung `Projects/Project-5/Team-5A/`.

- **Mã nhóm:** `Team-5A` (xem [GROUP_INFO.md](../../GROUP_INFO.md))
- **Bộ sinh dữ liệu:** [ins_gps_3d/generate_challenge_data.m](../../ins_gps_3d/generate_challenge_data.m) (MATLAB cơ bản, không cần toolbox)
- **Tài liệu kỹ thuật chi tiết:** [docs/advanced-data-generator.md](../../docs/advanced-data-generator.md) · [docs/interface.md](../../docs/interface.md)

---

## 1. Danh sách kịch bản Challenge

### Kịch bản chính: `C1_hill_tunnel_sync`

| Tham số | Giá trị | Ý nghĩa / Thử thách đối với thuật toán |
|---|---|---|
| **Seed & thời lượng** | `seed = 202605`, `duration = 120 s` | Đứng yên `5 s` đầu và `5 s` cuối để phục vụ tự khởi tạo |
| **Quỹ đạo 3D** | `figure8`, rộng `200 m` (`size = 100 m`), chu kỳ `60 s`, **`hillHeight = 20 m`** | Leo/xuống dốc ±20 m liên tục → `roll`/`pitch`/`yaw` biến thiên mạnh, bộc lộ rõ sai số chiếu trọng lực nếu ước lượng tư thế kém |
| **Hệ quy chiếu** | ENU cục bộ (gốc `lla0 = [21.0049, 105.8433, 20]`), thân xe FLU (`x` trước, `y` trái, `z` lên) | Chuẩn chung 3D của Project 5 |
| **IMU (`100 Hz`, 12,001 mẫu)** | Cấp **`consumer`** (tham chiếu datasheet **MPU-6050**) | Gồm đủ 6 thành phần: white noise (`400 µg/√Hz`, `0.005 °/s/√Hz`), turn-on bias (`[15, -10, 20] mg`, `[0.3, -0.2, 0.25] °/s`), bias random walk, Gauss-Markov bias instability (`τ = 100 s`), scale factor `0.5%`, misalignment `0.5°` |
| **GPS (`2 Hz`, 159 mẫu hợp lệ)** | Trễ đồng bộ **`timeOffset = 0.03 s`**, nhiễu trắng dị hướng `σ_H = 1.5 m`, `σ_V = 3.0 m` | Thuật toán khớp thời gian cứng (không bù `timeOffset`) sẽ bỏ sót toàn bộ mẫu GPS hoặc sinh sai số pha vị trí |
| **Nhiễu tương quan GPS** | Gauss-Markov bậc 1 (`corrSigmaH = 1.0 m`, `corrSigmaV = 2.0 m`, `corrTau = 30 s`) | Mô phỏng trôi tầng điện ly / đa đường chậm; đánh bại giả định GPS nhiễu trắng độc lập |
| **Lever arm 3 trục** | **`[0.35, -0.12, 0.50] m`** trong hệ thân xe FLU | Ăng-ten lệch cả 3 trục so với tâm IMU, đòi hỏi xoay $R_{wb}(t)\mathbf{l}_b$ chính xác |
| **Mất sóng GPS kép (Outages)** | **`[30, 50] s`** và **`[75, 95] s`** (tổng `40 s`, 0 mẫu lọt vào vùng mất sóng) | Kiểm tra khả năng giữ quỹ đạo trong hầm kép nhờ ước lượng bias IMU |
| **Outliers (Multipath)** | Cấu hình `8%` → thực tế **`9` mẫu** nhảy ngang `15–40 m` (max `36.61 m`) | Đánh gục các bộ tối ưu bình phương tối tiểu không dùng Robust Kernel (Huber/Cauchy) |

> **Tuỳ chọn bổ sung khi đối chiếu từng yếu tố:** Ngoài `C1_hill_tunnel_sync`, Team-5A có sẵn 4 kịch bản 3D chuẩn (`S1_figure8_ideal`, `S2_figure8_consumer`, `S3_figure8_tunnel`, `S4_figure8_outliers`) trong [data/advanced/](../advanced/README.md) nếu cần tách riêng kiểm thử outage 30 s hoặc outlier 10%.

---

## 2. Cấu trúc file & Định dạng dữ liệu (Interface v1.0.0)

Mỗi thư mục kịch bản gồm:

| File | Nhóm | Cột / Trường dữ liệu | Đơn vị | Ghi chú |
|---|---|---|---|---|
| `imu.csv` | **Đầu vào thuật toán** | `t, acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z` | `s`, `m/s²`, `rad/s` | 100 Hz, lực riêng và vận tốc góc trong hệ thân xe FLU |
| `gps.csv` | **Đầu vào thuật toán** | `t, lat, lon, alt, E, N, U, vE, vN, vU` | `s`, `deg`, `m`, `m/s` | 2 Hz (có trễ `0.03 s`), cung cấp sẵn cả LLA và ENU để các nhóm dùng ENU trực tiếp đọc được ngay |
| `config.json` | **Đầu vào thuật toán** | Tham số mô phỏng (`fsIMU`, `imuGrade`, `gps.*`, `lla0`, `outages`, `leverArm`, `timeOffset`) | SI | Chỉ khai báo tham số cảm biến/cấu hình, không chứa đáp án |
| `ground_truth.csv` | **Chỉ dùng chấm điểm** | `t, pE, pN, pU, vE, vN, vU, roll_deg, pitch_deg, yaw_deg, qw, qx, qy, qz, bias_acc_*, bias_gyro_*` | `s`, `m`, `m/s`, `deg`, `m/s²`, `rad/s` | Thuật toán **không được phép** đọc file này |
| `gps_truth.csv` | **Chỉ dùng chấm điểm** | Vị trí ăng-ten thật và cờ `is_outlier` tại từng mốc GPS | SI | Dùng để kiểm định vùng outlier/outage |
| `dataset.mat` | Lưu trữ MATLAB | Gói struct đầy đủ để tái kiểm chứng nhanh trên MATLAB | SI | Tùy chọn |

> **Lưu ý khi upload lên Google Drive:** Không chứa mật khẩu, token hay thông tin cá nhân. Khi tổ chức test mù cho 2 nhóm còn lại, chỉ cần cung cấp `imu.csv`, `gps.csv`, `config.json` và file `README.md` này; giữ lại `ground_truth.csv` và `gps_truth.csv` để chấm điểm đối chiếu.

---

## 3. Lý do các kịch bản mang tính thực tế

1. **Tham số IMU trích trực tiếp từ datasheet phần cứng thật:** cấp `consumer` dựa trên **TDK InvenSense MPU-6050** (nhiễu trắng, turn-on bias, bias random walk, Gauss-Markov bias instability, scale factor và misalignment), phản ánh đúng cảm biến MEMS phổ thông trên UAV cỡ nhỏ.
2. **Mô hình GPS sát thực địa đô thị / đồi núi:** kết hợp đồng thời VDOP > HDOP (`σ_V = 2 × σ_H`), sai số tương quan chậm theo thời gian (`τ = 30 s`, tầng điện ly/đa đường), lệch vị trí ăng-ten 3 trục, trễ đồng bộ phần cứng `30 ms` (phổ biến giữa mô-đun UART GNSS và bus SPI IMU), hai đoạn chui hầm liên tiếp `20 s` và nhảy multipath `15–40 m`.
3. **Đạt toàn bộ 10 tiêu chí kiểm định tự động `[0a]–[5c]`** của `check_dataset.m` trên MATLAB Online: không `NaN`/`Inf`, tích phân vòng kín IMU lý tưởng trên quỹ đạo dốc đồi 120 s lệch tối đa **`0.001418 m`**, tỉ lệ nhiễu thực đo khớp lý thuyết (`Acc 0.959×`, `Gyro 1.012×`, `GPS ngang 0.931×`), `0` mẫu GPS lọt vào vùng mất sóng.

---

## 4. Kết quả tham chiếu & Cách tái lập

```matlab
cd ins_gps_3d
generate_challenge_data    % Sinh lại C1_hill_tunnel_sync, kiểm định & benchmark
```

| Phương pháp | Pos RMSE ngang | Pos RMSE 3D | Outage RMSE | Max ngang | Vận tốc & Hướng |
|---|---:|---:|---:|---:|---|
| **Baseline (`fg_simple.m`)** | `1613.525 m` | — | `1298.896 m` | `3561.361 m` | Vỡ quỹ đạo (bỏ qua bias, trễ đồng hồ, outlier) |
| **Team-5A (`fg_fusion.m`)** | **`1.401 m`** | **`1.410 m`** | **`1.567 m`** | **`1.911 m`** | Vel `0.060 m/s` · Att `[0.47°, 0.55°, 0.65°]` |
