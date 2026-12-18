# Bản đặc tả ngắn gọn phiên bản Baseline (Chốt ngày 13.12.2026)

Áp dụng cho chủ đề **5. Factor-Graph INS/GPS Fusion** (Team-5A, ngôn ngữ MATLAB thuần, không cần toolbox).

---

## 1. Phạm vi Data Generator (Bản Baseline)
- **Mục tiêu:** Sinh dữ liệu mô phỏng UAV/xe tự hành trong không gian chuẩn để kiểm thử bộ giải Factor Graph ở hai mức:
  - **Baseline 2D chuẩn môn học (`src/`, v0.1.0):** Chuyển động phẳng 2D trong hệ ENU (`x` Đông, `y` Bắc), IMU 100 Hz (gia tốc kế 2 trục + con quay yaw), GPS 1 Hz. Đồng hồ đồng bộ, không lever arm, bias IMU hằng số, nhiễu GPS Gauss thuần (không outlier), có cửa sổ mất GPS (`gps_outages`).
  - **Baseline 3D mở rộng (`ins_gps_3d/`):** Quỹ đạo 3D hình số 8 dài 120 s, IMU 100 Hz, GPS 1 Hz kèm nhiễu trắng, độ lệch bias IMU (theo `ideal` / `consumer`), outlier và vùng mất sóng GPS.

## 2. Phạm vi Algorithm (Bản Baseline)
- **Bản 2D (`src/`, `run_algorithm.m`):** Factor Graph dạng batch tối ưu phi tuyến Gauss–Newton / Levenberg–Marquardt trên `[px, py, yaw, vx, vy, b_ax, b_ay, b_g]`, chỉ đọc `imu`, `gps`, `meta` (không đọc `gt`).
- **Bản 3D Baseline (`ins_gps_3d/fg_simple.m`):** Batch Factor Graph mỗi nút 1 giây gồm **9 ẩn/nút** `[hướng R (3), vị trí p (3), vận tốc v (3)]`, với 3 loại factor:
  1. **Prior:** Gắn chặt vào trạng thái đầu (biết trước hướng và đứng yên tại gốc).
  2. **IMU Preintegration:** Gộp 100 mẫu IMU nối nút $k$ và $k+1$.
  3. **GPS:** Kéo vị trí nút $k$ về điểm đo GPS theo giả định nhiễu Gauss đơn giản.
- **Giới hạn có chủ đích của Baseline:** Bỏ qua ước lượng bias động của IMU, bỏ qua vận tốc GPS, không bù lever arm, không dùng hàm phạt chống outlier (Cauchy/Huber) và không tách nhiễu GPS tương quan theo thời gian.

## 3. Interface dữ liệu đầu ra của Data Generator

| Phiên bản | Định dạng file | Cấu trúc & Trường bắt buộc | Quy ước |
|---|---|---|---|
| **Baseline 2D (`.mat`)** | Một file `.mat` chứa `imu`, `gps`, `meta`, `(gt)` | `imu`: `t`, `acc (N×2)`, `gyro (N×1)`<br>`gps`: `t`, `pos (M×2)`, `valid (M×1)`<br>`meta`: `interface_version='0.1.0'`, `imu_fs`, `gps_fs`, `sigma_*`, `gps_outages`, `init_state` | ENU (m), Body (tiến–trái), `rad`, `s` |
| **3D chuẩn (`ins_gps_3d/`)** | Thư mục kịch bản gồm 6 file | `imu.csv` (`t, acc_x..z, gyro_x..z`), `gps.csv` (`t, lat, lon, alt, E, N, U, vE, vN, vU`), `config.json`, `ground_truth.csv`, `gps_truth.csv`, `dataset.mat` | ENU `[E, N, U]`, `LLA` gốc `lla0`, `100 Hz` IMU / `1 Hz` GPS |

*Quy ước đánh giá:* Thuật toán **tuyệt đối không** được đọc `gt` / `ground_truth.csv` / `gps_truth.csv`.

## 4. Cách đánh giá, thông số đo lường & hình vẽ chuẩn
- **Quy trình chấm điểm (`evaluate_estimate.m` / `evaluate_est.m`):** Nội suy tuyến tính đáp án `ground_truth` về đúng vector thời gian của kết quả ước lượng `est.t`, sau đó so sánh toàn hành trình và riêng trong các khoảng `outage` (thấp hơn là tốt).
- **Bảng chỉ số đo lường:**
  - **Chính (bắt buộc):** `rmse_pos` / `rmseH` (RMSE vị trí ngang, m) và `rmse3D` (3D).
  - **Trong & cuối Outage:** `rmse_pos_outage` (`rmseOutH`, m), `max_err_outage` / `maxH` (sai số đỉnh, m), `final_err` (m).
  - **Phụ trợ:** `rmseVel` (m/s), `rmseAtt` (`roll, pitch, yaw` độ / `rmse_yaw_deg`), `bias_err`, tỷ lệ mẫu nằm trong biên bất định và thời gian chạy (< 120 s).
- **Hình vẽ tiêu chuẩn (`plot_dataset.m`, `plot_fusion.m`, `run_group.m`):**
  1. **Quỹ đạo 2D/3D (Map):** `Ground Truth` vs `GPS` vs `IMU Dead Reckoning` vs `Baseline` vs `Factor Graph` (tô vùng mất sóng GPS).
  2. **Sai số theo thời gian (`Error plot`):** Đường sai số vị trí kèm vùng tô đỏ khoảng mất GPS và đường biên bất định $3\sigma$.
  3. **Hội tụ Bias & Ablation:** Diễn biến ước lượng bias (`bg, ba` so với chân trị) và biểu đồ cột so sánh RMSE khi bật từng cải tiến trên các kịch bản.
