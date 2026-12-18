# Task 3 - Baseline fg_simple trên dữ liệu Advanced

_File này do `t3_make_report.m` sinh tự động; số liệu lấy từ `baseline_results.mat`._

## 3.1 Bảng tổng hợp (RMSE, mét)

| Kịch bản | Chỉ GPS (ngang) | Baseline ngang | Baseline dọc | Baseline 3D | Lúc mất GPS | Yaw RMSE [độ] | Thời gian chạy [s] |
|---|---|---|---|---|---|---|---|
| S1_figure8_ideal | 2.34 | 0.00 | 0.00 | 0.00 | - | 0.00 | 0.5 |
| S2_figure8_consumer | 5.37 | 28.91 | 82.11 | 87.05 | 33.64 | 15.90 | 1.2 |
| S3_figure8_tunnel | 5.73 | 42.89 | 90.90 | 100.51 | 73.73 | 18.18 | 1.2 |
| S4_figure8_outliers | 8.44 | 26.76 | 73.62 | 78.33 | - | 18.36 | 1.3 |

## 3.2 Điểm vỡ đo được

### S1_figure8_ideal

- Baseline ngang 0.00 m so với chỉ GPS 2.34 m (tỉ lệ 0.0 lần); sai số dọc 0.00 m; yaw 0.00 độ.
- Hình: `S1_figure8_ideal_baseline_failure.png`

### S2_figure8_consumer

- Baseline ngang 28.91 m so với chỉ GPS 5.37 m (tỉ lệ 5.4 lần); sai số dọc 82.11 m; yaw 15.90 độ.
- Mất GPS 15 s: RMSE ngang 33.64 m, lớn nhất 48.58 m, tốc độ tăng sai số ~1.81 m/s (so: trôi do bias acc ~0.5·b·T² ≈ 29.8 m).
- 4 nút dính outlier: sai số ngang TB 25.28 m so với 26.31 m ở nút bình thường (gấp 1.0 lần).
- Hình: `S2_figure8_consumer_baseline_failure.png`

### S3_figure8_tunnel

- Baseline ngang 42.89 m so với chỉ GPS 5.73 m (tỉ lệ 7.5 lần); sai số dọc 90.90 m; yaw 18.18 độ.
- Mất GPS 30 s: RMSE ngang 73.73 m, lớn nhất 95.75 m, tốc độ tăng sai số ~0.89 m/s (so: trôi do bias acc ~0.5·b·T² ≈ 119.1 m).
- 4 nút dính outlier: sai số ngang TB 27.58 m so với 22.62 m ở nút bình thường (gấp 1.2 lần).
- Hình: `S3_figure8_tunnel_baseline_failure.png`

### S4_figure8_outliers

- Baseline ngang 26.76 m so với chỉ GPS 8.44 m (tỉ lệ 3.2 lần); sai số dọc 73.62 m; yaw 18.36 độ.
- 12 nút dính outlier: sai số ngang TB 27.75 m so với 24.46 m ở nút bình thường (gấp 1.1 lần).
- Hình: `S4_figure8_outliers_baseline_failure.png`

## 3.3 Danh sách vấn đề cần Advanced giải quyết (điền/chỉnh tay sau khi xem hình)

| # | Điểm vỡ (kèm số) | Nguyên nhân gợi ý | Giải pháp (Task 4) |
|---|---|---|---|
| 1 | Sai số lớn kể cả lúc CÓ GPS: RMSE Baseline >> chỉ GPS, yaw trôi dần (xem hình roll/pitch/yaw) | Baseline bỏ bias IMU: bias gyro làm yaw trôi tuyến tính, bias acc làm vị trí/độ cao trôi bậc 2 | Ước lượng bias động (random walk) + IMU Preintegration |
| 2 | Mất GPS: sai số ngang tăng ~m/s (mục 3.2) | Không có GPS để kìm bias -> tích phân IMU trôi | Bias động + Preintegration, mô hình IMU đầy đủ |
| 3 | Outlier: so sánh sai số nút outlier với nút thường (mục 3.2). Nếu tỉ lệ ~1 thì ghi rõ: outlier bị sai số bias lấn át, chưa là điểm vỡ chính | GPS factor bình phương tối thiểu, mọi mẫu trọng số như nhau | Robust kernel (Huber/Cauchy) + gating Mahalanobis |
| 4 | Sai số dọc (độ cao) và tư thế lớn, kịch bản đổi độ cao | Không bù lever-arm, nhiễu GPS tương quan thời gian, bias | Bù lever-arm, mô hình nhiễu tương quan, SO(3) |
| 5 | (bổ sung theo kết quả thật) | | |
