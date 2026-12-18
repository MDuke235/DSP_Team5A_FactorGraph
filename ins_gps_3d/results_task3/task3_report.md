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

### Nhận xét và nguyên nhân (S1–S4)
- S1 (lý tưởng, không nhiễu): Baseline 0.00 m, chứng tỏ code và dữ liệu đúng; mọi sai số ở S2–S4 đến từ nhiễu, bias và mô hình IMU, không phải lỗi cài đặt.
- Lúc có GPS vẫn sai lớn (S2–S4): RMSE ngang 26.8–42.9 m, gấp 3.2–7.5 lần chỉ GPS. Baseline không ước lượng bias IMU nên bias làm trôi liên tục dù GPS vẫn ghi vào đồ thị. Yaw lệch 16–18° nhất quán với bias gyro không được bù.
- Mất GPS (S2: 15 s, S3: 30 s): sai số lớn nhất 48.6 m và 95.8 m. Độ lớn gần với ước lượng trôi do bias acc 0.5·b·T² (29.8 m và 119.1 m), nên nguyên nhân chính là tích phân IMU không có GPS kìm bias. Tốc độ tăng sai số trung bình ~1.81 m/s (S2) và ~0.89 m/s (S3), lấy trên khoảng mất GPS có độ dài khác nhau, nên chỉ so sánh sơ bộ.
- Outlier (S4: 12 nút, 10%): sai số nút outlier 27.75 m so với 24.46 m nút thường (gấp 1.1 lần). Outlier chưa phải điểm vỡ chính vì sai số bias đã lấn át. Tuy vậy GPS factor bình phương tối thiểu vẫn coi mọi mẫu như nhau, nên khi bias được bù thì outlier sẽ lộ ra.
- Sai số dọc 73.6–90.9 m (gấp ~3 lần sai số ngang) trên quỹ đạo phẳng nghĩa là trôi thuần túy. Nhiều khả năng do bias acc trục z cộng thêm nhiễu GPS dọc lớn; cần kiểm tra thêm bằng hình để chắc chắn.
- Giới hạn: S1–S4 không có kịch bản đổi độ cao (chỉ có ở C1, chưa chạy), nên chưa đánh giá được ảnh hưởng của đổi độ cao 3D lên sai số dọc và tư thế.

## 3.3 Danh sách vấn đề cần Advanced giải quyết 

| # | Điểm vỡ (kèm số) | Nguyên nhân | Giải pháp (Task 4) |
|---|---|---|---|
| 1 | Sai số lớn dù có GPS: RMSE ngang 26.8–42.9 m so với GPS 5.4–8.4 m; yaw lệch 15.9–18.4° | Bỏ bias IMU: bias gyro làm yaw trôi, bias acc làm vị trí trôi bậc 2 | Ước lượng bias động (random walk) + IMU Preintegration |
| 2 | Mất GPS: sai số tối đa 48.6 m (15 s) và 95.8 m (30 s), RMSE trong lúc mất 33.6 / 73.7 m | Không có GPS kìm bias, tích phân IMU trôi (khớp ước lượng 0.5·b·T²) | Bias động + Preintegration, mô hình IMU đầy đủ |
| 3 | Outlier: nút outlier sai 27.8 m so với 24.5 m nút thường (1.1 lần); Baseline kém GPS 3.2 lần ở S4 | GPS factor bình phương tối thiểu, mọi mẫu cùng trọng số; hiện bị bias lấn át nên chưa là điểm vỡ chính | Robust kernel (Huber/Cauchy) + gating Mahalanobis |
| 4 | Sai số dọc 73.6–90.9 m (gấp ~3 lần ngang) trên quỹ đạo phẳng | Bias acc trục z không được bù, nhiễu GPS dọc lớn, không bù lever-arm, nhiễu GPS tương quan | Bù lever-arm, mô hình nhiễu tương quan, bias 3 trục, SO(3) |
| 5 | Chưa đánh giá được đổi độ cao 3D: S1–S4 không có kịch bản này | Dữ liệu Advanced của nhóm chỉ có hình số 8 phẳng | Ghi nhận giới hạn; đề xuất bổ sung kịch bản độ cao (C1) khi cần |
