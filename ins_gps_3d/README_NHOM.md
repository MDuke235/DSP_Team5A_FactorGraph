# Phần của nhóm: Factor graph INS/GPS cải tiến

Phát triển từ baseline chung `fg_simple.m`. Các file của baseline giữ nguyên, nhóm chỉ thêm file mới.
Dùng MATLAB cơ bản, không cần toolbox (R2016b trở lên).

## Chạy

1. Mở MATLAB tại thư mục `ins_gps_3d`, chạy `run_group.m` (dùng data có sẵn trong `../data/advanced/`; nếu thiếu thì tự sinh).
2. Muốn thử nhiều bộ nhiễu: `run_monte_carlo`.

Chạy thuật toán trên dữ liệu bất kỳ, kể cả của nhóm khác (cùng định dạng):

```matlab
o.outFile = 'est.csv';                                  % t,E,N,U ở 100 Hz
est = fg_fusion('imu.csv', 'gps.csv', 'config.json', o);
r   = evaluate_est('thu_muc_co_est_va_ground_truth');   % chấm điểm
```

`fg_fusion` chỉ đọc 3 file trên, không đọc ground truth.

| File mới | Nhiệm vụ |
|---|---|
| `generate_group_data.m` | Sinh bộ data riêng của nhóm (seed 2026), **ghi đè** `../data/advanced/` |
| `run_group.m` | So sánh baseline và từng cải tiến trên 4 kịch bản |
| `fg_fusion.m` | Thuật toán của nhóm |
| `fg_options.m` | Thông số, công tắc bật/tắt từng cải tiến |
| `evaluate_est.m` | Chấm điểm `est.csv` |
| `run_monte_carlo.m` | Thử trên nhiều seed |
| `plot_fusion.m` | Vẽ hình |

## Năm cải tiến

| Cải tiến | Baseline làm gì | Nhóm làm gì |
|---|---|---|
| 1. Bias IMU | Coi như không có | Thêm 6 ẩn mỗi nút, nối các nút bằng factor "bias đổi chậm" |
| 2. Vận tốc GPS | Không dùng | Thêm factor v_k = vGPS_k (σ = 0.1 m/s) |
| 3. Lever arm | Coi ăng-ten trùng IMU | Vị trí ăng-ten = p + R·l |
| 4. Outlier | Phạt bình phương | Hàm Cauchy: điểm lệch xa tự giảm trọng số |
| 5. Nhiễu GPS tương quan | Coi là nhiễu trắng | Thêm 3 ẩn c_k theo mô hình Gauss-Markov (τ = 30 s) |

Ngoài ra: đạo hàm giải tích thay cho sai phân số; tự khởi tạo hướng (roll, pitch từ trọng lực,
yaw từ vận tốc GPS) thay vì lấy từ ground truth; xuất 100 Hz; tính cả độ bất định vị trí.

## Data của nhóm (`../data/advanced/`)

4 kịch bản S1–S4 cùng mô hình với baseline chung, seed riêng **2026** (chọn trước khi xem kết quả).
Cả 4 đều đạt các kiểm tra của `check_dataset.m`.

| Kịch bản | Số mẫu GPS | Outlier | Mất GPS |
|---|---|---|---|
| S1_figure8_ideal | 121 | 0 | Không |
| S2_figure8_consumer | 105 | 4 | Giây 40–55 |
| S3_figure8_tunnel | 90 | 4 | Giây 40–70 |
| S4_figure8_outliers | 121 | 12 | Không |

> `run_group` đã chạy trên MATLAB ngày 2026-12-07 với data có sẵn, mọi số trong bảng S1–S4 dưới đây đều trùng.
> Bảng 10 seed là kết quả `run_monte_carlo` trên MATLAB. Data và hình được tạo bằng một trình chạy mã `.m`
> viết bằng Python. Nếu sinh lại data bằng
> `generate_group_data` trên MATLAB thì chuỗi nhiễu (và số) sẽ khác, dù cùng seed.

## Kết quả: RMSE vị trí ngang (m)

| Phương pháp | S1 | S2 | S3 | S4 | S2 lúc mất GPS | S3 lúc mất GPS |
|---|---|---|---|---|---|---|
| Baseline | 0.00 (*) | 28.91 | 42.89 | 26.76 | 33.64 | 73.73 |
| + Bias | 0.71 | 1.59 | 2.37 | 2.15 | 1.73 | 3.76 |
| + Vận tốc GPS | 0.39 | 0.53 | 0.62 | 0.88 | 0.42 | 0.79 |
| + Lever arm | 0.42 | 0.52 | 0.60 | 0.91 | 0.44 | 0.75 |
| + Cauchy | 0.43 | 0.54 | 0.62 | 0.56 | 0.49 | 0.76 |
| + Nhiễu tương quan | 0.43 | 0.57 | 0.63 | 0.53 | 0.55 | 0.72 |
| **Bản cuối (tự khởi tạo)** | **0.43** | **0.57** | **0.63** | **0.54** | **0.55** | **0.71** |

(*) Không phải nghiệm của graph: baseline xuất phát đúng từ ground truth, IMU lý tưởng không có sai số,
và bộ giải dừng trước khi hội tụ (J = 147.9, cực tiểu là 140.2). Giải tới cùng thì mô hình baseline cho 0.41 m.

Trên 10 seed khác (201–210, `results/monte_carlo.csv`):

| Kịch bản | Baseline, trung bình | Nhóm, trung bình | Nhóm, seed xấu nhất |
|---|---|---|---|
| S2 | 28.60 | 0.78 | 1.72 |
| S3 | 42.49 | 0.99 | 1.80 |
| S4 | 26.22 | 0.74 | 1.39 |

## Những điểm cần nắm khi bảo vệ

- **Vì sao baseline kém hơn cả GPS đơn lẻ ở S2–S4?** Bias gia tốc kế khoảng 0.15 m/s² nhưng baseline
  tin IMU theo mức nhiễu trắng rất nhỏ, nên graph nghe theo IMU sai thay vì GPS. Tắt cả 5 cải tiến
  trong `fg_fusion` thì ra lại đúng baseline (28.91 m ở S2), chứng tỏ khác biệt là do mô hình.
- **Bias là cải tiến quan trọng nhất, kế đến là vận tốc GPS.** Cauchy giúp rõ ở S4 (0.91 → 0.56 m), nơi có
  nhiều outlier. Ở S2, S3 của bộ data này, lever arm, Cauchy và nhiễu tương quan gần như không đổi RMSE ngang
  (chênh vài cm, có chỗ tăng nhẹ). Lever arm giảm chủ yếu sai số độ cao. Đừng nói mỗi bước đều giảm sai số.
- **Bộ giải:** với IMU lý tưởng, λ = 1e-4 của baseline quá lớn nên dừng sớm. Nhóm dùng λ = 1e-9.
- **Sai số hướng còn khoảng 0.5 độ** ở S2–S4 chủ yếu không phải lỗi thuật toán. Ma trận lệch trục của generator
  gần như xoay cả khối IMU 0.5 độ mỗi trục; từ IMU và GPS không thể thấy phép xoay này.
- **Vận tốc GPS của generator** là vận tốc tại IMU, không phải tại ăng-ten (thiếu ω × l). Factor vận tốc
  của nhóm theo đúng generator. Với dữ liệu thật phải thêm số hạng này.
- **Thông số** `rwScaleAcc`, `rwScaleGyro`, `cauchy` chọn trên seed 101–104, không dùng seed 2026
  hay 201–210. Kết quả ít nhạy với các thông số này.

## Giả định còn lại

- Gốc ENU là điểm xuất phát và xe đứng yên ít nhất 4 s đầu (quy ước chung của baseline).
- Yaw ban đầu suy từ hướng chạy, đúng với xe, không đúng với drone bay ngang.
- Mức nhiễu IMU lấy theo `imuGrade`, mức nhiễu GPS lấy từ `config.json`.
- Giải cả mẻ sau khi có đủ dữ liệu, không chạy thời gian thực.
