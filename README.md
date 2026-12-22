# DSP Project 5 — Factor-Graph INS/GPS Fusion (Team-5A)

Kho lưu trữ mã nguồn, dữ liệu mô phỏng, tài liệu kỹ thuật, báo cáo và công cụ trực quan hóa của **Team-5A** cho đề tài **"5. Factor-Graph INS/GPS Fusion"**: ước lượng quỹ đạo UAV/phương tiện bằng cách hợp nhất dữ liệu IMU tần số cao (`100 Hz`) với GPS tần số thấp (`1–2 Hz`) dưới dạng bài toán tối ưu phi tuyến Factor Graph, chịu được trôi bias IMU, lệch ăng-ten (lever arm), trễ đồng bộ thời gian, mất sóng GPS kéo dài và nhiễu ngoại lai (outliers).

> **Nhóm:** Team-5A ([GROUP_INFO.md](GROUP_INFO.md)) · **Ngôn ngữ chính:** MATLAB (base MATLAB R2019b+, không yêu cầu toolbox) & Web Visualizer (HTML/JS) · **Phiên bản giao diện:** `1.0.0`

---

## 1. Cấu trúc dự án & Vai trò từng file

Ký hiệu phân loại vai trò (giúp nhận diện nhanh luồng chạy chính và các module dùng chung):
- **`[3D Chính]`**: luồng thuật toán, sinh dữ liệu, kiểm định & benchmark 3D chính thức của nhóm (`ins_gps_3d/`).
- **`[3D Advanced]`**: phiên bản đóng gói độc lập chỉ chứa thuật toán `fg_advanced.m` để chạy trực tiếp lên dataset ngoài (`ins_gps_3d_advanced/`).
- **`[Dùng chung]`**: module thư viện được các script chính gọi tự động (**không xóa**).
- **`[Web Demo]`**: giao diện trực quan hóa 2D/3D tương tác và slide thuyết trình.
- **`[Baseline 2D]`**: luồng baseline 2D giai đoạn 1 (`.mat`), giữ lại để đảm bảo tương thích ngược.

```text
.
├── GROUP_INFO.md                          # Thông tin nhóm, phân công và phiên bản giao diện (v1.0.0)
├── AI_USAGE.md                            # Khai báo sử dụng AI và quy trình tự kiểm chứng của nhóm
├── README.md                              # Tổng quan dự án, kết quả benchmark và hướng dẫn chạy
├── index.html                             # [Web Demo] Trang tổng quan & demo kết quả dự án
├── POSTER_v1.png                          # Poster A3 bản nháp / xuất hình
│
├── ins_gps_3d/                            # [3D Chính] Hệ sinh thái Factor Graph 3D hoàn chỉnh (MATLAB)
│   ├── fg_fusion.m                        # [3D Chính] Bộ giải Factor Graph 3D của Team-5A (18 ẩn/nút, 5 cải tiến, tự khởi tạo, đa định dạng)
│   ├── fg_simple.m                        # [Dùng chung] Baseline 3D chung của đề tài (giữ nguyên làm chuẩn đối chiếu)
│   ├── fg_options.m                       # [Dùng chung] Siêu tham số và công tắc bật/tắt từng cải tiến (Ablation)
│   ├── run_group.m                        # [3D Chính - CLI] Chạy benchmark Baseline vs từng cải tiến trên S1–S4, xuất bảng & hình vào results/
│   ├── run_monte_carlo.m                  # [3D Chính - CLI] Kiểm tra độ ổn định trên 10 seed độc lập (201–210)
│   ├── generate_group_data.m              # [3D Chính - CLI] Sinh bộ dữ liệu chuẩn S1–S4 (seed 2026) vào data/advanced/
│   ├── generate_challenge_data.m          # [3D Chính - CLI] Sinh kịch bản Challenge C1_hill_tunnel_sync vào data/challenge/ & benchmark
│   ├── check_dataset.m                    # [Dùng chung] Bộ kiểm định tự động 10 tiêu chí [0a]–[5c]
│   ├── evaluate_est.m                     # [Dùng chung] Chấm điểm RMSE ngang/3D, outage, vận tốc, góc hướng
│   ├── plot_fusion.m                      # [Dùng chung] Vẽ biểu đồ quỹ đạo, sai số và biên độ bất định
│   ├── traj_generate.m / imu_generate.m / gps_generate.m / imu_params.m / default_config.m / save_dataset.m
│   │                                      # [Dùng chung] Bộ mô phỏng 6-DoF, IMU 6 thành phần sai số & GPS (AR-1, lever arm, timeOffset, outage, outlier)
│   ├── t3_run_all.m / t3_make_report.m    # [3D Chính] Đánh giá & phân tích nguyên nhân vỡ quỹ đạo của Baseline (Task 3)
│   ├── README_NHOM.md                     # Ghi chú chi tiết thuật toán, hạn chế và điểm cần nắm khi bảo vệ
│   └── results/                           # Bảng ablation.csv, monte_carlo.csv, challenge_benchmark.csv & hình vẽ
│
├── ins_gps_3d_advanced/                   # [3D Advanced] Bản đóng gói gọn chỉ gồm thuật toán & Ablation
│   ├── fg_advanced.m                      # [3D Advanced] Solver SO(3) 15 ẩn/nút (Bias + Huber→Cauchy IRLS + Lever-Arm + 3σ Coverage)
│   ├── run_ablation.m                     # [3D Advanced] Chạy tự động Ablation A0 → A3 trên thư mục dataset bất kỳ
│   └── README.md / EVALUATION_GUIDE.md    # Hướng dẫn chạy trên MATLAB Online và tiêu chí đánh giá
│
├── visualizer/                            # [Web Demo] Ứng dụng trực quan hóa quỹ đạo 2D/3D tương tác
│   ├── server.js                          # [Web Demo] HTTP server cục bộ (http://127.0.0.1:8085/)
│   ├── index.html / app.js / styles.css   # Giao diện 3D tương tác, so sánh quỹ đạo & tín hiệu IMU/GPS
│   └── demo_solver.js / real_data.js      # Dữ liệu thực tế và mô phỏng minh họa trên trình duyệt
│
├── data/
│   ├── advanced/                          # [3D Chính] 4 kịch bản chuẩn S1–S4 (seed 2026) kèm ground truth & README.md
│   ├── challenge/                         # [3D Chính] Kịch bản Challenge C1_hill_tunnel_sync (+ README.md manifest cho 2 nhóm khác)
│   ├── baseline/                          # [Baseline 2D] Dữ liệu baseline 2D (.mat)
│   └── tests/                             # Bộ kiểm thử bổ sung
│
├── docs/
│   ├── interface.md                       # Đặc tả giao diện v1.0.0 (cả Baseline 2D .mat và Advanced 3D CSV/JSON)
│   ├── data-model.md                      # Mô hình dữ liệu Baseline 2D & Advanced 3D, căn cứ datasheet và giới hạn
│   ├── usage.md                           # Hướng dẫn cài đặt và chạy từng thành phần
│   ├── advanced-data-generator.md         # Tài liệu chi tiết bộ sinh dữ liệu 3D & kiểm định [0a]–[5c]
│   ├── advanced-algorithm.md              # Tài liệu chi tiết thuật toán fg_fusion.m & kết quả Ablation / Challenge
│   └── BASELINE_SPEC.md / baseline-summary.md / phase1-agreement-draft.md
│
├── configs/                               # [Baseline 2D] project.yaml & baseline_config.m
├── src/                                   # [Baseline 2D] Mã nguồn generator, solver, evaluator 2D
├── run_all.m / run_algorithm.m / run_challenge.m / setup_paths.m
│                                          # [Baseline 2D] Điểm vào chương trình 2D theo giao diện Phase 1
├── reports/                               # Báo cáo kỹ thuật cuối kỳ (final-report-factor-graph-3d.md)
├── slides/                                # Slide thuyết trình (presentation.html)
├── logs/                                  # Nhật ký họp (meetings/) và nhật ký công việc (work/)
└── artifacts/                             # Kết quả chạy, hình vẽ và bằng chứng thực nghiệm
```

### Luồng phụ thuộc chính (3D Factor Graph)

```text
run_group.m / run_monte_carlo.m / generate_challenge_data.m
        │
        ├──► generate_group_data.m ──► traj_generate.m + imu_generate.m + gps_generate.m
        │                              └──► check_dataset.m ──► data/advanced/ & data/challenge/
        │
        ├──► fg_simple.m (Baseline 3D)
        ├──► fg_fusion.m (Team-5A 3D) ◄── fg_options.m
        │
        └──► evaluate_est.m + plot_fusion.m ──► ins_gps_3d/results/
```

---

## 2. Trình tự chạy nhanh

### 2.1. Yêu cầu môi trường
- **MATLAB R2019b trở lên** (chỉ cần base MATLAB, không cần cài thêm toolbox).
- *(Tùy chọn cho Web Visualizer)* **Node.js** để chạy server cục bộ.

### 2.2. Chạy Benchmark 3D chính thức (`ins_gps_3d/`)

Mở MATLAB tại thư mục gốc repository:

```matlab
cd ins_gps_3d
run_group          % So sánh Baseline vs từng cải tiến trên S1–S4 -> xuất bảng & hình vào results/
run_monte_carlo    % Đánh giá ổn định trên 10 seed độc lập (201–210)
```

Hoặc chạy không cần mở giao diện MATLAB (từ PowerShell/Terminal):

```powershell
matlab -batch "cd ins_gps_3d; run_group"
matlab -batch "cd ins_gps_3d; run_monte_carlo"
```

### 2.3. Sinh & Chạy kịch bản Challenge (`C1_hill_tunnel_sync`)

```matlab
cd ins_gps_3d
generate_challenge_data    % Sinh data/challenge/C1_hill_tunnel_sync, kiểm định [0a]-[5c] và benchmark
```

### 2.4. Chạy thuật toán `fg_fusion` trên dữ liệu bất kỳ (kể cả dữ liệu của nhóm khác)

`fg_fusion.m` tự nhận diện cả định dạng Team-5A (`lla + vENU + config.json`) và định dạng ngoài hệ ENU (`t, x, y, z + metadata.json`, ví dụ dữ liệu của Team-5B), tự bù `timeOffset` và thích ứng tần số GPS (`1 Hz` / `2 Hz`):

```matlab
cd ins_gps_3d
o.outFile = 'est.csv';                                       % Xuất quỹ đạo 100 Hz (t,E,N,U)
est = fg_fusion('duong/dan/imu.csv', 'duong/dan/gps.csv', 'duong/dan/config.json', o);
r   = evaluate_est('duong/dan/thu_muc_co_est_va_ground_truth');
```

### 2.5. Chạy bản đóng gói `ins_gps_3d_advanced/` (MATLAB Online)

```matlab
cd ins_gps_3d_advanced
res = fg_advanced('../data/advanced/S2_figure8_consumer');
run_ablation('../data/advanced');
```

### 2.6. Chạy Web Visualizer cục bộ

```powershell
node visualizer/server.js
```

Mở trình duyệt tại `http://127.0.0.1:8085/` (trang tổng quan) hoặc `http://127.0.0.1:8085/visualizer/index.html` (trực quan hóa 3D tương tác).

### 2.7. Chạy Baseline 2D (tương thích ngược Phase 1)

```matlab
run_all                                                         % generate -> validate -> run -> evaluate -> plot
M = run_challenge('path/to/Team-YY_case1.mat');                 % Chạy thử dữ liệu 2D .mat của nhóm khác
```

---

## 3. Tóm tắt mô hình & Kết quả Benchmark 3D

> **Trạng thái kiểm chứng:** Đã chạy và xác minh trực tiếp trên MATLAB (ngày 2026-12-07 cho S1–S4 và Monte Carlo 10 seed; ngày 2026-12-18 trên MATLAB Online cho kịch bản Challenge `C1_hill_tunnel_sync`).

### 3.1. Bộ kịch bản 3D chuẩn (`S1–S4`) và Challenge (`C1`)

| Kịch bản | Thư mục | Cấp IMU | Tần số GPS | Outages | Outliers | Điểm đặc biệt |
|---|---|---|---|---|---|---|
| `S1_figure8_ideal` | `data/advanced/` | Ideal | 1 Hz (121 mẫu) | Không | 0 | Sanity check tích phân & solver |
| `S2_figure8_consumer` *(chính)* | `data/advanced/` | Consumer (MPU-6050) | 1 Hz (105 mẫu) | 40–55 s (15 s) | 4 (17–31 m) | MEMS đầy đủ + outage + outlier |
| `S3_figure8_tunnel` | `data/advanced/` | Consumer (MPU-6050) | 1 Hz (90 mẫu) | 40–70 s (30 s) | 4 (17–31 m) | Chui hầm mất GPS kéo dài 30 s |
| `S4_figure8_outliers` | `data/advanced/` | Consumer (MPU-6050) | 1 Hz (121 mẫu) | Không | 12 (17–40 m) | Mật độ outlier ~10% |
| **`C1_hill_tunnel_sync`** *(Challenge)* | `data/challenge/` | Consumer (MPU-6050) | **2 Hz** (159 mẫu, **trễ 30 ms**) | **30–50 s & 75–95 s (40 s)** | 9 (max 36.6 m) | **Dốc đồi ±20 m + trễ đồng hồ + lever arm 3 trục** |

### 3.2. Ablation Study trên `S1–S4` (RMSE vị trí ngang [m], 1 Hz)

| Phương pháp | S1 | S2 | S3 | S4 | S2 trong outage | S3 trong outage |
|---|---:|---:|---:|---:|---:|---:|
| Baseline `fg_simple` | 0.00 (*) | 28.91 | 42.89 | 26.76 | 33.64 | 73.73 |
| + IMU bias | 0.71 | 1.59 | 2.37 | 2.15 | 1.73 | 3.76 |
| + GPS velocity | 0.39 | 0.53 | 0.62 | 0.88 | 0.42 | 0.79 |
| + Lever arm | 0.42 | 0.52 | 0.60 | 0.91 | 0.44 | 0.75 |
| + Cauchy kernel | 0.43 | 0.54 | 0.62 | 0.56 | 0.49 | 0.76 |
| + Nhiễu GPS tương quan (AR-1) | 0.43 | 0.57 | 0.63 | 0.53 | 0.55 | 0.72 |
| **Bản cuối `fg_fusion` (tự khởi tạo)** | **0.43** | **0.57** | **0.63** | **0.54** | **0.55** | **0.71** |

(*) Không phải nghiệm hội tụ của graph: baseline xuất phát đúng từ ground truth với IMU không nhiễu và dừng sớm ở $\lambda = 10^{-4}$; giải tới hội tụ cho `0.41 m`.

### 3.3. Monte Carlo 10 seed (`201–210`) & Kịch bản Challenge (`C1_hill_tunnel_sync`)

| Kịch bản | Baseline (RMSE ngang) | Team-5A `fg_fusion` (RMSE ngang) | Ghi chú / Worst seed / Outage |
|---|---:|---:|---|
| `S2` (trung bình 10 seed) | 28.60 m | **0.78 m** | Seed xấu nhất: `1.72 m` |
| `S3` (trung bình 10 seed) | 42.49 m | **0.99 m** | Seed xấu nhất: `1.80 m` |
| `S4` (trung bình 10 seed) | 26.22 m | **0.74 m** | Seed xấu nhất: `1.39 m` |
| **`C1_hill_tunnel_sync`** | **1613.53 m** | **1.40 m** | 3D: `1.41 m` · Outage: `1.57 m` · Vel: `0.060 m/s` |

![Horizontal RMSE as each improvement is added](ins_gps_3d/results/ablation.png)

---

## 4. Challenge data cho các nhóm khác

Bộ dữ liệu Challenge của Team-5A nằm tại **[data/challenge/C1_hill_tunnel_sync/](data/challenge/README.md)** (kèm manifest chi tiết về cấu hình, định dạng, tiêu chí kiểm định và lý do thực tế).

Theo quy định môn học, dữ liệu Challenge được upload lên [thư mục Google Drive chung](https://drive.google.com/drive/folders/1ITuDtuFODzus5bAaQVihR5sXhCHIapS5?usp=sharing) chậm nhất **48 giờ trước buổi bảo vệ** theo cấu trúc:

```text
Projects/
└── Project-5/
    ├── Team-5A/
    │   ├── README.md                 # Copy từ data/challenge/README.md
    │   └── C1_hill_tunnel_sync/      # imu.csv, gps.csv, config.json (+ ground_truth khi chấm điểm)
    └── ...
```

---

## 5. Tài liệu tham khảo trong kho lưu trữ

- **Báo cáo cuối kỳ:** [reports/final-report-factor-graph-3d.md](reports/final-report-factor-graph-3d.md)
- **Thuật toán 3D nâng cấp:** [docs/advanced-algorithm.md](docs/advanced-algorithm.md) · [ins_gps_3d/README_NHOM.md](ins_gps_3d/README_NHOM.md)
- **Bộ sinh dữ liệu 3D & kiểm định:** [docs/advanced-data-generator.md](docs/advanced-data-generator.md) · [data/advanced/README.md](data/advanced/README.md)
- **Manifest dữ liệu Challenge:** [data/challenge/README.md](data/challenge/README.md)
- **Đặc tả giao diện & mô hình dữ liệu:** [docs/interface.md](docs/interface.md) · [docs/data-model.md](docs/data-model.md) · [docs/usage.md](docs/usage.md)
- **Báo cáo phân tích lỗi Baseline (Task 3):** [ins_gps_3d/results_task3/task3_report.md](ins_gps_3d/results_task3/task3_report.md)
- **Nhật ký & khai báo AI:** [logs/](logs/) · [AI_USAGE.md](AI_USAGE.md)

---

## 6. Quy tắc chung của môn học

- Không commit mật khẩu, token, dữ liệu cá nhân hoặc file môi trường cục bộ.
- Mọi bộ dữ liệu mô phỏng quan trọng đều phải có mô tả và căn cứ thực tế trong tài liệu.
- Commit không thay thế work log; mọi thử nghiệm và quyết định đều được ghi trong [logs/](logs/).
- Mọi thành phần đều có hướng dẫn tái lập kết quả.
- Chỉ nộp những gì nhóm hiểu và có thể giải thích khi bảo vệ (xem [AI_USAGE.md](AI_USAGE.md)).
