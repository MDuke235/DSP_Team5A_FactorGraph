# Tài liệu Algorithm — Factor Graph INS/GPS 3D nâng cấp (Team-5A)

> Ngày hoàn thiện: 18.12.2026 · Mã nguồn chính: `ins_gps_3d/fg_fusion.m` · Thử nghiệm chéo 5B: `ins_gps_3d/run_group5b_challenge.m`

---

## 1. Kiến trúc thuật toán (`fg_fusion.m`)
Thuật toán nâng cấp từ bản nền `fg_simple.m` thành bài toán bình phương tối tiểu phi tuyến dạng **Full-Batch Factor Graph Smoother** trong không gian 3D (hệ ENU), chỉ đọc 3 file đầu vào (`imu.csv`, `gps.csv`, cấu hình `.json`) và hoàn toàn **không đọc ground truth**:

- **Vector trạng thái mỗi nút (18 ẩn số tại mỗi mốc GPS/giây):**
  $$\mathbf{x}_k = \big[\underbrace{\mathbf{R}_k \in SO(3)}_{3},\; \underbrace{\mathbf{p}_k}_{3},\; \underbrace{\mathbf{v}_k}_{3} \;\big|\; \underbrace{\mathbf{b}_{g,k}}_{3},\; \underbrace{\mathbf{b}_{a,k}}_{3} \;\big|\; \underbrace{\mathbf{c}_k}_{3}\big]$$
- **Hàm mục tiêu tối ưu toàn cục (Levenberg–Marquardt giải hệ Jacobian thưa):**
  $$J = \frac{1}{2}\Big(\|\mathbf{e}_{\text{prior}}\|^2 + \sum \|\mathbf{e}_{\text{IMU}}\|^2 + \sum \|\mathbf{b}_{k+1}-\mathbf{b}_k\|^2 + \sum \|\mathbf{c}_{k+1}-\phi\mathbf{c}_k\|^2 + \sum \|\mathbf{v}_k - \mathbf{v}_{\text{GPS},k}\|^2 + \sum \rho_{\text{Cauchy}}(\|\mathbf{p}_k + \mathbf{R}_k\mathbf{l}_b + \mathbf{c}_k - \mathbf{z}_{\text{GPS},k}\|^2)\Big)$$

---

## 2. Năm cải tiến cốt lõi & Tự khởi tạo không dùng đáp án
Mỗi cải tiến được điều khiển độc lập qua cờ bật/tắt trong `fg_options.m` để phục vụ Ablation Study:
1. **`useBias` (Ước lượng bias động + IMU Preintegration giải tích):** Gộp 100 mẫu IMU mỗi giây kèm ma trận đạo hàm bậc nhất $D$ theo $(\mathbf{b}_g, \mathbf{b}_a)$ để không phải tích phân lại khi tối ưu; mô hình hóa trôi bias theo Random Walk (hệ số `rwScale` bù cho sai tỉ lệ/lệch trục chưa mô hình hóa).
2. **`useVel` (Ràng buộc vận tốc GPS):** Khai thác trực tiếp vector vận tốc GPS khi bộ dữ liệu cung cấp, giúp chặn trôi vận tốc nhanh và giảm một nửa sai số hướng/vị trí trong hầm.
3. **`useLever` (Bù lệch tâm ăng-ten GPS):** Chiếu $\mathbf{l}_b$ qua ma trận xoay ước lượng $\mathbf{R}_k \mathbf{l}_b$ để ghép đúng tâm ăng-ten với tâm IMU khi xe xoay cua.
4. **`useRobust` (Hàm phạt Cauchy IRLS):** Tự động gán lại trọng số $w_q = \frac{1}{1 + s_q^2 / c^2}$ ($c = 2.5\sigma$) sau mỗi vòng lặp giải để triệt tiêu các điểm nhảy bậy 15–40 m.
5. **`useCorr` (Tách nhiễu GPS tương quan AR-1):** Thêm biến ẩn $\mathbf{c}_k$ tiến hóa theo $\mathbf{c}_{k+1} = \phi \mathbf{c}_k$, ngăn hiện tượng định vị bám theo sai số trôi chậm của GPS.
6. **Tự khởi tạo (`init_from_data`):** Tính `roll/pitch` từ vector trọng lực lúc đứng yên; tính `yaw` bằng tích phân con quay đối chiếu hướng vector vận tốc GPS trong 10 s đầu chạy xe.

---

## 3. Nâng cấp tương thích đa định dạng (Xử lý dữ liệu nhóm khác / Nhóm 5B)
Để đảm bảo `fg_fusion.m` chạy được dữ liệu ngoài bộ chuẩn Team-5A mà không cần sửa bằng tay:
- **Tự nhận diện schema JSON/CSV:** Tự phân biệt định dạng Team-5A (`lla` + `vENU` + `imuGrade`) và định dạng ngoài (như **Nhóm 5B**: tọa độ GPS trực tiếp ở hệ ENU `[t, x, y, z]`, không có cột vận tốc GPS, tham số nhiễu đọc trực tiếp từ `metadata.json`).
- **Tự bù trễ đồng bộ thời gian GPS (`gps_time_offset_s`):** Khi file metadata khai báo độ lệch đồng hồ GPS (ví dụ `0.02–0.03 s` ở bộ challenge 5B), thuật toán tự dịch mốc thời gian `tG = tG - gps_time_offset_s` trước khi khớp nút đồ thị.
- **Tự thích ứng tần số nút (`nodeRate`):** Tự động điều chỉnh nhịp nút đồ thị theo `gps_hz` (ví dụ `1 Hz` cho Team-5A và `2 Hz` cho Nhóm 5B) mà vẫn giữ nguyên phép preintegration liên tục trên `dt = 0.01 s` và xuất dày `100 Hz` (`dense_output`).
- **Tự khởi tạo mù cho hành trình đang chuyển động (`init_external_data`):** Khi xe không có pha đứng yên 5 s đầu hoặc không có vận tốc GPS, thuật toán tự suy vận tốc đầu theo trung vị sai phân các mẫu GPS đầu tiên (miễn nhiễm outlier tại $t=0$), ước lượng hướng chạy `yaw/pitch` ban đầu và nới lỏng prior để LM hội tụ.
- **Điều chỉnh chuẩn hóa Hessian (`sc`):** Cân chỉnh thang đo đường chéo ma trận thông tin trước khi nghịch đảo để tính độ bất định `sigP` ổn định ngay cả khi IMU gần như lý tưởng (tránh cảnh báo `badly scaled`).

---

## 4. Kết quả đánh giá trên dữ liệu chuẩn Team-5A (`S1–S4`)

### 4.1. Ablation Study (RMSE vị trí ngang [m], seed `2026` — `ablation.csv`)

| Kịch bản | Baseline | + Bias | + Vận tốc | + Lever Arm | + Cauchy | + Tương quan | **Bản cuối (tự khởi tạo)** | Trong Outage (cuối) |
|---|---|---|---|---|---|---|---|---|
| `S1_ideal` | `0.003` | `0.708` | `0.392` | `0.422` | `0.429` | `0.429` | **`0.429 m`** | — |
| `S2_consumer` | `28.909` | `1.590` | `0.534` | `0.522` | `0.541` | `0.572` | **`0.574 m`** | **`0.551 m`** (vs `33.638`) |
| `S3_tunnel` | `42.887` | `2.367` | `0.622` | `0.604` | `0.623` | `0.634` | **`0.634 m`** | **`0.714 m`** (vs `73.734`) |
| `S4_outliers` | `26.760` | `2.148` | `0.883` | `0.914` | `0.558` | `0.535` | **`0.538 m`** | — |

### 4.2. Độ ổn định Monte Carlo (10 seed `201–210` — `monte_carlo.csv`)
- **`S2_consumer`:** Tất cả 10 seed đạt RMSE ngang **`0.44–1.72 m`** (giảm mạnh so với Baseline `27.78–29.29 m`).
- **`S3_tunnel`:** Trong hầm 30 s, tất cả 10 seed giữ RMSE **`0.63–1.80 m`** (Outage RMSE `0.67–2.55 m` vs Baseline `70.97–76.63 m`).
- **`S4_outliers`:** Toàn bộ 10 seed với ~10% outlier đều giữ RMSE **`0.50–1.39 m`** (vs Baseline `25.58–26.97 m`).

---

## 5. Thử nghiệm trên Challenge Team-5A & bộ Challenge của Nhóm 5B (Đã xác minh MATLAB Online)

### 5.1. Trên bộ Challenge tự sinh của Team-5A (`data/challenge/C1_hill_tunnel_sync/`, `generate_challenge_data`)
Kiểm tra đồng thời leo dốc 3D (`±20 m`), GPS `2 Hz` trễ đồng hồ `0.03 s`, 2 đoạn mất sóng 20 s (`30–50 s`, `75–95 s`) và 8% outlier:
- **Baseline (`fg_simple.m`):** Pos RMSE ngang **`1613.525 m`** · Outage **`1298.896 m`** · Max **`3561.361 m`** (vỡ hoàn toàn do không bù trễ đồng hồ 30 ms, bias và outlier).
- **Team-5A (`fg_fusion.m`):** Pos RMSE ngang **`1.401 m`** · **3D RMSE `1.410 m`** · **Outage `1.567 m`** · Max **`1.911 m`** · Vel **`0.060 m/s`** · Góc nghiêng **`[0.47°, 0.55°, 0.65°]`**.

### 5.2. Thử nghiệm chéo trực tiếp trên bộ Challenge của Nhóm 5B (`run_group5b_challenge`)
Script tự động tải dữ liệu challenge công khai của Nhóm 5B vào thư mục tạm `tmp/` (đã `.gitignore`, không sao chép vào repo Team-5A) và chạy kiểm chứng cả 4 kịch bản (`ins_gps_3d/results/group5b_benchmark.csv`):

| Kịch bản (Nhóm 5B) | Raw GPS 3D | 5B 3D RMSE | **Team-5A Fair 3D** | Team-5A Fair H / Max | **Team-5A Blind 3D** | Thời gian |
|---|---:|---:|---:|---:|---:|---:|
| `nominal_3d` (xoắn ốc 40 s, lag 0.02 s) | `2.438 m` | `0.672 m` | **`0.465 m`** | `0.282 m` / `1.163 m` | **`0.612 m`** | `0.37 s` |
| `gps_outage` (2 khoảng mất GPS) | `2.319 m` | `1.667 m` | **`0.708 m`** | `0.577 m` / `0.961 m` | **`0.803 m`** (Outage `0.705 m`) | `0.27 s` |
| `gps_outliers` (nhiều outlier ~20 m) | `10.478 m` | `1.186 m` | **`0.451 m`** | `0.323 m` / `0.582 m` | **`0.660 m`** | `0.27 s` |
| `full_challenge` (custom eq + lag 0.03 s + outage + outliers) | `8.273 m` | **`4.987 m`** | `6.952 m` | `6.506 m` / `14.303 m` | `6.705 m` | `0.51 s` |

*Nhận xét:*
- Trên 3 kịch bản `nominal_3d`, `gps_outage` và `gps_outliers`, **Team-5A (`fg_fusion.m`) vượt trội rõ rệt so với cả bộ giải Python của Nhóm 5B** (giảm sai số còn **0.45–0.71 m** chỉ trong **0.27–0.37 s**, kể cả khi chạy **Blind-Init** không đọc đáp án đầu vào).
- Riêng ở `full_challenge`, file `ground_truth.csv` của Nhóm 5B có cột `vx, vy, vz, roll, pitch, yaw` đều bằng `0` trong khi thân xe dịch chuyển theo phương trình cong 3D; bộ giải Team-5A vẫn giữ sai số ổn định ~`6.7–6.9 m` (~`0.5 s`).
