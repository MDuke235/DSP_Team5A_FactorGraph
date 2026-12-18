# Đặc tả Phiên bản Baseline 3D — INS/GPS Factor Graph (Đã chốt)

Tài liệu mô tả ngắn gọn, đầy đủ 4 hạng mục đã thống nhất cho phiên bản **3D Baseline** (`ins_gps_3d/`).

---

## 1. Phạm vi Data Generator (Baseline 3D)

- **Hệ tọa độ & đơn vị chuẩn:** Toàn cục **ENU** (Đông–Bắc–Lên, gốc `lla0 = [21.0049, 105.8433, 20]`), thân xe **Body** ($x$ trước, $y$ trái, $z$ lên), đơn vị SI (`m`, `m/s`, `m/s^2`, `rad`, `rad/s`; chỉ đổi sang độ khi xuất CSV/vẽ hình).
- **Quỹ đạo:** Hình số 8 phẳng (`figure8`, $100\text{ m} \times 50\text{ m}$, `hillHeight = 0`), thời lượng `120 s` (`lapTime = 60 s`), đứng yên `5 s` đầu/cuối (`tStill = 5 s`), tăng/giảm tốc mượt `5 s`, thân xe nghiêng nhẹ theo gia tốc cua (`1°/(m/s²)`).
- **Tần số lấy mẫu:** IMU `100 Hz` ($\Delta t = 0.01\text{ s}$), GPS `1 Hz`.
- **Mô hình nhiễu Baseline (chốt chung 3 nhóm ngày 9/12):**
  - **IMU (chỉ giữ 2 loại):** Nhiễu trắng Gaussian (`noiseDensity`: `400 ug/√Hz` acc, `0.005 °/s/√Hz` gyro) + Bias cố định (`[15, -10, 20] mg` acc, `[0.3, -0.2, 0.25] °/s` gyro). **Tắt về 0:** `randomWalk`, `biasInstability`, `scaleFactor`, `misalign`.
  - **GPS (chỉ giữ 3 loại):** Nhiễu trắng Gaussian (`sigmaH = 1.5 m`, `sigmaV = 3.0 m`, `sigmaVel = 0.1 m/s`) + Outliers ngang phân phối đều `15–40 m` + Outage (mất sóng hoàn toàn). **Tắt về 0:** `corrSigmaH`, `corrSigmaV`, `leverArm`.
- **4 kịch bản chuẩn:** `S1_figure8_ideal` (IMU lý tưởng, kiểm chứng), `S2_figure8_consumer` (3% outlier, mất GPS `40–55 s`), `S3_figure8_tunnel` (3% outlier, mất GPS `40–70 s`), `S4_figure8_outliers` (10% outlier, không mất sóng).

---

## 2. Phạm vi Algorithm (Baseline 3D — `fg_simple.m`)

- **Kiến trúc:** Đồ thị nhân tử 3D trên $SO(3)$, đặt nút mỗi `1 Hz` ($K = 121$ nút).
- **Vector trạng thái (9 ẩn/nút):** $x_k = (R_k \in SO(3),\; p_k \in \mathbb{R}^3,\; v_k \in \mathbb{R}^3)$ — **chưa ước lượng bias IMU** ($b_a = b_g = 0$).
- **3 loại nhân tử:**
  1. `Prior Factor` (9 chiều): neo trạng thái đầu $(R_1, p_1, v_1)$.
  2. `IMU Preintegration Factor` (9 chiều): gộp 100 mẫu IMU giữa 2 nút thành $(\Delta R, \Delta v, \Delta p)$ + hiệp phương sai $9\times 9$.
  3. `GPS Position Factor` (3 chiều): hàm mất mát bình phương thuần $L_2$ (chưa có Robust Kernel, chưa bù lever-arm).
- **Bộ giải:** Sparse Levenberg-Marquardt xây tăng dần theo lô 10 nút rồi tối ưu toàn cục (chưa tính biên tin cậy $3\sigma$).

---

## 3. Interface dữ liệu đầu ra của Data Generator

Mỗi kịch bản lưu trong một thư mục riêng (`datasets/<scenario_name>/`) gồm đúng 6 file chuẩn:

| File | Nội dung & cấu trúc cột | Vai trò |
|---|---|---|
| `imu.csv` | `t, acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z` (`100 Hz`, hệ Body, SI) | Đầu vào thuật toán |
| `gps.csv` | `t, lat, lon, alt, E, N, U, vE, vN, vU` (`1 Hz`, đã bỏ mẫu trong khoảng outage) | Đầu vào thuật toán |
| `ground_truth.csv` | `t, E, N, U, vE, vN, vU, roll_deg, pitch_deg, yaw_deg` (`100 Hz`) | Chỉ để chấm điểm & prior đầu |
| `gps_truth.csv` | Tọa độ thật của ăng-ten GPS và cờ `isOutlier` | Chỉ để đánh giá |
| `config.json` | Toàn bộ tham số cấu hình kịch bản (`lla0`, `gps`, `outages`, `seed`, …) | Metadata chuẩn chung |
| `dataset.mat` | Struct MATLAB (`cfg`, `traj`, `imu`, `gps`) | Tiện đọc nhanh trong MATLAB |

**Giao diện đầu ra của mọi thuật toán (`*_estimate.csv` — 10 cột chuẩn chung để so sánh chéo):**
`t, pE, pN, pU, vE, vN, vU, roll_deg, pitch_deg, yaw_deg`

---

## 4. Cách đánh giá Algorithm, Thông số & Hình vẽ

- **Hàm đánh giá chuẩn:** So sánh `*_estimate.csv` với `ground_truth.csv` (nội suy theo mốc thời gian ước lượng) bằng cùng 1 bộ chỉ số:
  1. **RMSE vị trí ngang** (`RMSE_H`, m) — *chỉ số chính* (tính cho toàn tuyến, lúc có GPS, và **riêng trong đoạn mất GPS `Outage`**).
  2. **RMSE vị trí 3D** (`RMSE_3D`, m) & **Sai số ngang cực đại** (`Max_H`, m).
  3. **RMSE vận tốc 3D** (`m/s`) & **RMSE góc tư thế** (`Roll, Pitch, Yaw`, độ, đã wrap về $[-\pi, \pi]$).
  4. **Thời gian chạy** (`Runtime`, giây) *(bản nâng cao bổ sung thêm **Bias RMSE** và **độ phủ biên $3\sigma$**)*.
- **Bộ hình vẽ chuẩn cho mỗi kịch bản:**
  1. **Bản đồ quỹ đạo 2D (E–N):** so sánh Đường thật, GPS, Chỉ IMU, và Factor Graph (đánh dấu rõ đoạn mất GPS).
  2. **Sai số vị trí ngang theo thời gian:** kèm vùng tô xám đoạn mất GPS (và đường biên $3\sigma$ ở bản nâng cao).
  3. **Góc hướng 3D theo thời gian:** 3 đồ thị con cho `Roll`, `Pitch`, `Yaw` ước lượng so với thật.
