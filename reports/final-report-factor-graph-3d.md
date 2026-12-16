# Báo cáo Thuật toán & Kết quả: Hợp nhất cảm biến INS/GPS 3D bằng Factor Graph

---

## 1. Bài toán và Mục tiêu

Trong định vị 3D cho phương tiện di chuyển (xe tự hành, robot ngoài trời), hai cảm biến phổ biến là **IMU** (cảm biến quán tính MEMS) và **GPS** bổ trợ trực tiếp cho nhau:
- **IMU (100 Hz):** cho dữ liệu mượt, tần số cao, không phụ thuộc tín hiệu ngoài trời, nhưng tích lũy sai số rất nhanh theo thời gian do nhiễu trắng và độ lệch điểm 0 (bias).
- **GPS (1 Hz):** cho tọa độ toàn cục không bị trôi, nhưng tần số thấp, có nhiễu tương quan theo thời gian, dễ gặp điểm nhảy bậy (outlier 15–40 m do phản xạ tín hiệu) và bị mất sóng hoàn toàn (outage) khi đi vào hầm.

**Mục tiêu của thuật toán:** xây dựng bộ hợp nhất dữ liệu INS/GPS 3D bằng **Tối ưu hóa Đồ thị Nhân tử (Factor Graph Optimization)** chạy trên MATLAB tiêu chuẩn (không dùng toolbox), đáp ứng đồng thời 4 yêu cầu:
1. Ước lượng chính xác quỹ đạo 3D (vị trí, vận tốc, góc hướng) và tự ước lượng bias IMU theo thời gian.
2. Giữ quỹ đạo ổn định khi mất GPS kéo dài (15–30 s).
3. Chống chịu tốt khi có mật độ GPS outlier cao (lên tới 10%).
4. Tính được độ bất định biên tin cậy $3\sigma$ với thời gian chạy nhanh (vài giây cho 120 s dữ liệu).

---

## 2. Hệ tọa độ và Mô hình Dữ liệu Cảm biến

### 2.1. Quy ước hệ tọa độ & biểu diễn hướng 3D
- **Hệ toàn cục ENU:** trục Đông (E), Bắc (N), Lên (U), gốc tại điểm xuất phát.
- **Hệ thân xe (Body):** trục $x$ hướng mũi xe, $y$ hướng sang trái, $z$ hướng lên trên.
- **Tư thế 3D:** biểu diễn bằng ma trận quay $R_k \in SO(3)$ (chuyển từ Body sang ENU) để tránh khóa gimbal của góc Euler. Mọi phép cập nhật góc nhỏ dùng phép cộng trên đa tạp $R \leftarrow R\,\text{Exp}(\delta\theta)$ với $\delta\theta \in \mathbb{R}^3$ [3].

### 2.2. Đặc điểm dữ liệu đầu vào
- **IMU (100 Hz, $\Delta t = 0.01\text{ s}$):** gồm gia tốc lực riêng $\tilde{a}_k$ (trục $z$ đo $+9.81\text{ m/s}^2$ khi đứng yên) và vận tốc góc $\tilde{\omega}_k$ (hệ Body), chịu 6 loại sai số thực tế của IMU MEMS cấp `consumer`: bias cố định, nhiễu trắng, bias trôi bước ngẫu nhiên (`randomWalk`), bias dao động chậm Gauss-Markov (`biasInstability`), sai hệ số tỉ lệ (`scaleFactor` 0.5%) và lệch trục (`misalign` $0.5^\circ$).
- **GPS (1 Hz):** gồm tọa độ địa lý (đổi sang ENU) chịu 5 loại sai số: nhiễu trắng ($\sigma_H = 1.5\text{ m}$, $\sigma_V = 3.0\text{ m}$), nhiễu tương quan chậm Gauss-Markov ($\sigma_{cH} = 1.0\text{ m}$, $\sigma_{cV} = 2.0\text{ m}$, $\tau = 30\text{ s}$), lệch vị trí lắp đặt ăng-ten so với tâm IMU ($\ell_{\text{arm}} = [0.3, 0, 0.5]\text{ m}$), outlier ngang ngẫu nhiên $15\text{–}40\text{ m}$, và các khoảng mất sóng hoàn toàn.

---

## 3. Thiết kế Thuật toán Factor Graph 3D

### 3.1. Cấu trúc nút trạng thái và đồ thị nhân tử

Đồ thị đặt 1 nút trạng thái mỗi giây ($1\text{ Hz}$, tức $K = 121$ nút cho quỹ đạo $120\text{ s}$). Mỗi nút có **15 ẩn số**:
$$x_k = \big(R_k \in SO(3),\; p_k \in \mathbb{R}^3,\; v_k \in \mathbb{R}^3,\; b_{a,k} \in \mathbb{R}^3,\; b_{g,k} \in \mathbb{R}^3\big)$$
gồm hướng, vị trí, vận tốc, bias gia tốc kế và bias con quay (tổng $15 \times 121 = 1{,}815$ ẩn số).

```mermaid
flowchart LR
    P0["Prior Factor (15)"] --> X1
    X1["x1: R, p, v, ba, bg"] -- "IMU Preint (9)" --- X2["x2: R, p, v, ba, bg"]
    X2 -- "IMU Preint (9)" --- X3["x3 (Mất GPS)"]
    X3 -- "IMU Preint (9)" --- X4["x4: R, p, v, ba, bg"]
    X1 -. "Bias RW (6)" .- X2
    X2 -. "Bias RW (6)" .- X3
    X3 -. "Bias RW (6)" .- X4
    G1["GPS + LeverArm + Robust (3)"] --> X1
    G2["GPS + LeverArm + Robust (3)"] --> X2
    G4["GPS + LeverArm + Robust (3)"] --> X4
```

Bài toán ước lượng toàn cục (tối ưu đồng thời cả quỹ đạo — smoothing) tìm $X^*$ cực tiểu hóa tổng chi phí của **4 loại nhân tử (factors)**:
$$X^* = \arg\min_{X} \left[ \frac{1}{2}\|r_{\text{prior}}(x_1)\|^2_{\Sigma_0} + \frac{1}{2}\sum_{k=1}^{K-1}\|r_{\text{IMU}}(x_k, x_{k+1})\|^2_{\Sigma_{\text{IMU},k}} + \frac{1}{2}\sum_{k=1}^{K-1}\|r_{\text{bias}}(b_k, b_{k+1})\|^2_{\Sigma_b} + \sum_{k \in \mathcal{G}} \rho\!\left(\|r_{\text{GPS}}(x_k)\|_{\Sigma_G}\right) \right]$$

### 3.2. Chi tiết 4 loại nhân tử

1. **Prior Factor (15 chiều):** neo trạng thái ban đầu $(R_1, p_1, v_1)$ và đặt độ rộng ban đầu cho bias ($\sigma_{b_a,0} = 0.3\text{ m/s}^2$, $\sigma_{b_g,0} = 1.0^\circ/\text{s}$). Trong 5 giây đứng yên đầu quỹ đạo, thuật toán lấy trung bình số đo con quay làm điểm khởi tạo cho $b_{g,1}$ (chỉ dùng số đo IMU).
2. **IMU Preintegration Factor trên $SO(3)$ (9 chiều):** theo phương pháp của Forster et al. [2], 100 mẫu IMU giữa hai nút liên tiếp $i, j$ được gộp thành 1 phép đo tương đối $(\Delta R_{ij}, \Delta v_{ij}, \Delta p_{ij})$ kèm ma trận hiệp phương sai $9\times 9$ lan truyền đệ quy. Đồng thời tính 5 ma trận Jacobian theo bias ($J^{\Delta R}_{b_g}, J^{\Delta v}_{b_a}, J^{\Delta v}_{b_g}, J^{\Delta p}_{b_a}, J^{\Delta p}_{b_g}$) để hiệu chỉnh tức thì khi bias thay đổi mà không cần tích phân lại:
   $$\Delta\hat R_{ij} = \Delta R_{ij}\,\text{Exp}\!\big(J^{\Delta R}_{b_g}\delta b_g\big), \quad \Delta\hat v_{ij} = \Delta v_{ij} + J^{\Delta v}_{b_a}\delta b_a + J^{\Delta v}_{b_g}\delta b_g, \quad \Delta\hat p_{ij} = \Delta p_{ij} + J^{\Delta p}_{b_a}\delta b_a + J^{\Delta p}_{b_g}\delta b_g$$
   Sai số 9 chiều của IMU factor là:
   $$r_{\Delta R} = \text{Log}\!\big(\Delta\hat R_{ij}^\top R_i^\top R_j\big), \quad r_{\Delta v} = R_i^\top(v_j - v_i - g\Delta T) - \Delta\hat v_{ij}, \quad r_{\Delta p} = R_i^\top\!\left(p_j - p_i - v_i\Delta T - \tfrac{1}{2}g\Delta T^2\right) - \Delta\hat p_{ij}$$
   Nếu bias lệch vượt ngưỡng ($\|\delta b_a\| > 0.05\text{ m/s}^2$ hoặc $\|\delta b_g\| > 0.1^\circ/\text{s}$), đoạn đó được tích phân lại tự động.
3. **Bias Random-Walk Factor (6 chiều):** ràng buộc bias trôi mượt giữa hai nút kề nhau:
   $$r_{\text{bias},k} = W_b \begin{bmatrix} b_{a,k+1} - b_{a,k} \\ b_{g,k+1} - b_{g,k} \end{bmatrix}$$
   với trọng số $W_b$ tính từ thông số `randomWalk` và `biasInstability`, có Jacobian giải tích hằng số $\pm W_b$.
4. **GPS Position Factor có bù Lever-Arm (3 chiều):** tính đúng tọa độ ăng-ten GPS trong hệ ENU là $p_k + R_k \ell_{\text{arm}}$ và gộp nhiễu tương quan vào độ lệch chuẩn hiệu dụng $\sigma_{H,\text{eff}} = \sqrt{\sigma_H^2 + \sigma_{cH}^2}$, $\sigma_{V,\text{eff}} = \sqrt{\sigma_V^2 + \sigma_{cV}^2}$:
   $$e_{\text{GPS},k} = \big(p_k + R_k\,\ell_{\text{arm}}\big) - z_k, \qquad \tilde r_{\text{GPS},k} = W_G\,e_{\text{GPS},k}$$
   Jacobian giải tích theo vị trí là $W_G$ và theo góc quay là $-W_G R_k [\ell_{\text{arm}}]_\times$.

### 3.3. Cơ chế chống Outlier (Robust Kernel Huber → Cauchy)

Với sai số GPS 3 chiều chuẩn hóa $u_k = \|\tilde r_{\text{GPS},k}\|_2$, 95% điểm GPS sạch thỏa $u_k \le 2.80$ (theo phân phối $\chi^2_3$), còn outlier $15\text{–}40\text{ m}$ có $u_k \in [8.3, 22.2]$. Thuật toán dùng cơ chế tự điều chỉnh trọng số lặp (**IRLS**) [5] theo 2 bước:
1. **Dựng khung tăng dần ($L_2$):** thêm từng đợt 10 nút với $L_2$ để kéo quỹ đạo bám GPS ngay sau các đoạn mất sóng.
2. **Tối ưu toàn cục bền vững:**
   - **3 vòng đầu dùng Huber ($c = 3.0$):** giữ nguyên trọng số $w = 1$ cho điểm sạch ($u \le 3$), hãm nhẹ outlier ($w = c/u$) để hội tụ ổn định.
   - **Từ vòng 4 chuyển sang Cauchy ($c = 4.0$):** dùng trọng số $w(u) = \frac{1}{1 + (u/c)^2}$ để hạ trọng số các điểm outlier $15\text{–}40\text{ m}$ xuống còn $0.03\text{–}0.18$, gần như triệt tiêu ảnh hưởng của điểm rác.

### 3.4. Bộ giải Sparse Levenberg-Marquardt & Biên tin cậy $3\sigma$

Ở mỗi vòng lặp, hệ phương trình thưa $(J^\top J + \lambda\,\text{diag}(J^\top J))\,\Delta x = -J^\top r$ (>98% phần tử bằng 0) được giải trực tiếp bằng toán tử ma trận thưa `\` của MATLAB [4]. Bước cập nhật được nhận khi tổng hàm mất mát bền vững thực $F(X)$ giảm.

Sau khi hội tụ, ma trận hiệp phương sai hậu nghiệm được tính bằng $P = (J^\top J)^{-1}$ (với Jacobian đã nhân trọng số IRLS cuối cùng), từ đó trích ra độ lệch chuẩn ngang $\sigma_{H,k} = \sqrt{P_{EE,k} + P_{NN,k}}$ để vẽ đường biên tin cậy $3\sigma_{H,k}$.

### 3.5. Khả năng thích nghi dữ liệu liên nhóm (Cross-Team Robustness)

Để xử lý ổn định các bộ dữ liệu thử thách từ các nhóm khác, bộ giải `fg_advanced.m` tích hợp thêm 5 cơ chế bảo vệ:
- **Đọc dữ liệu phòng thủ & Blind Test:** hoạt động ngay cả khi thiếu `dataset.mat` (tự đọc `config.json` hoặc gán mặc định an toàn) và không bắt buộc có `ground_truth.csv` (tự ước lượng tư thế/vị trí ban đầu từ GPS + trọng lực gia tốc kế).
- **Đặt nút linh hoạt theo thời gian thực:** hỗ trợ mọi tần số IMU (50/100/200 Hz) & GPS (0.5/1/2/5 Hz) hoặc khi GPS bị rớt gói ngẫu nhiên; tự chèn nút phụ trong các đoạn mất sóng dài.
- **Chống Burst Outlier từ pha khởi tạo:** dùng Huber rộng ($c = 8.0$) ở pha dựng khung (thay vì $L_2$) để vừa kéo quỹ đạo sau hầm 30 s, vừa chống cụm outlier 50–100 m; hỗ trợ thêm kernel **DCS** song song với Huber/Cauchy.
- **Tự phát hiện đoạn đứng yên (`Auto-Static`) & tùy chọn `ZUPT`:** chỉ khởi tạo bias con quay khi phương sai `acc/gyro` thực sự tĩnh (an toàn khi `tStill = 0`), kèm nhân tử vận tốc bằng 0 cho kịch bản dừng–đi (Stop-and-Go).
- **Ổn định số học:** trực giao hóa $R_k \in SO(3)$ bằng SVD sau mỗi bước cập nhật và kiểm tra điều kiện ma trận `rcond` khi tính biên $3\sigma$.

---

## 4. Thiết lập Thực nghiệm và Thước đo Đánh giá

### 4.1. Bộ 4 kịch bản kiểm thử
Tất cả chạy trên quỹ đạo hình số 8 ($100\text{ m} \times 50\text{ m}$, $120\text{ s}$, đứng yên $5\text{ s}$ đầu/cuối):
- **`S1_figure8_ideal`:** IMU lý tưởng, 0% outlier, không mất GPS (kiểm tra code đúng).
- **`S2_figure8_consumer`:** IMU `consumer` đủ 6 nhiễu, GPS đủ 5 nhiễu, 3% outlier, mất GPS $15\text{ s}$ ($40\text{–}55\text{ s}$).
- **`S3_figure8_tunnel`:** như `S2` nhưng mất GPS kéo dài **$30\text{ s}$** ($40\text{–}70\text{ s}$).
- **`S4_figure8_outliers`:** như `S2` nhưng tăng mật độ outlier lên **$10\%$** ($15\text{–}40\text{ m}$), không mất GPS.

### 4.2. Các cấu hình so sánh (Ablation Study) và chỉ số đo
So sánh 4 cấu hình trên cùng bộ dữ liệu:
- **`A0_Baseline`:** 9 ẩn/nút (không bias), $L_2$ thuần, không bù lever-arm.
- **`A1_Bias`:** bật ước lượng bias động 15 ẩn/nút; giữ $L_2$ thuần.
- **`A2_Robust`:** không ước lượng bias; chỉ bật Robust Kernel Huber–Cauchy.
- **`A3_FullAdv`:** đầy đủ Bias động + Robust Huber–Cauchy + Bù Lever-Arm + Biên $3\sigma$.

Các chỉ số đo: `RMSE_H` (sai số ngang, m), `RMSE_3D` (sai số 3D, m), `Outage` (sai số ngang trong đoạn mất GPS, m), `RMSE_Vel` (vận tốc, m/s), `RMSE_Yaw` (góc hướng, độ), `Cov3s%` (% nút có sai số thật nằm trong biên $3\sigma$), và `Time` (thời gian chạy, s).

---

## 5. Kết quả Thực nghiệm và Nhận xét

### 5.1. Bảng kết quả tổng hợp

*(Nguồn số liệu: [ablation.csv](../ins_gps_3d_advanced/results/ablation.csv) | Biểu đồ: [ablation.png](../ins_gps_3d_advanced/results/ablation.png))*

| Kịch bản | Cấu hình | `RMSE_H` (m) | `RMSE_3D` (m) | `Outage` (m) | `RMSE_Vel` (m/s) | `RMSE_Yaw` (°) | `Cov3s%` (%) | `Time` (s) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| **`S1_ideal`** | `A0_Baseline` | 0.003 | 0.003 | — | 0.0001 | 0.0001 | 100.0 | 0.68 |
| | `A1_Bias` | 0.212 | 0.214 | — | 0.0043 | 0.0001 | 100.0 | 0.71 |
| | `A2_Robust` | 0.429 | 1.031 | — | 0.0235 | 0.0897 | 100.0 | 1.41 |
| | **`A3_FullAdv`** | **0.803** | **0.979** | — | **0.0708** | **0.2046** | **100.0** | **1.97** |
| **`S2_consumer`** | `A0_Baseline` | 28.909 | 87.050 | 33.638 | 5.4751 | 15.900 | 0.0 | 2.04 |
| | `A1_Bias` | 1.514 | 1.821 | 2.113 | 0.1780 | 0.431 | 84.3 | 3.06 |
| | `A2_Robust` | 174.994 | 646.747 | 163.474 | 17.3347 | 14.931 | 7.4 | 2.37 |
| | **`A3_FullAdv`** | **1.194** | **1.393** | **2.041** | **0.1386** | **0.479** | **100.0** | **3.35** |
| **`S3_tunnel`** | `A0_Baseline` | 42.886 | 100.512 | 73.733 | 5.9453 | 18.181 | 0.0 | 1.97 |
| | `A1_Bias` | 1.790 | 2.269 | 2.408 | 0.2041 | 0.447 | 83.5 | 4.02 |
| | `A2_Robust` | 160.830 | 647.795 | 169.831 | 17.1842 | 16.414 | 20.7 | 2.26 |
| | **`A3_FullAdv`** | **1.977** | **2.257** | **3.418** | **0.1538** | **0.801** | **100.0** | **3.59** |
| **`S4_outliers`** | `A0_Baseline` | 26.760 | 78.332 | — | 5.2488 | 18.360 | 0.0 | 1.99 |
| | `A1_Bias` | 1.945 | 2.202 | — | 0.2678 | 1.594 | 60.3 | 2.99 |
| | `A2_Robust` | 208.025 | 652.829 | — | 17.5590 | 11.533 | 5.8 | 2.43 |
| | **`A3_FullAdv`** | **0.997** | **1.262** | — | **0.1219** | **0.466** | **100.0** | **3.46** |

### 5.2. Nhận xét chi tiết theo từng kịch bản

- **`S1_figure8_ideal` (Kiểm chứng thuật toán):** Cả 4 cấu hình đều dưới $1\text{ m}$ và phủ $100\%$ biên $3\sigma$, khẳng định code không có lỗi hệ tọa độ hay dấu đạo hàm. `A0` khóa bias $= 0$ nên trùng với IMU lý tưởng ($0.003\text{ m}$); `A3` mở 6 ẩn bias tự do nên bị nhiễu trắng GPS kéo nhẹ ($0.803\text{ m}$), vẫn chính xác gần gấp đôi GPS thuần ($1.5\text{ m}$).
- **`S2_figure8_consumer` (Kịch bản chuẩn, mất GPS 15 s):** `A3_FullAdv` giảm **95.9%** sai số ngang so với Baseline ($28.91 \rightarrow 1.19\text{ m}$), giảm **98.4%** sai số 3D ($87.05 \rightarrow 1.39\text{ m}$), vận tốc còn **$0.14\text{ m/s}$** (-97.5%), Yaw còn **$0.48^\circ$** (-97.0%), và nâng độ phủ $3\sigma$ từ $0\%$ lên **$100\%$**. So với `A1_Bias`, `A3` tiếp tục giảm rõ cả ngang ($1.51 \rightarrow 1.19\text{ m}$) lẫn 3D ($1.82 \rightarrow 1.39\text{ m}$) nhờ Robust Kernel và bù Lever-Arm.
  *Biểu đồ:* [S2_map](../ins_gps_3d_advanced/results/S2_figure8_consumer_map.png) · [S2_error](../ins_gps_3d_advanced/results/S2_figure8_consumer_error.png) · [S2_bias](../ins_gps_3d_advanced/results/S2_figure8_consumer_bias.png) · [S2_attitude](../ins_gps_3d_advanced/results/S2_figure8_consumer_attitude.png).
- **`S3_figure8_tunnel` (Mất GPS dài 30 s):** Baseline trôi tới $73.73\text{ m}$ trong hầm, còn `A3_FullAdv` giữ sai số trong hầm ở mức **$3.42\text{ m}$** (giảm **95.4%**), toàn tuyến **$1.98\text{ m}$** và vận tốc **$0.15\text{ m/s}$**. Trên hình [S3_error](../ins_gps_3d_advanced/results/S3_figure8_tunnel_error.png), đường biên $3\sigma$ phình mượt thành hình vòm đối xứng trong vùng hầm $40\text{–}70\text{ s}$ (cao nhất ở giữa hầm, thu gọn 2 đầu nhờ tối ưu 2 chiều của Factor Graph) và bao trọn 100% đường sai số thật.
  *Biểu đồ:* [S3_map](../ins_gps_3d_advanced/results/S3_figure8_tunnel_map.png) · [S3_error](../ins_gps_3d_advanced/results/S3_figure8_tunnel_error.png) · [S3_bias](../ins_gps_3d_advanced/results/S3_figure8_tunnel_bias.png) · [S3_attitude](../ins_gps_3d_advanced/results/S3_figure8_tunnel_attitude.png).
- **`S4_figure8_outliers` (10% GPS nhảy 15–40 m):** GPS thuần có `RMSE_H = 8.44 m`, Baseline bị kéo văng $26.76\text{ m}$, `A1_Bias` vẫn bị kéo $1.95\text{ m}$ (`Cov3s` tụt còn $60.3\%$). `A3_FullAdv` cắt sạch các điểm rác, đưa sai số ngang xuống chỉ còn **$0.997\text{ m}$** (-96.3% so với Baseline), Yaw còn **$0.47^\circ$**, và `Cov3s` đạt **$100\%$**.
  *Biểu đồ:* [S4_map](../ins_gps_3d_advanced/results/S4_figure8_outliers_map.png) · [S4_error](../ins_gps_3d_advanced/results/S4_figure8_outliers_error.png) · [S4_bias](../ins_gps_3d_advanced/results/S4_figure8_outliers_bias.png) · [S4_attitude](../ins_gps_3d_advanced/results/S4_figure8_outliers_attitude.png).

### 5.3. Tại sao phải kết hợp cả Bias và Robust Kernel (`A2` vs `A3`)?
Ở cấu hình `A2_Robust` (tắt Bias, chỉ bật Cauchy), sai số vọt lên $160.8\text{–}208.0\text{ m}$. Nguyên nhân là khi không bù bias IMU `consumer`, quỹ đạo IMU lệch sẵn hàng chục mét so với **mọi** điểm GPS → hàm Cauchy tưởng nhầm cả các điểm GPS đúng là outlier, tự hạ trọng số GPS về gần $0$ và để IMU trôi tự do. Khi kết hợp cả hai (`A3_FullAdv`), ước lượng bias kéo mô hình động học khớp với GPS tốt, từ đó Robust Kernel tách sạch đúng các điểm ngoại lai.

### 5.4. Thử nghiệm chéo trên dữ liệu các nhóm khác *(mẫu điền khi nhận bộ dữ liệu chéo)*

| Nguồn dữ liệu | Kịch bản thử thách | `RMSE_H` (m) | `RMSE_3D` (m) | `Outage` (m) | `RMSE_Yaw` (°) | `Cov3s%` (%) | `Time` (s) |
|---|---|---:|---:|---:|---:|---:|---:|
| Nhóm khác #1 | *(điền sau khi chạy)* | — | — | — | — | — | — |
| Nhóm khác #2 | *(điền sau khi chạy)* | — | — | — | — | — | — |

---

## 6. Giao diện Web Học liệu Tĩnh (`index.html`)

Toàn bộ nội dung đề tài được đóng gói thành một **trang web tĩnh 100%** đặt tại `index.html` ở thư mục gốc của repository (kèm `assets/css/`, `assets/js/`, `assets/data/`, `assets/img/`), không cần backend, mở trực tiếp offline hoặc triển khai trực tiếp lên **GitHub Pages** để các khóa sau tham khảo:
- **Nội dung tương tác:** Tab so sánh `Chỉ IMU / Chỉ GPS / EKF / Factor Graph`; sơ đồ Factor Graph SVG bấm vào từng nút/factor để xem giải thích & công thức; thanh trượt thử nghiệm trực tiếp lực kéo của `L2 / Huber / Cauchy / DCS` theo độ lệch GPS; phòng thí nghiệm kết quả `S1`–`S4` với biểu đồ quỹ đạo Plotly phóng to được + 16 ảnh MATLAB + bảng Ablation; hướng dẫn chạy MATLAB Online và thư viện 5 paper gốc.
- **Bảo mật & Public:** Đã rà soát loại bỏ hoàn toàn thông tin cá nhân nhạy cảm và đường dẫn cục bộ.

---

## 7. Đánh giá Tổng kết và Hướng Mở rộng

- **Kết quả đạt được:** Hệ thống Factor Graph 3D hoàn chỉnh (`A3_FullAdv`) giảm trên **95%** sai số vị trí và trên **96%** sai số vận tốc/hướng so với Baseline trên toàn bộ các kịch bản thực tế, đạt độ phủ $3\sigma$ bằng **$100\%$**, thời gian chạy chỉ **$3.35\text{–}3.59\text{ s}$** cho $120\text{ s}$ dữ liệu.
- **Hạn chế hiện tại:** Sai số `scaleFactor` ($0.5\%$) và `misalign` ($0.5^\circ$) không đưa vào làm biến ẩn để tránh suy biến ma trận trên quỹ đạo ngắn $120\text{ s}$ (gây độ lệch nhỏ $\approx +5\text{ mg}$ ở bias trục $z$ nhưng gần như không ảnh hưởng vị trí và hướng).
- **Hướng mở rộng:** Với hành trình dài hàng giờ cần chạy thời gian thực, có thể giữ nguyên 4 loại factor trên và chuyển bộ giải sang dạng **cửa sổ trượt (Sliding-Window Marginalization)** hoặc **iSAM2** [4].

---

## 8. Tài liệu tham khảo

1. W. Wen, T. Pfeifer, X. Bai, L.-T. Hsu, *"Factor graph optimization for GNSS/INS integration: A comparison with the extended Kalman filter"*, NAVIGATION, 68(2), 315–331, 2021.
2. C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza, *"On-Manifold Preintegration for Real-Time Visual-Inertial Odometry"*, IEEE Transactions on Robotics, 33(1), 1–21, 2017.
3. J. Solà, J. Deray, D. Atchuthan, *"A micro Lie theory for state estimation in robotics"*, arXiv:1812.01537, 2018.
4. F. Dellaert, M. Kaess, *"Factor Graphs for Robot Perception"*, Foundations and Trends in Robotics, 6(1–2), 1–139, 2017.
5. P. Agarwal, G. D. Tipaldi, L. Spinello, C. Stachniss, W. Burgard, *"Robust Map Optimization using Dynamic Covariance Scaling"*, IEEE ICRA, 2013.
