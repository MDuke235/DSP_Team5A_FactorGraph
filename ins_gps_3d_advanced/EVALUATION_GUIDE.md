# Hướng dẫn chi tiết: Cách đánh giá thuật toán, Thông số đo lường & Đọc hiểu các hình vẽ

Tài liệu này giải thích rõ **toàn bộ các thông số đánh giá**, **ý nghĩa từng hình vẽ** mà `fg_advanced.m`, `run_ablation.m` và `evaluate_est.m` xuất ra, và **cách nhận xét hiệu quả thuật toán** cho báo cáo / buổi bảo vệ.

---

## Phần 1: Các thông số đo lường hiệu quả (Metrics)

Mọi phép chấm điểm đều so sánh quỹ đạo ước lượng $(\hat p_k, \hat v_k, \hat{\text{eul}}_k, \hat b_{a,k}, \hat b_{g,k})$ với **Ground Truth** (`ground_truth.csv` và `dataset.mat`) tại $K = 121$ nút ($t = 0, 1, \dots, 120\text{ s}$).

| # | Thông số (biến trong code) | Công thức tính | Ý nghĩa vật lý | Như thế nào là ĐẠT / TỐT? |
|---|---|---|---|---|
| **1** | **RMSE vị trí ngang** (`RMSE_H`, `res.rmse.fg(1)`) | $\sqrt{\frac{1}{K}\sum_{k=1}^K \big((\hat p_{E,k}-p_{E,k})^2 + (\hat p_{N,k}-p_{N,k})^2\big)}$ | Sai số trung bình bình phương trên mặt phẳng bản đồ (Đông–Bắc), đơn vị **mét (m)**. Đây là **chỉ số chính (primary metric)**. | `S1_ideal`: $< 0.3\text{ m}$. `S2/S4`: nhỏ hơn rõ rệt so với GPS thuần (thường $< 1.0\text{–}1.5\text{ m}$). `S3_tunnel`: giảm mạnh gấp nhiều lần so với Baseline. |
| **2** | **RMSE vị trí 3D** (`RMSE_3D`, `res.rmse.fg(2)`) | $\sqrt{\frac{1}{K}\sum_{k=1}^K \|\hat p_k - p_k\|_2^2}$ | Sai số vị trí tổng hợp cả 3 chiều E–N–U (**m**), phản ánh thêm chất lượng ước lượng độ cao (trục U) và hiệu quả bù `leverArm`. | Luôn lớn hơn `RMSE_H` một chút (vì GPS trục U nhiễu gấp đôi trục ngang). Giảm rõ khi bật bù `leverArm`. |
| **3** | **Sai số ngang cực đại** (`Max_H`, `res.rmse.fg(3)`) | $\max_{k} \sqrt{(\hat p_{E,k}-p_{E,k})^2 + (\hat p_{N,k}-p_{N,k})^2}$ | Điểm tệ nhất trên toàn bộ hành trình (**m**). Cực nhạy với GPS outlier hoặc đoạn trôi lớn nhất trong hầm. | Với `S4_outliers`: nếu `Max_H` chỉ vài mét (trong khi GPS nhảy 30–40 m) → chứng tỏ Robust Kernel đã cắt sạch outlier. |
| **4** | **RMSE khi có GPS** (`res.rmseGpsOn`) | Tính `RMSE_H` chỉ trên các nút **ngoài** khoảng outage | Đo khả năng lọc mượt nhiễu trắng + nhiễu tương quan GPS trong điều kiện bình thường. | Nhỏ hơn độ lệch chuẩn GPS ($\approx 1.8\text{ m}$), thường cỡ $0.5\text{–}1.2\text{ m}$. |
| **5** | **RMSE trong đoạn mất GPS** (`Outage`, `res.rmseOutageFG`) | Tính `RMSE_H` chỉ trên các nút **nằm trong** khoảng outage (`40–55 s` ở S2, `40–70 s` ở S3) | **Thước đo quan trọng nhất cho Cải tiến 1 (Bias IMU)** và ưu thế smoothing của Factor Graph so với EKF. | Baseline thường vọt lên hàng chục mét ở S3; Advanced giữ được ở mức vài mét (giảm 70%–95%). |
| **6** | **RMSE vận tốc 3D** (`res.rmseVel`) | $\sqrt{\frac{1}{K}\sum_{k=1}^K \|\hat v_k - v_k\|_2^2}$ | Độ chính xác ước lượng vận tốc (**m/s**). Vận tốc càng chuẩn thì lúc mất GPS xe càng ít bị trôi. | Thường đạt $< 0.2\text{–}0.5\text{ m/s}$ trên S2–S4. |
| **7** | **RMSE góc tư thế** (`Roll, Pitch, Yaw`, `res.rmseAttDeg`) | $\sqrt{\frac{1}{K}\sum_{k=1}^K \text{wrap}(\hat\theta_k - \theta_k)^2}$ (đổi sang **độ**) | Sai số hướng thân xe 3D. Góc Roll/Pitch bị ràng buộc bởi trọng lực $g$; góc Yaw được quan sát khi xe chạy đổi hướng. | Roll & Pitch thường $< 0.5^\circ\text{–}1.5^\circ$; Yaw $< 1^\circ\text{–}3^\circ$. |
| **8** | **Sai số ước lượng Bias** (`res.rmseBa`, `res.rmseBgDeg`) | RMSE của $\hat b_a - b_a^{\text{true}}$ (**m/s²** hoặc **mg**) và $\hat b_g - b_g^{\text{true}}$ (**độ/s**) | Chứng minh thuật toán thực sự **học đúng bias vật lý** của cảm biến chứ không phải khớp ăn may. | Sau 15–20 s đầu, $\hat b_g$ bám sát bias thật (sai số $< 0.05^\circ/\text{s}$); $\hat b_{ax}, \hat b_{ay}$ bám tốt, $\hat b_{az}$ hội tụ chậm hơn do trùng phương trọng lực. |
| **9** | **Độ phủ biên tin cậy $3\sigma$** (`Cov3s%`, `res.cov3Sigma`) | $\frac{1}{K}\sum_{k=1}^K \mathbf{1}\big(e_{H,k} \le 3\sigma_{H,k}\big) \times 100\%$ | **Kiểm tra tính nhất quán thống kê (Cải tiến 4):** bao nhiêu % thời gian sai số thật nằm gọn trong đường biên $3\sigma$ do thuật toán tự báo. | Lý tưởng: **90%–99%**. Nếu quá thấp ($< 70\%$) → mô hình quá tự tin (do nhiễu tương quan hoặc chưa bù bias). |
| **10** | **Mức giảm sai số (%)** | $\dfrac{\text{RMSE}_{\text{Baseline}} - \text{RMSE}_{\text{Advanced}}}{\text{RMSE}_{\text{Baseline}}} \times 100\%$ | Con số trực quan nhất để trình bày trên slide và bảng kết luận. | Càng cao càng tốt (đặc biệt trên `S3_tunnel` và `S4_outliers`). |
| **11** | **Thời gian chạy** (`Time`, `res.runtime`) | Đo bằng `tic/toc` (giây) | Đánh giá chi phí tính toán thực tế của bộ giải Sparse LM. | Với 120 s (121 nút), kỳ vọng chỉ **1–3 giây** trên MATLAB Online. |

---

## Phần 2: Cách đọc hiểu từng hình vẽ xuất ra (5 biểu đồ)

Khi chạy `fg_advanced` và `run_ablation`, hệ thống tự động lưu bộ **5 hình vẽ chuẩn** để đưa thẳng vào báo cáo:

### Hình 1: `fg_advanced_map.png` — Bản đồ quỹ đạo 2D (Đông – Bắc)
- **Hiển thị:** Đường thật (`xanh lá`), các chấm GPS (`xanh dương`), đường ước lượng FG Advanced (`đỏ`), các vòng tròn đen đánh dấu **đoạn mất GPS**, và đường nét đứt xám (`Chỉ IMU` tích phân thuần).
- **Cách đọc & nhận xét:**
  - Đường xám (`Chỉ IMU`) sẽ bay văng ra khỏi hình số 8 rất xa → chứng minh IMU consumer không thể tự chạy một mình.
  - Các chấm xanh dương nằm văng ra ngoài 15–40 m là **GPS outlier**; đường đỏ vẫn đi mượt bám sát đường xanh lá mà không bị giật về phía các chấm văng đó → chứng minh **Robust Kernel hoạt động**.
  - Các vòng tròn đen (đoạn mất GPS) vẫn nằm sát đường xanh lá → chứng minh **ước lượng Bias + smoothing 2 chiều hoạt động**.

### Hình 2: `fg_advanced_error.png` — Sai số vị trí ngang theo thời gian & Biên $3\sigma$
- **Hiển thị:** Trục hoành là thời gian $0\text{–}120\text{ s}$, vùng tô **xám** là khoảng mất GPS (`40–55 s` hoặc `40–70 s`), chấm xanh là sai số GPS, đường đỏ là sai số thật của FG Advanced, đường nét đứt tím là **biên tin cậy $3\sigma$**.
- **Cách đọc & nhận xét:**
  - Ở `S4_outliers`: thấy rõ các chấm xanh vọt lên 15–40 m nhưng đường đỏ vẫn nằm phẳng sát đáy (~1 m).
  - Ở `S3_tunnel`: trong vùng xám, đường tím ($3\sigma$) tự động **phình lên thành hình vòm** (đỉnh ở giữa hầm, thu hẹp ở 2 đầu hầm vì có GPS neo cả trước lẫn sau), và đường đỏ nằm gọn dưới đường tím → minh họa trực quan nhất cho bản chất **smoothing** của Factor Graph.

### Hình 3: `fg_advanced_bias.png` — Hội tụ 6 thành phần Bias IMU ($b_a, b_g$)
- **Hiển thị:** 6 biểu đồ con (3 trục $x, y, z$ của bias gia tốc kế tính bằng `mg` ở hàng trên; 3 trục của bias con quay tính bằng `deg/s` ở hàng dưới). Đường đen là **bias thật** (có trôi nhẹ do random walk + Gauss-Markov), đường màu là **bias ước lượng**.
- **Cách đọc & nhận xét:**
  - Hàng dưới (`Bias gyro`): bám sát đường đen ngay từ giây đầu tiên nhờ khởi tạo từ 5 s đứng yên.
  - Hàng trên (`Bias acc`): trục $x, y$ nhanh chóng hội tụ về đường đen ngay khi xe bắt đầu chạy (giây 5–20); trục $z$ hội tụ chậm hơn một chút (nhận xét vật lý về tính quan sát được).

### Hình 4: `fg_advanced_attitude.png` — Ước lượng góc hướng 3D (Roll, Pitch, Yaw)
- **Hiển thị:** 3 biểu đồ con so sánh góc Roll, Pitch, Yaw ước lượng (chấm đỏ) với góc thật (đường đen).
- **Cách đọc & nhận xét:** Kiểm tra không có hiện tượng nhảy bậc hay khóa gimbal; ở kịch bản có dốc hoặc nghiêng cua, Roll và Pitch bám mượt biên độ nghiêng vài độ của thân xe.

### Hình 5: `results/ablation.png` — Biểu đồ cột Ablation Study (`A0` → `A3`)
- **Hiển thị:** So sánh `RMSE_H` của 4 cấu hình trên từng kịch bản `S1`–`S4`:
  - `A0 (Baseline)`: tắt cả Bias, Robust, Lever-Arm.
  - `A1 (+Bias)`: chỉ bật Bias.
  - `A2 (+Robust)`: chỉ bật Robust Kernel.
  - `A3 (Full Advanced)`: bật đủ Bias + Robust + Lever-Arm.
- **Cách đọc & nhận xét (điểm ăn tiền nhất trong báo cáo):**
  - Nhìn `S3_tunnel`: cột `A1` và `A3` tụt xuống sâu so với `A0` và `A2` → **chứng minh Bias là chìa khóa trị mất GPS**.
  - Nhìn `S4_outliers`: cột `A2` và `A3` tụt xuống sâu so với `A0` và `A1` → **chứng minh Robust Kernel là chìa khóa trị outlier**.
  - Nhìn `S2_consumer` và toàn cục: cột `A3 (Full Advanced)` luôn **thấp nhất và ổn định nhất trên mọi kịch bản**.

---

## Phần 3: Quy trình đánh giá 4 bước cho báo cáo & bảo vệ

1. **Bước 1 — Sanity Check (`S1_figure8_ideal`):** Kiểm tra `RMSE_H < 0.3 m`, `RMSE góc < 0.1°`, bias ước lượng $\approx 0$ → khẳng định code không có lỗi hệ tọa độ hay dấu đạo hàm.
2. **Bước 2 — Đánh giá kịch bản chuẩn (`S2_figure8_consumer`):** Báo cáo đầy đủ bộ chỉ số (RMSE ngang, 3D, Outage, Vận tốc, Roll/Pitch/Yaw, Bias RMSE, `3σ Coverage`, Runtime) kèm 4 hình vẽ.
3. **Bước 3 — Stress-Test & Ablation (`S3_tunnel`, `S4_outliers`, bảng `ablation.csv` + `ablation.png`):** Chỉ rõ từng cải tiến cứu kịch bản nào và mức giảm sai số (%) tương ứng.
4. **Bước 4 — So sánh chéo với 2 nhóm còn lại (EKF / UKF):** Dùng chung hàm `evaluate_est(folder, estCsv)` chấm trên cùng bộ dataset `S1`–`S4` để lập bảng so sánh công bằng (nhấn mạnh lợi thế của Factor Graph trong đoạn `Outage` của `S3_tunnel` và khả năng kháng outlier của `S4_outliers`).
