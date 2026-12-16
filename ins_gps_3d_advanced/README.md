# Thuật toán Factor Graph 3D Advanced (`ins_gps_3d_advanced`)

Thư mục này **chỉ chứa code thuật toán Factor Graph 3D Advanced** (không chứa phần sinh dữ liệu) để chạy trực tiếp lên bộ dataset do người khác trong nhóm cung cấp.

## Danh sách file
- `fg_advanced.m`: Bộ giải Factor Graph 3D Advanced trên $SO(3)$ gồm 4 cải tiến cốt lõi:
  1. **Bias IMU động (15 ẩn/nút):** $(R, p, v, b_a, b_g)$ + Preintegration có trừ bias & 5 Jacobian theo bias + Bias Random-Walk + khởi tạo $b_g$ từ đoạn đứng yên đầu.
  2. **Robust Kernel IRLS:** 3 vòng LM đầu chạy **Huber** → chuyển sang **Cauchy** chống GPS outlier.
  3. **Bù Lever-Arm:** $p_k + R_k \ell_{\text{arm}}$ trong GPS Position factor.
  4. **Biên tin cậy $3\sigma$:** tính $P = (J^\top J)^{-1}$ tại nghiệm cuối & tỷ lệ phủ `3σ Coverage`.
- `fg_options.m`: Cấu hình siêu tham số & công tắc bật/tắt từng cải tiến.
- `run_ablation.m`: Chạy tự động 4 cấu hình Ablation (`A0 Baseline` → `A1 +Bias` → `A2 +Robust` → `A3 Full Advanced`) trên thư mục dataset bất kỳ.
- `evaluate_est.m`: Hàm chấm điểm chuẩn chung cho mọi file `*_estimate.csv` (10 cột).
- `Frames.m`, `ins_integrate.m`: 2 tiện ích cơ bản (hệ tọa độ LLA↔ENU, $SO(3)$, tích phân IMU đối chiếu).

## Cách chạy trên MATLAB Online

Chỉ cần trỏ đường dẫn tới thư mục dataset (chứa `imu.csv`, `gps.csv`, `ground_truth.csv`, `dataset.mat`):

```matlab
cd ins_gps_3d_advanced

% 1) Chạy 1 kịch bản cụ thể
res = fg_advanced('duong/dan/toi/S2_figure8_consumer');

% 2) Chạy Ablation (A0 -> A3) trên toàn bộ thư mục chứa các kịch bản S1..S5
run_ablation('duong/dan/toi/thu_muc_datasets');

% 3) Chấm điểm 1 file estimate.csv bất kỳ
m = evaluate_est('duong/dan/toi/S2_figure8_consumer', 'duong/dan/toi/fg_advanced_estimate.csv');
```
