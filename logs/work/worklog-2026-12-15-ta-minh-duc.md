# Work log — 2026-12-15

- Person: Tạ Minh Đức (20233839)
- Duration: ~2 giờ
- Objective: Hoàn thiện phần Task 2 (Thiết kế & kiểm định bộ dữ liệu Advanced 3D `S1–S4`) và cập nhật thông tin nhóm.

## What was tried

1. Tra cứu datasheet thực tế và bổ sung nguồn tham chiếu vào `ins_gps_3d/imu_params.m` (giữ nguyên toàn bộ thông số số học để đồng bộ với bộ dữ liệu `data/advanced/S1..S4` đã xác minh):
   - `consumer`: tham chiếu InvenSense MPU-6050 (`acc noiseDensity = 400 ug/sqrt(Hz)`, `gyro noiseDensity = 0.005 dps/sqrt(Hz)`).
   - `tactical`: tham chiếu cấp công nghiệp/tactical ADIS16490 / STIM300.
2. Tăng cường hàm kiểm định `ins_gps_3d/check_dataset.m` với các bước kiểm tra tự động mới mà không làm đổi cấu trúc struct đầu ra:
   - `[0a]`: kiểm tra không có `NaN`/`Inf` trong `traj`, `imu`, `gps`.
   - `[0b]`: kiểm tra đúng kích thước `N x 3` / `M x 3` và chu kỳ lấy mẫu IMU đồng đều.
   - `[5b]`: kiểm tra không có mẫu GPS nào lọt vào khoảng mất sóng (`cfg.gps.outages`).
   - `[5c]`: kiểm tra biên độ lệch ngang của outlier khớp dải cấu hình `[outlierMin, outlierMax]`.
3. Hoàn thiện tài liệu đặc tả bộ dữ liệu tại `data/advanced/README.md` và cập nhật thông tin phân công cá nhân trong `GROUP_INFO.md`.
4. Kiểm tra toàn bộ file CSV hiện có trong `data/advanced/S1..S4/`.

## Results

- Toàn bộ 4 kịch bản `S1..S4` (seed `2026`) đều có `12,001` mẫu IMU (`100 Hz`), `0` giá trị `NaN`/`Inf`:
  - `S1_figure8_ideal`: `121` mẫu GPS, `0` outlier, không mất sóng.
  - `S2_figure8_consumer`: `105` mẫu GPS, `4` outlier (`3.8%`, lệch ngang `17.3–31.1 m`), trống sóng `39–56 s`.
  - `S3_figure8_tunnel`: `90` mẫu GPS, `4` outlier (`4.4%`, lệch ngang `17.3–31.1 m`), trống sóng `39–71 s`.
  - `S4_figure8_outliers`: `121` mẫu GPS, `12` outlier (`9.9%`, lệch ngang `16.6–40.3 m`), không mất sóng.

### Kết quả chạy kiểm chứng trên MATLAB Online (`check_dataset` bản đầy đủ `[0a]–[5c]` đều ĐẠT)

```text
================ KIỂM TRA DATA SET: S1_figure8_ideal ================
  [0a] Không có NaN / Inf trong toàn bộ dữ liệu                           1 bool   [ĐẠT ]
  [0b] Đúng kích thước N x 3 / M x 3 và nhịp IMU đều              9.095e-15 s      [ĐẠT ]
  [1] ENU -> LLA -> ENU (sai lệch lớn nhất)                       2.867e-09 m      [ĐẠT ]
  [2] Gia tốc kế lý tưởng lúc đứng yên lệch [0 0 9.81]            2.487e-14 m/s^2  [ĐẠT ]
  [3] VÒNG KÍN: IMU lý tưởng tích phân 120 s, lệch lớn nhất        0.001432 m      [ĐẠT ]
  [4] IMU lý tưởng: bỏ qua kiểm tra nhiễu
  [5] Nhiễu GPS ngang: đo 1.67 m / đặt 1.80 m                        0.9276 lần    [ĐẠT ]
     Số mẫu GPS: 121, outlier: 0, mất sóng: 0 s
  [5b] Không có mẫu GPS lọt vào khoảng mất sóng                           0 mẫu    [ĐẠT ]
=====================================================================

================ KIỂM TRA DATA SET: S2_figure8_consumer ================
  [0a] Không có NaN / Inf trong toàn bộ dữ liệu                           1 bool   [ĐẠT ]
  [0b] Đúng kích thước N x 3 / M x 3 và nhịp IMU đều              9.095e-15 s      [ĐẠT ]
  [1] ENU -> LLA -> ENU (sai lệch lớn nhất)                       2.829e-09 m      [ĐẠT ]
  [2] Gia tốc kế lý tưởng lúc đứng yên lệch [0 0 9.81]            2.487e-14 m/s^2  [ĐẠT ]
  [3] VÒNG KÍN: IMU lý tưởng tích phân 120 s, lệch lớn nhất        0.001432 m      [ĐẠT ]
  [4a] Nhiễu acc: đo 0.0391 / đặt 0.0392                             0.9971 lần    [ĐẠT ]
  [4b] Nhiễu gyro: đo 0.00087 / đặt 0.00087                           1.002 lần    [ĐẠT ]
     Bias acc x,y ước lượng lúc đứng yên: [0.0602 -0.0131]  (đặt: [0.1472 -0.0981]) m/s^2
     (Khác nhau là bình thường: lệch trục làm một phần trọng lực 9.81 lọt sang x, y)
  [5] Nhiễu GPS ngang: đo 1.67 m / đặt 1.80 m                        0.9285 lần    [ĐẠT ]
     Số mẫu GPS: 105, outlier: 4, mất sóng: 15 s
  [5b] Không có mẫu GPS lọt vào khoảng mất sóng                           0 mẫu    [ĐẠT ]
  [5c] Biên độ 4 outlier khớp dải [15, 40] m                           31.1 m      [ĐẠT ]
=====================================================================

================ KIỂM TRA DATA SET: S3_figure8_tunnel ================
  [0a] Không có NaN / Inf trong toàn bộ dữ liệu                           1 bool   [ĐẠT ]
  [0b] Đúng kích thước N x 3 / M x 3 và nhịp IMU đều              9.095e-15 s      [ĐẠT ]
  [1] ENU -> LLA -> ENU (sai lệch lớn nhất)                       3.302e-09 m      [ĐẠT ]
  [2] Gia tốc kế lý tưởng lúc đứng yên lệch [0 0 9.81]            2.487e-14 m/s^2  [ĐẠT ]
  [3] VÒNG KÍN: IMU lý tưởng tích phân 120 s, lệch lớn nhất        0.001432 m      [ĐẠT ]
  [4a] Nhiễu acc: đo 0.0391 / đặt 0.0392                             0.9971 lần    [ĐẠT ]
  [4b] Nhiễu gyro: đo 0.00087 / đặt 0.00087                           1.002 lần    [ĐẠT ]
     Bias acc x,y ước lượng lúc đứng yên: [0.0602 -0.0131]  (đặt: [0.1472 -0.0981]) m/s^2
     (Khác nhau là bình thường: lệch trục làm một phần trọng lực 9.81 lọt sang x, y)
  [5] Nhiễu GPS ngang: đo 1.69 m / đặt 1.80 m                          0.94 lần    [ĐẠT ]
     Số mẫu GPS: 90, outlier: 4, mất sóng: 30 s
  [5b] Không có mẫu GPS lọt vào khoảng mất sóng                           0 mẫu    [ĐẠT ]
  [5c] Biên độ 4 outlier khớp dải [15, 40] m                           31.1 m      [ĐẠT ]
=====================================================================

================ KIỂM TRA DATA SET: S4_figure8_outliers ================
  [0a] Không có NaN / Inf trong toàn bộ dữ liệu                           1 bool   [ĐẠT ]
  [0b] Đúng kích thước N x 3 / M x 3 và nhịp IMU đều              9.095e-15 s      [ĐẠT ]
  [1] ENU -> LLA -> ENU (sai lệch lớn nhất)                       2.834e-09 m      [ĐẠT ]
  [2] Gia tốc kế lý tưởng lúc đứng yên lệch [0 0 9.81]            2.487e-14 m/s^2  [ĐẠT ]
  [3] VÒNG KÍN: IMU lý tưởng tích phân 120 s, lệch lớn nhất        0.001432 m      [ĐẠT ]
  [4a] Nhiễu acc: đo 0.0391 / đặt 0.0392                             0.9971 lần    [ĐẠT ]
  [4b] Nhiễu gyro: đo 0.00087 / đặt 0.00087                           1.002 lần    [ĐẠT ]
     Bias acc x,y ước lượng lúc đứng yên: [0.0602 -0.0131]  (đặt: [0.1472 -0.0981]) m/s^2
     (Khác nhau là bình thường: lệch trục làm một phần trọng lực 9.81 lọt sang x, y)
  [5] Nhiễu GPS ngang: đo 1.67 m / đặt 1.80 m                        0.9261 lần    [ĐẠT ]
     Số mẫu GPS: 121, outlier: 12, mất sóng: 0 s
  [5b] Không có mẫu GPS lọt vào khoảng mất sóng                           0 mẫu    [ĐẠT ]
  [5c] Biên độ 12 outlier khớp dải [15, 40] m                         40.28 m      [ĐẠT ]
=====================================================================
```

## Problems or errors

- Máy cá nhân chỉ dùng **MATLAB Online**; đã chạy kiểm chứng trực tiếp bản `check_dataset.m` mới nhất trên `dataset.mat` của cả 4 kịch bản `S1–S4`, toàn bộ các tiêu chí `[0a]–[5c]` đều đạt (`[ĐẠT ]`).
- Lưu ý đã biết từ `README.md`: không chạy `generate_group_data` để tránh ghi đè bộ dữ liệu `data/advanced/` hiện có vì MATLAB có thể sinh chuỗi ngẫu nhiên khác.

## Next decision

- Tạo Pull Request từ `duc-develop` vào `main` trên GitHub.
- Bàn giao bộ dữ liệu `data/advanced/S1..S4` cho người làm Task 3 (chạy Baseline phân tích điểm vỡ) và ôn kỹ bản pitch Task 2.
- Nhắc các thành viên còn lại điền phần phụ trách và GitHub username vào `GROUP_INFO.md`.
