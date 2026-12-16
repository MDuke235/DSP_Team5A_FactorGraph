function t3_make_report(R, outDir)
% =========================================================================
%  TASK 3.2 / 3.3 - TỰ SINH BÁO CÁO MARKDOWN (số liệu điền sẵn từ kết quả chạy)
%  Cách chạy:  t3_make_report(R)  ->  results_task3/task3_report.md
%  Phần "Nguyên nhân" chỉ là GỢI Ý: hãy tự kiểm tra bằng hình rồi sửa lại.
% =========================================================================
if nargin < 2 || isempty(outDir), outDir = 'results_task3'; end
fid = fopen(fullfile(outDir, 'task3_report.md'), 'w');
P = @(varargin) fprintf(fid, varargin{:});
P('# Task 3 - Baseline fg_simple trên dữ liệu Advanced\n\n');
P('_File này do `t3_make_report.m` sinh tự động; số liệu lấy từ `baseline_results.mat`._\n\n');
P('## 3.1 Bảng tổng hợp (RMSE, mét)\n\n');
P('| Kịch bản | Chỉ GPS (ngang) | Baseline ngang | Baseline dọc | Baseline 3D | Lúc mất GPS | Yaw RMSE [độ] | Thời gian chạy [s] |\n|---|---|---|---|---|---|---|---|\n');
for i = 1:numel(R)
  m = R{i}.m;
  P('| %s | %.2f | %.2f | %.2f | %.2f | %s | %.2f | %.1f |\n', R{i}.name, m.rmseH_gpsOnly, m.rmseH, m.rmseU, m.rmse3D, nanstr(m.rmseH_out), m.rmseAtt(3), m.runtime);
end
P('\n## 3.2 Điểm vỡ đo được\n\n');
for i = 1:numel(R)
  m = R{i}.m; P('### %s\n\n', R{i}.name);
  P('- Baseline ngang %.2f m so với chỉ GPS %.2f m (tỉ lệ %.1f lần); sai số dọc %.2f m; yaw %.2f độ.\n', m.rmseH, m.rmseH_gpsOnly, m.rmseH/max(m.rmseH_gpsOnly,eps), m.rmseU, m.rmseAtt(3));
  if m.outLen > 0
    P('- Mất GPS %.0f s: RMSE ngang %.2f m, lớn nhất %.2f m, tốc độ tăng sai số ~%.2f m/s (so: trôi do bias acc ~0.5·b·T² ≈ %.1f m).\n', m.outLen, m.rmseH_out, m.maxH_out, m.driftRate, m.predDrift);
  end
  if m.nOutlier > 0
    P('- %d nút dính outlier: sai số ngang TB %.2f m so với %.2f m ở nút bình thường (gấp %.1f lần).\n', m.nOutlier, m.eH_outlier, m.eH_normal, m.eH_outlier/max(m.eH_normal,eps));
  end
  if m.altRange > 5
    P('- Quỹ đạo đổi độ cao %.0f m: sai số dọc %.2f m, ngang %.2f m.\n', m.altRange, m.rmseU, m.rmseH);
  end
  P('- Hình: `%s_baseline_failure.png`\n\n', R{i}.name);
end
P('## 3.3 Danh sách vấn đề cần Advanced giải quyết (điền/chỉnh tay sau khi xem hình)\n\n');
P('| # | Điểm vỡ (kèm số) | Nguyên nhân gợi ý | Giải pháp (Task 4) |\n|---|---|---|---|\n');
P('| 1 | Sai số lớn kể cả lúc CÓ GPS: RMSE Baseline >> chỉ GPS, yaw trôi dần (xem hình roll/pitch/yaw) | Baseline bỏ bias IMU: bias gyro làm yaw trôi tuyến tính, bias acc làm vị trí/độ cao trôi bậc 2 | Ước lượng bias động (random walk) + IMU Preintegration |\n');
P('| 2 | Mất GPS: sai số ngang tăng ~m/s (mục 3.2) | Không có GPS để kìm bias -> tích phân IMU trôi | Bias động + Preintegration, mô hình IMU đầy đủ |\n');
P('| 3 | Outlier: so sánh sai số nút outlier với nút thường (mục 3.2). Nếu tỉ lệ ~1 thì ghi rõ: outlier bị sai số bias lấn át, chưa là điểm vỡ chính | GPS factor bình phương tối thiểu, mọi mẫu trọng số như nhau | Robust kernel (Huber/Cauchy) + gating Mahalanobis |\n');
P('| 4 | Sai số dọc (độ cao) và tư thế lớn, kịch bản đổi độ cao | Không bù lever-arm, nhiễu GPS tương quan thời gian, bias | Bù lever-arm, mô hình nhiễu tương quan, SO(3) |\n');
P('| 5 | (bổ sung theo kết quả thật) | | |\n');
fclose(fid);
fprintf('Đã ghi %s\n', fullfile(outDir, 'task3_report.md'));
end

function s = nanstr(x)
if isnan(x), s = '-'; else, s = sprintf('%.2f', x); end
end
