function t3_plot_failures(R, outDir)
% =========================================================================
%  TASK 3.2 - VẼ HÌNH PHÂN TÍCH ĐIỂM VỠ (mỗi kịch bản 1 hình 2x2 + 1 hình tổng hợp)
%  Cách chạy:  load results_task3/baseline_results.mat; t3_plot_failures(R)
% =========================================================================
if nargin < 2 || isempty(outDir), outDir = 'results_task3'; end
if ~exist(outDir, 'dir'), mkdir(outDir); end
for i = 1:numel(R)
  r = R{i};
  f = figure('Visible', 'off', 'Position', [50 50 1200 800]);

  subplot(2,2,1); hold on; grid on; axis equal;                    % bản đồ
  L = {};
  plot(r.pT(:,1), r.pT(:,2), 'g-', 'LineWidth', 2);                 L{end+1} = 'Thật';
  plot(r.gpsE(~r.gpsIsOut,1), r.gpsE(~r.gpsIsOut,2), 'b.', 'MarkerSize', 8); L{end+1} = 'GPS';
  if any(r.gpsIsOut)
    plot(r.gpsE(r.gpsIsOut,1), r.gpsE(r.gpsIsOut,2), 'mx', 'MarkerSize', 9, 'LineWidth', 1.5); L{end+1} = 'GPS outlier';
  end
  plot(r.p(:,1), r.p(:,2), 'r.-', 'LineWidth', 1.2);                L{end+1} = 'Baseline';
  if any(r.inOut)
    plot(r.p(r.inOut,1), r.p(r.inOut,2), 'ko', 'MarkerSize', 6);    L{end+1} = 'Baseline lúc mất GPS';
  end
  xlabel('E [m]'); ylabel('N [m]'); title('Quỹ đạo ngang');
  legend(L, 'Location', 'northeast');

  subplot(2,2,2); hold on; grid on;                                % sai số ngang
  shade(r.outages, max(r.eH)*1.1 + 1);
  plot(r.t, r.eH, 'r-', 'LineWidth', 1.5);
  if any(r.isOut), plot(r.t(r.isOut), r.eH(r.isOut), 'mo', 'MarkerSize', 7, 'LineWidth', 1.3); end
  xlabel('t [s]'); ylabel('Sai số ngang [m]'); title('Sai số ngang (xám = mất GPS, tím = nút outlier)');

  subplot(2,2,3); hold on; grid on;                                % sai số dọc
  shade(r.outages, max(abs(r.e(:,3)))*1.1 + 1);
  plot(r.t, r.e(:,3), 'r-', 'LineWidth', 1.5);
  xlabel('t [s]'); ylabel('Sai số dọc U [m]'); title('Sai số độ cao (Baseline - thật)');

  subplot(2,2,4); hold on; grid on;                                % tư thế
  plot(r.t, r.eAtt, 'LineWidth', 1.3);
  xlabel('t [s]'); ylabel('Sai số hướng [độ]'); title('Sai số roll / pitch / yaw');
  legend({'roll', 'pitch', 'yaw'}, 'Location', 'northeast');

  try, set(f, 'Name', r.name); catch, end
  drawnow;
  exportgraphics(f, fullfile(outDir, [r.name '_baseline_failure.png']), 'Resolution', 120); close(f);
end

% ---- hình tổng hợp RMSE các kịch bản ----
n = numel(R); gps = zeros(n,1); fgH = zeros(n,1); fgU = zeros(n,1); lab = cell(n,1);
for i = 1:n, gps(i) = R{i}.m.rmseH_gpsOnly; fgH(i) = R{i}.m.rmseH; fgU(i) = R{i}.m.rmseU; lab{i} = strrep(R{i}.name, '_', '\_'); end
f = figure('Visible', 'off', 'Position', [60 60 1000 450]);
bar([gps fgH fgU]); grid on; set(gca, 'XTickLabel', lab, 'XTick', 1:n);
legend({'Chỉ GPS (ngang)', 'Baseline (ngang)', 'Baseline (dọc)'}, 'Location', 'northwest');
ylabel('RMSE [m]'); title('Baseline trên các kịch bản Advanced');
saveas(f, fullfile(outDir, 'task3_summary_bar.png')); close(f);
fprintf('Đã lưu hình vào %s/\n', outDir);
end

function shade(out, h)
for j = 1:size(out,1)
  fill([out(j,1) out(j,2) out(j,2) out(j,1)], [0 0 h h], [.9 .9 .9], 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
end
