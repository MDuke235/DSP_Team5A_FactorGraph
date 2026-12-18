function plot_fusion(folder, est, base, R, RB, prefix)
% =========================================================================
%  VẼ KẾT QUẢ MỘT KỊCH BẢN -> <prefix>_map.png, _error.png, _bias.png
% =========================================================================
%  est : kết quả fg_fusion     base : kết quả fg_simple
%  R, RB : kết quả evaluate_est của est (tại nút) và của baseline
G = dlmread(fullfile(folder, 'ground_truth.csv'), ',', 1, 0);
Z = dlmread(fullfile(folder, 'gps.csv'), ',', 1, 0);
C = jsondecode(fileread(fullfile(folder, 'config.json')));
w = est.node.wGPS;  tw = est.node.tGPS;
bad = w < 0.1;                                   % GPS bị coi là outlier

%% Bản đồ
h1 = figure('Name', 'Ban do', 'Position', [50 50 900 600]);  hold on;  grid on;  axis equal;
plot(G(:,2), G(:,3), 'g-', 'LineWidth', 3);
plot(Z(:,5), Z(:,6), 'b.', 'MarkerSize', 9);
plot(base.X.p(:,1), base.X.p(:,2), 'm--', 'LineWidth', 1);
plot(est.p(:,1), est.p(:,2), 'r-', 'LineWidth', 1.3);
L = {'Đường thật', 'GPS', 'Baseline', 'Bản của nhóm'};
if any(bad)
  plot(Z(bad,5), Z(bad,6), 'ko', 'MarkerSize', 8);
  L{end+1} = 'GPS bị giảm trọng số (< 0.1)';
end
xlabel('Đông E [m]');  ylabel('Bắc N [m]');  legend(L);
title(sprintf('RMSE ngang: baseline %.2f m, bản của nhóm %.2f m', RB.rmseH, R.rmseH));

%% Sai số + khoảng tin cậy
h2 = figure('Name', 'Sai so', 'Position', [80 80 1000 700]);
lb = {'E', 'N', 'U'};  tN = est.node.t;
for i = 1:3
  subplot(4,1,i);  hold on;  grid on;
  s3 = 3*est.node.sigP(:,i);
  plot(tN, s3, 'k--');  plot(tN, R.e(:,i), 'r-', 'LineWidth', 1.3);  plot(tN, -s3, 'k--');
  ylabel(['Sai số ' lb{i} ' [m]']);
  if i == 1
    legend({'±3σ do graph tự tính', 'Sai số thật'});
    title('Sai số bản của nhóm và khoảng tin cậy');
  end
end
subplot(4,1,4);  hold on;  grid on;
plot(tw, w, 'b.', 'MarkerSize', 10);  ylim([0 1.05]);
xlabel('t [s]');  ylabel('Trọng số GPS');

%% Bias
% Sai hệ số tỉ lệ nhân với trọng lực (0.5% x 9.81) trông y hệt bias trục z, nên cộng vào
% bias thật trước khi so. Lệch trục thì khác: ma trận của generator phản đối xứng, tức là
% gần như xoay cả khối IMU 0.5 độ mỗi trục, nên nó hiện ra ở sai số HƯỚNG chứ không ở bias.
p  = imu_params(C.imuGrade);
bA = G(:,15:17);
bA(:,3) = bA(:,3) + 9.81*p.acc.scaleFactor(3);
bG = G(:,18:20);
h3 = figure('Name', 'Bias', 'Position', [110 110 1100 600]);
ax = {'x', 'y', 'z'};
for i = 1:3
  subplot(2,3,i);  hold on;  grid on;
  plot(G(:,1), bA(:,i), 'k-', 'LineWidth', 1.4);  plot(tN, est.node.X.ba(i,:), 'r.-');
  title(['Bias gia tốc kế ' ax{i} ' [m/s^2]']);
  if i == 1, legend({'Tương đương (thật)', 'Ước lượng'}); end
  subplot(2,3,3+i);  hold on;  grid on;
  plot(G(:,1), rad2deg(bG(:,i)), 'k-', 'LineWidth', 1.4);
  plot(tN, rad2deg(est.node.X.bg(i,:)), 'r.-');
  title(['Bias con quay ' ax{i} ' [độ/s]']);  xlabel('t [s]');
end

saveas(h1, [prefix '_map.png']);
saveas(h2, [prefix '_error.png']);
saveas(h3, [prefix '_bias.png']);
end
