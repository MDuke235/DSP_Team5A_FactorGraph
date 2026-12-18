%% =========================================================================
%  CHẠY PHẦN CỦA NHÓM (chạy file này)
%  =========================================================================
%  1) Sinh 4 kịch bản nếu chưa có (generate_group_data.m, seed riêng của nhóm)
%  2) Chạy baseline fg_simple, rồi thêm lần lượt từng cải tiến (ablation)
%  3) Chạy bản cuối: đủ 5 cải tiến và KHÔNG dùng ground truth để khởi tạo
%  4) In bảng, ghi results/ablation.csv, vẽ hình vào results/
%
%  Từ "+ Bias" đến "+ Nhiễu tương quan" dùng chung trạng thái đầu với baseline
%  (lấy từ ground truth) để so sánh công bằng. Cột cuối thì tự khởi tạo.
% =========================================================================
clear; clc; close all;

scen = {'S1_figure8_ideal', 'S2_figure8_consumer', ...
        'S3_figure8_tunnel', 'S4_figure8_outliers'};
root = fullfile('..', 'data', 'advanced');    % data của nhóm, tính từ thư mục ins_gps_3d
if ~exist(fullfile(root, scen{4}, 'dataset.mat'), 'file')
  generate_group_data;
end
if ~exist('results', 'dir'), mkdir('results'); end

names = {'Baseline', '+ Bias', '+ Vận tốc GPS', '+ Lever arm', ...
         '+ Cauchy', '+ Nhiễu tương quan', 'Bản cuối (tự khởi tạo)'};
%        bias vel lever robust corr
flags = [  1   0    0     0     0;
           1   1    0     0     0;
           1   1    1     0     0;
           1   1    1     1     0;
           1   1    1     1     1;
           1   1    1     1     1 ];
nV = numel(names);  nS = numel(scen);
rmseH = zeros(nV,nS);  rmse3 = zeros(nV,nS);  maxH = zeros(nV,nS);  outH = zeros(nV,nS);

for s = 1:nS
  d   = fullfile(root, scen{s});
  fI  = fullfile(d, 'imu.csv');  fG = fullfile(d, 'gps.csv');  fC = fullfile(d, 'config.json');
  G   = dlmread(fullfile(d, 'ground_truth.csv'), ',', 1, 0);
  e0  = deg2rad(G(1,8:10));
  x0  = struct('R', Frames.euler2rotm(e0(1), e0(2), e0(3)), 'p', G(1,2:4)', 'v', G(1,5:7)');

  b   = fg_simple(d, struct('makePlots', false, 'verbose', false));
  rB  = evaluate_est(d, b.t, b.X.p, b.X.v, b.eul);
  R   = rB;
  for i = 1:nV
    if i > 1
      o = struct();
      o.useBias   = flags(i-1,1) == 1;  o.useVel    = flags(i-1,2) == 1;
      o.useLever  = flags(i-1,3) == 1;  o.useRobust = flags(i-1,4) == 1;
      o.useCorr   = flags(i-1,5) == 1;
      if i < nV, o.x0 = x0; else, o.outFile = fullfile(d, 'est.csv'); end
      est = fg_fusion(fI, fG, fC, o);
      k   = est.node.idx;                  % chấm tại các nút 1 Hz, như baseline
      R   = evaluate_est(d, est.t(k), est.p(k,:), est.v(k,:), est.eul(k,:));
    end
    rmseH(i,s) = R.rmseH;  rmse3(i,s) = R.rmse3D;  maxH(i,s) = R.maxH;  outH(i,s) = R.rmseOutH;
    fprintf('%-22s %-24s ngang %7.3f | 3D %7.3f | max %7.3f | mất GPS %7.3f m\n', ...
            scen{s}, names{i}, R.rmseH, R.rmse3D, R.maxH, R.rmseOutH);
  end
  fprintf('   Bản cuối: vận tốc %.3f m/s | roll %.2f, pitch %.2f, yaw %.2f độ\n', R.rmseVel, R.rmseAtt);
  plot_fusion(d, est, b, R, rB, fullfile('results', scen{s}));
  close all;
end

%% ---------- Bảng tổng hợp ----------
fprintf('\n============= RMSE VỊ TRÍ NGANG (m) =============\n%-24s', '');
for s = 1:nS, fprintf('%9s', scen{s}(1:2)); end
fprintf('%14s%14s\n', 'S2 mất GPS', 'S3 mất GPS');
for i = 1:nV
  fprintf('%-24s', names{i});
  fprintf('%9.2f', rmseH(i,:));
  fprintf('%14.2f%14.2f\n', outH(i,2), outH(i,3));
end

fid = fopen(fullfile('results', 'ablation.csv'), 'w');
fprintf(fid, 'kich_ban,phuong_phap,rmse_ngang_m,rmse_3d_m,max_ngang_m,rmse_ngang_mat_gps_m\n');
for s = 1:nS
  for i = 1:nV
    fprintf(fid, '%s,%s,%.4f,%.4f,%.4f,%.4f\n', scen{s}, names{i}, ...
            rmseH(i,s), rmse3(i,s), maxH(i,s), outH(i,s));
  end
end
fclose(fid);

%% ---------- Hình ablation ----------
h = figure('Name', 'Ablation', 'Position', [60 60 1000 450]);
st = {'k.-', 'r.-', 'm.-', 'b.-'};
for s = 1:nS
  semilogy(1:nV, rmseH(:,s), st{s}, 'LineWidth', 1.5, 'MarkerSize', 16);  hold on;
end
grid on;
xticks(1:nV);
xticklabels({'Baseline', '+Bias', '+Vận tốc', '+Lever', '+Cauchy', '+Tương quan', 'Bản cuối'});
ylabel('RMSE ngang [m], thang log');
title('Sai số vị trí khi thêm lần lượt từng cải tiến');
legend({'S1 lý tưởng', 'S2 chính', 'S3 mất GPS 30 s', 'S4 nhiều outlier'});
saveas(h, fullfile('results', 'ablation.png'));
