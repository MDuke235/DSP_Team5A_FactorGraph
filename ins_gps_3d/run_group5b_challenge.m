%% =========================================================================
%  THỬ NGHIỆM THUẬT TOÁN TEAM-5A TRÊN BỘ DỮ LIỆU CHALLENGE CỦA NHÓM 5B
% =========================================================================
%  Chạy từ thư mục ins_gps_3d/:
%    >> run_group5b_challenge
%
%  So sánh thuật toán fg_fusion.m (đã nâng cấp đọc được định dạng CSV +
%  metadata.json của nhóm 5B và tự bù gps_time_offset_s) trên 4 kịch bản
%  challenge trong ../data/tests/group5b/:
%    1) nominal_3d     2) gps_outage     3) gps_outliers     4) full_challenge
%
%  Chạy 2 chế độ:
%    - Fair-Prior : dùng trạng thái đầu từ gt(1,:) giống giao thức chấm điểm
%                   của nhóm 5B (advanced_factor_graph.py) để so công bằng.
%    - Blind-Init : KHÔNG đọc ground_truth.csv khi giải (x0 = []).
% =========================================================================
clear; clc; close all;

root5b = fullfile('..', 'data', 'tests', 'group5b');
scen5b = {'nominal_3d', 'gps_outage', 'gps_outliers', 'full_challenge'};
ref5b  = [0.672, 1.667, 1.186, 4.987];   % Pos 3D RMSE công bố trong artifacts của nhóm 5B
if ~exist('results', 'dir'), mkdir('results'); end

nS = numel(scen5b);
rmse3_fair  = zeros(nS,1);  max3_fair  = zeros(nS,1);  rmseH_fair = zeros(nS,1);  out3_fair = nan(nS,1);
rmse3_blind = zeros(nS,1);  max3_blind = zeros(nS,1);  rmseH_blind = zeros(nS,1);
rmse3_gps   = zeros(nS,1);  tSolve_s   = zeros(nS,1);

fprintf('=================================================================================================\n');
fprintf('  TEAM-5A (fg_fusion.m) ON GROUP-5B CHALLENGE DATASETS\n');
fprintf('=================================================================================================\n');
fprintf('%-15s | %8s | %11s | %11s | %11s | %11s | %7s\n', ...
  'Scenario', '5B RMSE', '5A Fair 3D', '5A Fair H', '5A Fair Max', '5A Blind 3D', 'Time(s)');
fprintf('-------------------------------------------------------------------------------------------------\n');

for s = 1:nS
  d  = fullfile(root5b, scen5b{s});
  fI = fullfile(d, 'imu.csv');
  fG = fullfile(d, 'gps.csv');
  fC = fullfile(d, 'metadata.json');
  G  = dlmread(fullfile(d, 'ground_truth.csv'), ',', 1, 0);
  M  = dlmread(fG, ',', 1, 0);
  cfg = jsondecode(fileread(fC));

  % Sai số Raw GPS tham chiếu theo nearest ground truth
  idxG = zeros(size(M,1), 1);
  tOff = 0;
  if isfield(cfg, 'gps_time_offset_s'), tOff = cfg.gps_time_offset_s; end
  for i = 1:size(M,1)
    [~, idxG(i)] = min(abs(G(:,1) - (M(i,1) - tOff)));
  end
  eGps = M(:,2:4) - G(idxG, 2:4);
  rmse3_gps(s) = sqrt(mean(sum(eGps.^2, 2)));

  % Xây dựng x0 từ ground_truth(1,:) để đối chiếu công bằng với code nhóm 5B
  % (Nếu custom_equation có cột v/eul = 0 thì suy vận tốc đầu từ sai phân vị trí)
  v0 = G(1,5:7)';
  eul0 = G(1,8:10);
  if norm(v0) < 1e-6 && norm(G(2,2:4) - G(1,2:4)) > 1e-4
    v0 = ((G(2,2:4) - G(1,2:4)) / (G(2,1) - G(1,1)))';
    eul0 = [0, -atan2(v0(3), hypot(v0(1), v0(2))), atan2(v0(2), v0(1))];
  end
  x0 = struct('R', Frames.euler2rotm(eul0(1), eul0(2), eul0(3)), 'p', G(1,2:4)', 'v', v0);

  % 1) Fair-Prior
  tic;
  estF = fg_fusion(fI, fG, fC, struct('x0', x0, 'outFile', fullfile(d, 'est_team5a.csv')));
  tSolve_s(s) = toc;
  eF = estF.p - G(:,2:4);
  e3F = sqrt(sum(eF.^2, 2));
  eHF = sqrt(sum(eF(:,1:2).^2, 2));
  rmse3_fair(s) = sqrt(mean(e3F.^2));
  max3_fair(s)  = max(e3F);
  rmseH_fair(s) = sqrt(mean(eHF.^2));

  if isfield(cfg, 'gps_outages') && ~isempty(cfg.gps_outages)
    outWin = cfg.gps_outages;
    if iscell(outWin), outWin = cell2mat(outWin); end
    if size(outWin,2) ~= 2, outWin = reshape(outWin, [], 2); end
    maskOut = false(size(G,1), 1);
    for w = 1:size(outWin,1)
      maskOut = maskOut | (G(:,1) >= outWin(w,1) & G(:,1) <= outWin(w,2));
    end
    if any(maskOut), out3_fair(s) = sqrt(mean(e3F(maskOut).^2)); end
  end

  % 2) Blind-Init (không đọc ground truth)
  estB = fg_fusion(fI, fG, fC, struct());
  eB = estB.p - G(:,2:4);
  e3B = sqrt(sum(eB.^2, 2));
  eHB = sqrt(sum(eB(:,1:2).^2, 2));
  rmse3_blind(s) = sqrt(mean(e3B.^2));
  max3_blind(s)  = max(e3B);
  rmseH_blind(s) = sqrt(mean(eHB.^2));

  fprintf('%-15s | %7.3fm | %10.3fm | %10.3fm | %10.3fm | %10.3fm | %6.2fs\n', ...
    scen5b{s}, ref5b(s), rmse3_fair(s), rmseH_fair(s), max3_fair(s), rmse3_blind(s), tSolve_s(s));
end
fprintf('=================================================================================================\n');

fid = fopen(fullfile('results', 'group5b_benchmark.csv'), 'w');
fprintf(fid, 'scenario,raw_gps_rmse3,group5b_rmse3,team5a_fair_rmse3,team5a_fair_rmseH,team5a_fair_max3,team5a_fair_outage3,team5a_blind_rmse3,team5a_blind_max3,solve_sec\n');
for s = 1:nS
  fprintf(fid, '%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f\n', ...
    scen5b{s}, rmse3_gps(s), ref5b(s), rmse3_fair(s), rmseH_fair(s), max3_fair(s), out3_fair(s), rmse3_blind(s), max3_blind(s), tSolve_s(s));
end
fclose(fid);
fprintf('Da luu bang ket qua vao ins_gps_3d/results/group5b_benchmark.csv\n');
