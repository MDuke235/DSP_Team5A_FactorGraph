function tbl = run_ablation(rootDir)
% =========================================================================
%  ABLATION STUDY: BÓC TÁCH ĐÓNG GÓP CỦA TỪNG CẢI TIẾN (A0 -> A3)
% =========================================================================
%   A0_Baseline : estimateBias=false, robust='none',   useLeverArm=false
%   A1_Bias     : estimateBias=true,  robust='none',   useLeverArm=false
%   A2_Robust   : estimateBias=false, robust='cauchy', useLeverArm=false
%   A3_FullAdv  : estimateBias=true,  robust='cauchy', useLeverArm=true
%
%  Xuất kết quả: results/ablation.csv và results/ablation.png
% =========================================================================
if nargin < 1, rootDir = 'datasets_advanced'; end
if ~exist('results', 'dir'), mkdir('results'); end

% Tự động tìm mọi thư mục kịch bản hợp lệ (có imu.csv và gps.csv) trong rootDir
entries = dir(rootDir);
scenarios = {};
for i = 1:numel(entries)
  if entries(i).isdir && ~strcmp(entries(i).name, '.') && ~strcmp(entries(i).name, '..')
    cand = fullfile(rootDir, entries(i).name);
    if exist(fullfile(cand, 'imu.csv'), 'file') && exist(fullfile(cand, 'gps.csv'), 'file')
      scenarios{end+1} = entries(i).name; %#ok<AGROW>
    end
  end
end
if isempty(scenarios)
  error('Không tìm thấy thư mục dataset hợp lệ nào trong: %s', rootDir);
end

configs = { ...
  'A0_Baseline', struct('estimateBias',false, 'robustKernel','none',   'useLeverArm',false); ...
  'A1_Bias',     struct('estimateBias',true,  'robustKernel','none',   'useLeverArm',false); ...
  'A2_Robust',   struct('estimateBias',false, 'robustKernel','cauchy', 'useLeverArm',false); ...
  'A3_FullAdv',  struct('estimateBias',true,  'robustKernel','cauchy', 'useLeverArm',true)  ...
};

nS = numel(scenarios);
nC = size(configs, 1);
rmseMat = nan(nS, nC);
outMat  = nan(nS, nC);

fid = fopen(fullfile('results', 'ablation.csv'), 'w');
fprintf(fid, 'scenario,config,rmse_horiz_m,rmse_3d_m,rmse_outage_m,rmse_vel_ms,rmse_yaw_deg,cov3sigma_pct,runtime_s\n');

fprintf('\n==================== ABLATION STUDY (A0 -> A3) ====================\n');
fprintf('%-21s %-12s %9s %9s %9s %8s %7s\n', ...
        'Kịch bản', 'Cấu hình', 'RMSE_H', 'RMSE_3D', 'Outage', 'Cov3s%', 'Time');
fprintf('%s\n', repmat('-', 1, 82));

tbl = struct([]);
idx = 0;
for s = 1:nS
  folder = fullfile(rootDir, scenarios{s});
  if ~exist(folder, 'dir')
    warning('Không thấy %s — hãy chạy generate_advanced_suite trước!', folder);
    continue;
  end
  for c = 1:nC
    cfgName = configs{c, 1};
    o = fg_options(configs{c, 2});
    o.makePlots   = strcmp(cfgName, 'A3_FullAdv');
    o.saveOutputs = strcmp(cfgName, 'A3_FullAdv');
    o.verbose     = false;
    o.saveTag     = scenarios{s};
    o.plotDir     = 'results';

    res = fg_advanced(folder, o);
    rmseMat(s, c) = res.rmse.fg(1);
    outMat(s, c)  = res.rmseOutageFG;

    fprintf('%-21s %-12s %9.3f %9.3f %9.3f %8.1f %7.2f\n', ...
            scenarios{s}, cfgName, res.rmse.fg(1), res.rmse.fg(2), ...
            res.rmseOutageFG, res.cov3Sigma, res.runtime);
    fprintf(fid, '%s,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.3f\n', ...
            scenarios{s}, cfgName, res.rmse.fg(1), res.rmse.fg(2), ...
            res.rmseOutageFG, res.rmseVel, res.rmseAttDeg(3), res.cov3Sigma, res.runtime);

    idx = idx + 1;
    tbl(idx).scenario = scenarios{s};
    tbl(idx).config   = cfgName;
    tbl(idx).rmseH    = res.rmse.fg(1);
    tbl(idx).outage   = res.rmseOutageFG;
    tbl(idx).cov3s    = res.cov3Sigma;
  end
  fprintf('%s\n', repmat('-', 1, 82));
end
fclose(fid);

% Vẽ biểu đồ cột so sánh Ablation
try
  f = figure('Name', 'Ablation Study', 'Position', [80 80 1050 480]);
  bar(rmseMat);
  grid on;
  set(gca, 'XTick', 1:nS, 'XTickLabel', strrep(scenarios, '_', '\_'));
  ylabel('RMSE vị trí ngang [m]');
  title('Ablation Study: A0 (Baseline) vs A1 (+Bias) vs A2 (+Robust) vs A3 (Full Advanced)');
  legend({'A0: Baseline', 'A1: +Bias', 'A2: +Robust', 'A3: Full Advanced'}, 'Location', 'northwest');
  drawnow;
  print(f, fullfile('results', 'ablation.png'), '-dpng', '-r150');
  close(f);
catch err
  warning('Không vẽ được ablation.png: %s', err.message);
end
fprintf('==> Đã lưu trọn bộ ablation.csv, ablation.png và 16 ảnh S1..S4 vào results/\n');
end
