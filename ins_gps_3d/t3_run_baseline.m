function R = t3_run_baseline(dataRoot, outDir, doCheck)
% =========================================================================
%  TASK 3.1 - CHẠY BASELINE fg_simple TRÊN TOÀN BỘ DATA ADVANCED
% =========================================================================
%  Cách chạy (Current Folder = ins_gps_3d):
%    R = t3_run_baseline;                       % mặc định: ../data/advanced
%    R = t3_run_baseline('../data/advanced');
%  Tự tìm MỌI thư mục con có dataset.mat -> Task 2 thêm kịch bản mới
%  (S5, S6...) thì không phải sửa code ở đây.
%  KHÔNG sửa fg_simple.m: Baseline phải giữ nguyên để so với Advanced công bằng.
%  Trả về R (cell, mỗi phần tử 1 kịch bản), đồng thời lưu results_task3/baseline_results.mat
%  và results_task3/task3_summary.csv
% =========================================================================
if nargin < 1 || isempty(dataRoot), dataRoot = fullfile('..', 'data', 'advanced'); end
if nargin < 2 || isempty(outDir),   outDir   = 'results_task3'; end
if nargin < 3, doCheck = true; end
if ~exist(outDir, 'dir'), mkdir(outDir); end

d = dir(dataRoot); names = {};
for i = 1:numel(d)
  if d(i).isdir && d(i).name(1) ~= '.' && exist(fullfile(dataRoot, d(i).name, 'dataset.mat'), 'file')
    names{end+1} = d(i).name; %#ok<AGROW>
  end
end
names = sort(names);
if isempty(names), error('Không thấy dataset.mat nào trong %s', dataRoot); end
fprintf('Tìm thấy %d kịch bản: %s\n', numel(names), strjoin(names, ', '));

R = cell(numel(names), 1);
for i = 1:numel(names)
  folder = fullfile(dataRoot, names{i});
  S = load(fullfile(folder, 'dataset.mat'), 'traj', 'imu', 'gps', 'cfg');
  if doCheck
    try, check_dataset(S.traj, S.imu, S.gps, S.cfg);
    catch err, warning('check_dataset lỗi ở %s: %s', names{i}, err.message); end
  end
  tic;
  res = fg_simple(folder, struct('makePlots', false, 'verbose', false));
  tRun = toc;
  R{i} = t3_metrics(names{i}, res, S, tRun);
  fprintf('  [%d/%d] %-22s RMSE ngang FG = %7.2f m | GPS = %5.2f m | %.1f s\n', ...
          i, numel(names), names{i}, R{i}.m.rmseH, R{i}.m.rmseH_gpsOnly, tRun);
end

save(fullfile(outDir, 'baseline_results.mat'), 'R');
t3_write_csv(R, fullfile(outDir, 'task3_summary.csv'));
t3_print_table(R);
end

% -------------------------------------------------------------------------
function r = t3_metrics(name, res, S, tRun)
traj = S.traj; gps = S.gps; cfg = S.cfg; imu = S.imu;
tN = res.t(:);  p = res.X.p;  v = res.X.v;  eul = res.eul;
pT  = interp1(traj.t, traj.pos, tN);
vT  = interp1(traj.t, traj.vel, tN);
eT  = interp1(traj.t, unwrap(traj.eul), tN);
e   = p - pT;
eH  = hypot(e(:,1), e(:,2));
eAtt = mod(eul - eT + pi, 2*pi) - pi;               % [rad]

out = reshape(cfg.gps.outages, [], 2);
inOut = false(size(tN));
for j = 1:size(out,1), inOut = inOut | (tN >= out(j,1) & tN <= out(j,2)); end

isOut = false(size(tN));                              % nút có GPS outlier
if isfield(gps, 'isOutlier') && any(gps.isOutlier)
  for q = find(gps.isOutlier(:))'
    [dd, k] = min(abs(tN - gps.t(q)));
    if dd < 0.5, isOut(k) = true; end
  end
end

rms = @(x) sqrt(mean(x.^2));
m.rmseH     = rms(eH);
m.rmse3D    = rms(sqrt(sum(e.^2, 2)));
m.rmseU     = rms(e(:,3));
m.maxH      = max(eH);
m.rmseH_gpsOnly = res.rmse.gps(1);
m.rmseH_imuOnly = res.rmse.imu(1);
m.rmseH_withGPS = rms(eH(~inOut));
m.rmseVel   = sqrt(mean(sum((v - vT).^2, 2)));
m.rmseAtt   = rad2deg(rms(eAtt));                     % [roll pitch yaw] độ
m.maxAtt    = rad2deg(max(abs(eAtt)));
m.runtime   = tRun;
m.altRange  = max(traj.pos(:,3)) - min(traj.pos(:,3));

m.rmseH_out = NaN; m.maxH_out = NaN; m.driftRate = NaN; m.outLen = 0; m.predDrift = NaN;
if any(inOut)
  m.rmseH_out = rms(eH(inOut));  m.maxH_out = max(eH(inOut));
  c = polyfit(tN(inOut), eH(inOut), 1);  m.driftRate = c(1);          % [m/s]
  m.outLen = sum(out(:,2) - out(:,1));
  tt = traj.t >= out(1,1) & traj.t <= out(1,2);
  bA = sqrt(sum(mean(imu.bias_acc(tt,:), 1).^2));
  m.predDrift = 0.5 * bA * (out(1,2) - out(1,1))^2;  % bậc độ lớn: 0.5*b*T^2
end
m.nOutlier = sum(isOut);
m.eH_outlier = NaN; m.eH_normal = NaN;
if any(isOut)
  m.eH_outlier = mean(eH(isOut));  m.eH_normal = mean(eH(~isOut & ~inOut));
end

r.name = name; r.m = m; r.t = tN; r.p = p; r.pT = pT; r.e = e; r.eH = eH;
r.eAtt = rad2deg(eAtt); r.inOut = inOut; r.isOut = isOut; r.outages = out;
r.gpsE = gps.enu; r.gpsT = gps.t; r.gpsIsOut = gps.isOutlier;
r.sigmaOutlier = cfg.gps.outlierProb;
end

% -------------------------------------------------------------------------
function t3_print_table(R)
fprintf('\n=========== TASK 3.1 - BASELINE TRÊN DATA ADVANCED ===========\n');
fprintf('%-22s %8s %8s %8s %9s %9s %8s\n', 'Kịch bản', 'GPS', 'FG ngang', 'FG dọc', 'FG 3D', 'Lúc mất', 'Yaw[độ]');
for i = 1:numel(R)
  m = R{i}.m;
  fprintf('%-22s %8.2f %8.2f %8.2f %9.2f %9.2f %8.2f\n', R{i}.name, m.rmseH_gpsOnly, ...
          m.rmseH, m.rmseU, m.rmse3D, m.rmseH_out, m.rmseAtt(3));
end
fprintf('(đơn vị m; "Lúc mất" = NaN nếu kịch bản không mất GPS)\n');
end

function t3_write_csv(R, fname)
fid = fopen(fname, 'w');
fprintf(fid, ['scenario,rmseH_gpsOnly,rmseH_imuOnly,rmseH_fg,rmseU_fg,rmse3D_fg,maxH_fg,' ...
  'rmseH_withGPS,rmseH_outage,maxH_outage,driftRate_mps,predDrift_m,eH_outlierNodes,eH_normalNodes,' ...
  'rmseVel,rmseRoll_deg,rmsePitch_deg,rmseYaw_deg,altRange_m,runtime_s\n']);
for i = 1:numel(R)
  m = R{i}.m;
  fprintf(fid, '%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f\n', ...
    R{i}.name, m.rmseH_gpsOnly, m.rmseH_imuOnly, m.rmseH, m.rmseU, m.rmse3D, m.maxH, m.rmseH_withGPS, ...
    m.rmseH_out, m.maxH_out, m.driftRate, m.predDrift, m.eH_outlier, m.eH_normal, m.rmseVel, ...
    m.rmseAtt, m.altRange, m.runtime);
end
fclose(fid);
end
