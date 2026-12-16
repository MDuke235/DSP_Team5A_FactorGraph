function res = fg_advanced(folder, opts)
% =========================================================================
%  FACTOR GRAPH 3D ADVANCED: INS/GPS FUSION TRÊN SO(3) (CROSS-TEAM READY)
% =========================================================================
%  4 cải tiến cốt lõi + khả năng chịu dữ liệu thử thách từ các nhóm khác:
%    1) Ước lượng Bias IMU động (15 ẩn/nút) + Preintegration 5 Jacobian
%       + Bias Random-Walk + tự phát hiện đoạn đứng yên (Auto-Static / ZUPT)
%    2) Robust Kernel IRLS: Huber rộng pha dựng khung (chống burst outlier)
%       -> Huber warmup -> Cauchy / DCS (ngưỡng chuẩn 3D chi2(3))
%    3) Bù lệch ăng-ten GPS (Lever-Arm: p_k + R_k * l_arm)
%    4) Tính hiệp phương sai biên P = (J'*J)^-1 vẽ biên 3-sigma
%    5) Đọc dữ liệu phòng thủ: hỗ trợ thiếu dataset.mat, chế độ Blind Test
%       (không có ground_truth.csv), tần số IMU/GPS bất kỳ & rớt gói GPS.
% =========================================================================
tStart = tic;
if nargin < 1, folder = fullfile('datasets_test', 'S2_figure8_consumer'); end
if nargin < 2, opts = fg_options(); else, opts = fg_options(opts); end
g = [0; 0; -9.81];

%% ========== 1) ĐỌC DỮ LIỆU PHÒNG THỦ (HỖ TRỢ BLIND TEST) ==========
D   = load_input_data(folder);
cfg = D.cfg;  prm = D.prm;
tI  = D.tI;   acc = D.acc;   gyr = D.gyr;
dtI = D.dtI;  fs  = D.fs;
tG  = D.tG;   zG  = D.zG;    zV  = D.zV;
hasGT = D.hasGT;  gt = D.gt;

%% ========== 2) ĐẶT NÚT LINH HOẠT THEO MỐC GPS + CHÈN NÚT TRONG OUTAGE ==========
[nodeIdx, gpsNode, hasG] = build_nodes(tI, tG, dtI, opts.nodeRate);
K  = numel(nodeIdx);
tN = tI(nodeIdx);

%% ========== 3) TỰ PHÁT HIỆN ĐOẠN ĐỨNG YÊN (AUTO-STATIC / ZUPT) ==========
isStaticIMU = detect_static_samples(acc, gyr, fs);
isStaticNode = isStaticIMU(nodeIdx);

%% ========== 4) MA TRẬN TRỌNG SỐ (ĐỘ TIN CẬY) ==========
sAcc = max(prm.acc.noiseDensity(1),  1e-4) / sqrt(dtI);
sGyr = max(prm.gyro.noiseDensity(1), 1e-6) / sqrt(dtI);

sigGPS = max([hypot(cfg.gps.sigmaH, cfg.gps.corrSigmaH)*[1 1], ...
              hypot(cfg.gps.sigmaV, cfg.gps.corrSigmaV)], 0.05);
sigVel = max(cfg.gps.sigmaVel, 0.05) * [1 1 1];

rwA = prm.acc.randomWalk(1);   biA = prm.acc.biasInstability(1);   tauA = max(prm.acc.biasTau, 1);
rwG = prm.gyro.randomWalk(1);  biG = prm.gyro.biasInstability(1);  tauG = max(prm.gyro.biasTau, 1);
sigBaRW = max(opts.biasRWSafety * sqrt(rwA^2 + 2*biA^2/tauA), 1e-4);
sigBgRW = max(opts.biasRWSafety * sqrt(rwG^2 + 2*biG^2/tauG), 1e-5);

%% ========== 5) PRIOR & KHỞI TẠO BIAS AN TOÀN (KHÔNG LỆ THUỘC tStill) ==========
X0 = init_prior_state(D, isStaticIMU, opts);
bgPriorSig = opts.priorBiasGyrSigma;
if ~X0.usedStaticBg
  % Không có pha đứng yên đầu (tStill = 0): nới prior bg để đồ thị tự học từ chuyển động
  bgPriorSig = max(bgPriorSig, deg2rad(2.0));
end

sigPrior9 = [deg2rad([1 1 2]), 0.1*[1 1 1], 0.05*[1 1 1]];
if ~hasGT
  % Blind test: nới prior tư thế/vị trí ban đầu cho an toàn
  sigPrior9 = [deg2rad([5 5 15]), sigGPS, 0.5*[1 1 1]];
end
if opts.estimateBias
  dof = 15;
  sigPrior = [sigPrior9, opts.priorBiasAccSigma*[1 1 1], bgPriorSig*[1 1 1]];
else
  dof = 9;
  sigPrior = sigPrior9;
end

%% ========== 6) PREINTEGRATION BAN ĐẦU (CÓ TRỪ BIAS + 5 JACOBIAN) ==========
PI = cell(K-1, 1);
for k = 1:K-1
  m = nodeIdx(k):nodeIdx(k+1);
  PI{k} = preintegrate_bias(acc(m,:), gyr(m,:), dtI, X0.ba, X0.bg, sAcc, sGyr);
end

%% ========== 7) CẤU TRÚC GRAPH & GIẢI TĂNG DẦN + TOÀN CỤC ==========
fac.PI        = PI;
fac.acc       = acc;
fac.gyr       = gyr;
fac.nodeIdx   = nodeIdx;
fac.dtI       = dtI;
fac.sAcc      = sAcc;
fac.sGyr      = sGyr;
fac.g         = g;
fac.X0        = X0;
fac.dof       = dof;
fac.estBias   = opts.estimateBias;
fac.Wprior    = diag(1 ./ sigPrior);
fac.sigBaRW   = sigBaRW;
fac.sigBgRW   = sigBgRW;
fac.Wgps      = diag(1 ./ sigGPS);
fac.Wvel      = diag(1 ./ sigVel);
fac.gpsAll    = gpsNode(hasG);
fac.zAll      = zG(hasG, :);
fac.zVelAll   = zV(hasG, :);
fac.useGpsVel = opts.useGpsVel && D.hasVelCol;
fac.useZupt   = opts.useZupt;
fac.Wzupt     = (1 / max(opts.zuptSigma, 0.01)) * eye(3);
fac.staticNode = isStaticNode;
if opts.useLeverArm && isfield(cfg.gps, 'leverArm')
  fac.leverArm = cfg.gps.leverArm(:);
else
  fac.leverArm = zeros(3, 1);
end

X.R  = repmat(X0.R, [1 1 K]);
X.p  = zeros(K, 3);  X.v  = zeros(K, 3);
X.ba = repmat(X0.ba', K, 1);
X.bg = repmat(X0.bg', K, 1);
X.p(1,:) = X0.p';  X.v(1,:) = X0.v';

if opts.verbose
  fprintf('\n===== FACTOR GRAPH 3D ADVANCED (%s): %s =====\n', opts.saveTag, folder);
  fprintf('Nút: %d (%d ẩn/nút = %d ẩn) | IMU=%.1f Hz | GPS=%d mẫu | Bias=%d | Robust=%s | LeverArm=%d\n', ...
          K, dof, dof*K, fs, nnz(hasG), opts.estimateBias, opts.robustKernel, opts.useLeverArm);
end

Kcur = 1;
while Kcur < K
  Knew = min(K, Kcur + opts.batch);
  for k = Kcur+1:Knew
    nPrev = node(X, k-1);
    nNext = predict_node(nPrev, fac.PI{k-1}, g);
    X = set_node(X, k, nNext);
  end
  Kcur = Knew;
  [X, fac] = lm_solve(X, fac, Kcur, opts.batchIter, opts, true);
end
[X, fac, cost, nIt, wGpsFinal] = lm_solve(X, fac, K, opts.maxIter, opts, false);

%% ========== 8) TÍNH BIÊN TIN CẬY 3-SIGMA TỪ P = (J'*J)^-1 ==========
sigmaH = nan(K, 1);
sigmaU = nan(K, 1);
if opts.computeCov
  facFull = subset_gps(fac, K);
  [~, Jfinal] = build_system(X, facFull, wGpsFinal, true);
  Hfinal = Jfinal' * Jfinal;
  Hreg = full(Hfinal + 1e-9*speye(size(Hfinal, 1)));
  if rcond(Hreg) > 1e-15
    Pcov = inv(Hreg);
  else
    Pcov = pinv(Hreg);
  end
  for k = 1:K
    idxP = dof*(k-1) + (4:6);
    sigmaH(k) = sqrt(max(0, Pcov(idxP(1), idxP(1)) + Pcov(idxP(2), idxP(2))));
    sigmaU(k) = sqrt(max(0, Pcov(idxP(3), idxP(3))));
  end
end

runtime = toc(tStart);
eulFG = zeros(K, 3);
for k = 1:K, eulFG(k,:) = Frames.rotm2euler(X.R(:,:,k)); end

if opts.verbose
  fprintf('Hội tụ sau %d vòng cuối | Chi phí F = %.2f | Thời gian: %.2f s\n', nIt, cost, runtime);
end

%% ========== 9) CHẤM ĐIỂM (NẾU CÓ GROUND TRUTH) & ĐÓNG GÓI ==========
res.t       = tN;
res.X       = X;
res.eul     = eulFG;
res.sigmaH  = sigmaH;
res.sigmaU  = sigmaU;
res.wGps    = wGpsFinal;
res.opts    = opts;
res.runtime = runtime;
res.nIter   = nIt;
res.cost    = cost;

nav = ins_integrate(tI, acc, gyr, X0.p', X0.v', X0.R);
inOut = false(K, 1);
if isfield(cfg.gps, 'outages') && ~isempty(cfg.gps.outages)
  for j = 1:size(cfg.gps.outages, 1)
    inOut = inOut | (tN >= cfg.gps.outages(j,1) & tN <= cfg.gps.outages(j,2));
  end
end

if hasGT
  pT   = interp1(gt.t, gt.p, tN, 'linear', 'extrap');
  vT   = interp1(gt.t, gt.v, tN, 'linear', 'extrap');
  eulT = interp1(gt.t, unwrap(gt.eul), tN, 'linear', 'extrap');
  pG_T = interp1(gt.t, gt.p, tG, 'linear', 'extrap');

  eFG  = X.p - pT;
  eGPS = zG - pG_T;
  eIMU = nav.pos(nodeIdx, :) - pT;
  eAtt = mod(eulFG - eulT + pi, 2*pi) - pi;

  rmsH = @(e) sqrt(mean(sum(e(:,1:2).^2, 2)));
  rms3 = @(e) sqrt(mean(sum(e.^2, 2)));
  mxH  = @(e) max(sqrt(sum(e(:,1:2).^2, 2)));

  eHoriz = sqrt(sum(eFG(:,1:2).^2, 2));
  cov3Sigma = NaN;
  if opts.computeCov, cov3Sigma = 100 * mean(eHoriz <= 3*sigmaH); end

  if D.hasBiasTrue
    baTrue    = D.baTrue(nodeIdx, :);
    bgTrue    = D.bgTrue(nodeIdx, :);
    rmseBa    = rms3(X.ba - baTrue);
    rmseBgDeg = rad2deg(rms3(X.bg - bgTrue));
  else
    baTrue = nan(K, 3); bgTrue = nan(K, 3);
    rmseBa = NaN; rmseBgDeg = NaN;
  end

  res.rmse.gps     = [rmsH(eGPS), rms3(eGPS), mxH(eGPS)];
  res.rmse.imu     = [rmsH(eIMU), rms3(eIMU), mxH(eIMU)];
  res.rmse.fg      = [rmsH(eFG),  rms3(eFG),  mxH(eFG)];
  res.rmseGpsOn    = rmsH(eFG(~inOut, :));
  res.rmseOutageFG = NaN;
  if any(inOut), res.rmseOutageFG = rmsH(eFG(inOut, :)); end
  res.rmseVel      = rms3(X.v - vT);
  res.rmseAttDeg   = rad2deg(sqrt(mean(eAtt.^2, 1)));
  res.rmseBa       = rmseBa;
  res.rmseBgDeg    = rmseBgDeg;
  res.cov3Sigma    = cov3Sigma;

  if opts.verbose
    fprintf('\n------------------- KẾT QUẢ 3D ADVANCED (mét) -------------------\n');
    fprintf('%-22s %12s %12s %12s\n', 'Phương pháp', 'RMSE ngang', 'RMSE 3D', 'Max ngang');
    fprintf('%-22s %12.3f %12.3f %12.3f\n', 'Chỉ GPS',     res.rmse.gps);
    fprintf('%-22s %12.3f %12.3f %12.3f\n', 'Chỉ IMU',     res.rmse.imu);
    fprintf('%-22s %12.3f %12.3f %12.3f\n', 'FG Advanced', res.rmse.fg);
    if ~isnan(res.rmseOutageFG)
      fprintf('RMSE ngang lúc có GPS: %.3f m | Trong đoạn mất GPS: %.3f m\n', ...
              res.rmseGpsOn, res.rmseOutageFG);
    end
    fprintf('Vận tốc RMSE: %.3f m/s | Góc (R, P, Y): %.2f, %.2f, %.2f độ\n', ...
            res.rmseVel, res.rmseAttDeg);
    fprintf('Bias RMSE: ba = %.4f m/s^2 (%.2f mg) | bg = %.4f độ/s | 3-sigma cov: %.1f%%\n', ...
            res.rmseBa, res.rmseBa/9.81*1e3, res.rmseBgDeg, res.cov3Sigma);
    fprintf('-----------------------------------------------------------------\n');
  end
end

%% ========== 10) LƯU CSV & VẼ HÌNH ==========
if opts.saveOutputs
  csvPath = fullfile(folder, [opts.saveTag '_estimate.csv']);
  fid = fopen(csvPath, 'w');
  fprintf(fid, 't,pE,pN,pU,vE,vN,vU,roll_deg,pitch_deg,yaw_deg\n');
  fprintf(fid, [repmat('%.6f,', 1, 9) '%.6f\n'], [tN, X.p, X.v, rad2deg(eulFG)]');
  fclose(fid);
end

if opts.makePlots && hasGT
  pDir = opts.plotDir;
  if isempty(pDir), pDir = folder; end
  if ~exist(pDir, 'dir'), mkdir(pDir); end
  plot_adv_results(pDir, opts.saveTag, cfg, tN, X, eulFG, gt, nodeIdx, ...
                   tG, zG, nav, eFG, eGPS, inOut, sigmaH, baTrue, bgTrue);
end
end

% =========================================================================
%  BỘ ĐỌC DỮ LIỆU PHÒNG THỦ (HỖ TRỢ DATASET NHÓM KHÁC & BLIND TEST)
% =========================================================================
function D = load_input_data(folder)
imuM = dlmread(fullfile(folder, 'imu.csv'), ',', 1, 0);
gpsM = dlmread(fullfile(folder, 'gps.csv'), ',', 1, 0);

D.tI  = imuM(:, 1);  D.acc = imuM(:, 2:4);  D.gyr = imuM(:, 5:7);
D.dtI = median(diff(D.tI));
D.fs  = 1 / D.dtI;
D.tG  = gpsM(:, 1);

% Mặc định an toàn nếu không có dataset.mat hoặc config.json
g0 = 9.81; ug = 1e-6*g0; mg = 1e-3*g0; dps = pi/180;
cfg.lla0 = [gpsM(1,2), gpsM(1,3), gpsM(1,4)];
cfg.tStill = 5;
cfg.gps = struct('fs', 1, 'sigmaH', 1.5, 'sigmaV', 3.0, ...
                 'corrSigmaH', 1.0, 'corrSigmaV', 2.0, 'corrTau', 30, ...
                 'sigmaVel', 0.1, 'leverArm', [0 0 0], 'outages', zeros(0,2));
prm.acc  = struct('noiseDensity', [400*ug 400*ug 400*ug], 'randomWalk', [20*ug 20*ug 20*ug], ...
                  'biasInstability', [0.1*mg 0.1*mg 0.1*mg], 'biasTau', 100);
prm.gyro = struct('noiseDensity', [0.005*dps 0.005*dps 0.005*dps], 'randomWalk', [0.0005*dps 0.0005*dps 0.0005*dps], ...
                  'biasInstability', [0.003*dps 0.003*dps 0.003*dps], 'biasTau', 100);

D.hasBiasTrue = false;
D.baTrue = []; D.bgTrue = [];

% Đọc config.json nếu có
jsonPath = fullfile(folder, 'config.json');
if exist(jsonPath, 'file')
  try
    jc = jsondecode(fileread(jsonPath));
    if isfield(jc, 'lla0'), cfg.lla0 = jc.lla0(:)'; end
    if isfield(jc, 'tStill'), cfg.tStill = jc.tStill; end
    if isfield(jc, 'gps')
      gf = fieldnames(jc.gps);
      for i = 1:numel(gf), cfg.gps.(gf{i}) = jc.gps.(gf{i}); end
      if isfield(cfg.gps, 'outages') && ~isempty(cfg.gps.outages)
        if isvector(cfg.gps.outages) && numel(cfg.gps.outages) == 2
          cfg.gps.outages = reshape(cfg.gps.outages, 1, 2);
        end
      end
    end
  catch
  end
end

% Đọc dataset.mat nếu có (ưu tiên lấy thông số prm chính xác & bias thật)
matPath = fullfile(folder, 'dataset.mat');
if exist(matPath, 'file')
  S = load(matPath);
  if isfield(S, 'cfg'), cfg = S.cfg; end
  if isfield(S, 'imu')
    if isfield(S.imu, 'prm'), prm = S.imu.prm; end
    if isfield(S.imu, 'bias_acc') && isfield(S.imu, 'bias_gyro')
      D.hasBiasTrue = true;
      D.baTrue = S.imu.bias_acc;
      D.bgTrue = S.imu.bias_gyro;
    end
  end
end

D.cfg = cfg;
D.prm = prm;

% Đọc vị trí GPS (ưu tiên LLA -> ENU; nếu đã có cột ENU 5:7 vẫn khớp)
D.zG = Frames.lla2enu(gpsM(:, 2:4), cfg.lla0);
D.hasVelCol = size(gpsM, 2) >= 10;
if D.hasVelCol, D.zV = gpsM(:, 8:10); else, D.zV = zeros(size(D.zG)); end

% Đọc ground_truth.csv nếu có (Blind Test vẫn chạy bình thường nếu không có!)
gtPath = fullfile(folder, 'ground_truth.csv');
D.hasGT = exist(gtPath, 'file') == 2;
if D.hasGT
  gtM = dlmread(gtPath, ',', 1, 0);
  D.gt.t = gtM(:,1); D.gt.p = gtM(:,2:4); D.gt.v = gtM(:,5:7); D.gt.eul = deg2rad(gtM(:,8:10));
else
  D.gt = struct();
end
end

% =========================================================================
%  ĐẶT NÚT LINH HOẠT (HỖ TRỢ MỌI TẦN SỐ GPS & RỚT GÓI NGẪU NHIÊN)
% =========================================================================
function [nodeIdx, gpsNode, hasG] = build_nodes(tI, tG, dtI, minRate)
N = numel(tI);
maxGapIdx = max(1, round(1 / (minRate * dtI)));

% Ánh xạ từng mốc GPS về chỉ số IMU gần nhất
gpsImuIdx = zeros(numel(tG), 1);
for i = 1:numel(tG)
  [~, idx] = min(abs(tI - tG(i)));
  gpsImuIdx(i) = idx;
end

% Gộp điểm đầu, điểm cuối, toàn bộ mốc GPS, và chèn nút phụ nếu khoảng trống > 1/minRate
anchors = unique([1; gpsImuIdx; N]);
nodeIdx = anchors(1);
for i = 2:numel(anchors)
  a0 = anchors(i-1); a1 = anchors(i);
  gap = a1 - a0;
  if gap > maxGapIdx
    nSub = ceil(gap / maxGapIdx);
    extra = round(linspace(a0, a1, nSub + 1))';
    nodeIdx = [nodeIdx; extra(2:end)]; %#ok<AGROW>
  elseif gap > 0
    nodeIdx = [nodeIdx; a1]; %#ok<AGROW>
  end
end
nodeIdx = unique(nodeIdx);

gpsNode = zeros(numel(tG), 1);
for i = 1:numel(tG)
  [d, k] = min(abs(nodeIdx - gpsImuIdx(i)));
  if d <= 1, gpsNode(i) = k; end
end
hasG = gpsNode > 0;
end

% =========================================================================
%  TỰ PHÁT HIỆN ĐOẠN ĐỨNG YÊN (AUTO-STATIC DETECTOR)
% =========================================================================
function isStatic = detect_static_samples(acc, gyr, fs)
N = size(acc, 1);
win = max(10, round(0.5 * fs));
isStatic = false(N, 1);
for k = 1:N
  i0 = max(1, k - floor(win/2));
  i1 = min(N, k + floor(win/2));
  sA = norm(std(acc(i0:i1, :), 0, 1));
  sG = norm(std(gyr(i0:i1, :), 0, 1));
  aMag = abs(norm(mean(acc(i0:i1, :), 1)) - 9.81);
  if sA < 0.15 && sG < 0.025 && aMag < 0.6
    isStatic(k) = true;
  end
end
end

function X0 = init_prior_state(D, isStaticIMU, opts)
X0.ba = zeros(3, 1);
X0.bg = zeros(3, 1);
X0.usedStaticBg = false;

if D.hasGT
  X0.R = Frames.euler2rotm(D.gt.eul(1,1), D.gt.eul(1,2), D.gt.eul(1,3));
  X0.p = D.gt.p(1,:)';
  X0.v = D.gt.v(1,:)';
else
  % Blind test: lấy vị trí từ GPS đầu, roll/pitch từ gia tốc kế trọng lực
  X0.p = D.zG(1,:)';
  X0.v = D.zV(1,:)';
  a0 = mean(D.acc(1:min(20, size(D.acc,1)), :), 1);
  roll0  = atan2(a0(2), a0(3));
  pitch0 = -atan2(a0(1), hypot(a0(2), a0(3)));
  yaw0   = 0;
  if size(D.zG, 1) >= 2 && norm(D.zG(2,1:2) - D.zG(1,1:2)) > 1.0
    dxy = D.zG(2,1:2) - D.zG(1,1:2);
    yaw0 = atan2(dxy(2), dxy(1));
  end
  X0.R = Frames.euler2rotm(roll0, pitch0, yaw0);
end

% Chỉ khởi tạo bg nếu các mẫu đầu THỰC SỰ đứng yên (an toàn cả khi tStill = 0)
if opts.estimateBias && opts.initBiasFromStill
  firstMove = find(~isStaticIMU, 1, 'first');
  if isempty(firstMove), nStill = numel(isStaticIMU); else, nStill = firstMove - 1; end
  if nStill >= max(20, round(0.5 * D.fs))
    X0.bg = mean(D.gyr(1:nStill, :), 1)';
    X0.usedStaticBg = true;
  end
end
end

% =========================================================================
%  PREINTEGRATION CÓ BIAS + 5 JACOBIAN THEO BIAS (FORSTER 2017)
% =========================================================================
function P = preintegrate_bias(acc, gyr, dt, ba0, bg0, sA, sG)
dR = eye(3); dv = zeros(3,1); dp = zeros(3,1);
J_R_bg = zeros(3); J_v_ba = zeros(3); J_v_bg = zeros(3);
J_p_ba = zeros(3); J_p_bg = zeros(3);
C  = zeros(9);
Qn = diag([sG^2*[1 1 1], sA^2*[1 1 1]]);

for m = 1:size(acc, 1) - 1
  w0 = gyr(m,:)'   - bg0;  w1 = gyr(m+1,:)' - bg0;  wm = 0.5*(w0 + w1);
  a0b = acc(m,:)'  - ba0;  a1b = acc(m+1,:)' - ba0; am = 0.5*(a0b + a1b);

  dRm  = Frames.expSO3(wm * dt);
  Jr_m = right_jacobian_SO3(wm * dt);
  SkA  = Frames.skew(am);

  J_p_ba = J_p_ba + J_v_ba*dt - 0.5*dR*dt^2;
  J_p_bg = J_p_bg + J_v_bg*dt - 0.5*dR*SkA*J_R_bg*dt^2;
  J_v_ba = J_v_ba - dR*dt;
  J_v_bg = J_v_bg - dR*SkA*J_R_bg*dt;
  J_R_bg = dRm'*J_R_bg - Jr_m*dt;

  A = eye(9); B = zeros(9, 6);
  A(1:3,1:3) = dRm';
  A(4:6,1:3) = -dR*SkA*dt;
  A(7:9,1:3) = -0.5*dR*SkA*dt^2;
  A(7:9,4:6) = eye(3)*dt;
  B(1:3,1:3) = Jr_m*dt;
  B(4:6,4:6) = dR*dt;
  B(7:9,4:6) = 0.5*dR*dt^2;
  C = A*C*A' + B*Qn*B';

  Rn = dR * dRm;
  a0 = dR * a0b;  a1 = Rn * a1b;
  dp = dp + dv*dt + (2*a0 + a1)/6*dt^2;
  dv = dv + 0.5*(a0 + a1)*dt;
  dR = Rn;
end

P.dR = dR; P.dv = dv; P.dp = dp;
P.dT = (size(acc, 1) - 1) * dt;
P.ba0 = ba0; P.bg0 = bg0;
P.J_R_bg = J_R_bg;
P.J_v_ba = J_v_ba; P.J_v_bg = J_v_bg;
P.J_p_ba = J_p_ba; P.J_p_bg = J_p_bg;
P.W = chol(inv(C + 1e-12*eye(9)));
end

function [dR, dv, dp] = correct_preint(P, ba, bg)
dba = ba - P.ba0;
dbg = bg - P.bg0;
dR  = P.dR * Frames.expSO3(P.J_R_bg * dbg);
dv  = P.dv + P.J_v_ba * dba + P.J_v_bg * dbg;
dp  = P.dp + P.J_p_ba * dba + P.J_p_bg * dbg;
end

function Jr = right_jacobian_SO3(phi)
th = norm(phi);
S  = Frames.skew(phi);
if th < 1e-5
  Jr = eye(3) - 0.5*S;
else
  Jr = eye(3) - ((1 - cos(th))/th^2)*S + ((th - sin(th))/th^3)*(S*S);
end
end

% =========================================================================
%  CÁC HÀM RESIDUAL
% =========================================================================
function r = res_prior(n, X0, W, estBias)
r9 = [Frames.logSO3(X0.R' * n.R)'; n.p - X0.p; n.v - X0.v];
if estBias, r = W * [r9; n.ba - X0.ba; n.bg - X0.bg]; else, r = W * r9; end
end

function r = res_imu(ni, nj, P, g)
T = P.dT;
[dR, dv, dp] = correct_preint(P, ni.ba, ni.bg);
rR = Frames.logSO3(dR' * ni.R' * nj.R)';
rv = ni.R' * (nj.v - ni.v - g*T) - dv;
rp = ni.R' * (nj.p - ni.p - ni.v*T - 0.5*g*T^2) - dp;
r  = P.W * [rR; rv; rp];
end

function Wb = bias_weight(fac, dT)
dT = max(dT, 1e-3);
Wb = diag([1/(fac.sigBaRW*sqrt(dT))*[1 1 1], 1/(fac.sigBgRW*sqrt(dT))*[1 1 1]]);
end

% =========================================================================
%  ROBUST KERNEL (HUBER RỘNG DỰNG KHUNG -> HUBER -> CAUCHY / DCS)
% =========================================================================
function [kName, kDelta] = pick_kernel(opts, it, isBatchPhase)
kName = lower(opts.robustKernel);
if isBatchPhase
  if strcmp(kName, 'none')
    kDelta = 1;
  else
    % Huber rộng (c=8): kéo quỹ đạo tốt sau hầm 30s, đồng thời chống burst outlier 50-100m
    kName  = 'huber';
    kDelta = opts.batchHuberDelta;
  end
  return;
end
if strcmp(kName, 'none')
  kDelta = 1;
elseif strcmp(kName, 'huber')
  kDelta = opts.huberDelta;
elseif strcmp(kName, 'cauchy')
  if it <= opts.huberWarmup, kName = 'huber'; kDelta = opts.huberDelta;
  else, kDelta = opts.cauchyDelta; end
elseif strcmp(kName, 'dcs')
  if it <= opts.huberWarmup, kName = 'huber'; kDelta = opts.huberDelta;
  else, kDelta = opts.dcsPhi; end
else
  error('robustKernel phải là none / huber / cauchy / dcs');
end
end

function w = robust_weight(u, kName, c)
switch kName
  case 'none'
    w = 1;
  case 'huber'
    if u <= c, w = 1; else, w = c / u; end
  case 'cauchy'
    w = 1 / (1 + (u/c)^2);
  case 'dcs'
    s = min(1, (2*c) / (c + u^2));
    w = s^2;
end
end

function rho = robust_rho(u, kName, c)
switch kName
  case 'none'
    rho = 0.5 * u^2;
  case 'huber'
    if u <= c, rho = 0.5 * u^2; else, rho = c * (u - 0.5*c); end
  case 'cauchy'
    rho = 0.5 * c^2 * log(1 + (u/c)^2);
  case 'dcs'
    s = min(1, (2*c) / (c + u^2));
    rho = 0.5 * (s^2 * u^2 + c * (1 - s)^2);
end
end

% =========================================================================
%  LEVENBERG-MARQUARDT + IRLS + RE-PREINTEGRATE
% =========================================================================
function [X, fac, cost, it, wGps] = lm_solve(X, fac, Kcur, maxIter, opts, isBatchPhase)
facS = subset_gps(fac, Kcur);
Xs = slice_state(X, Kcur);
lambda = opts.lambdaInit;
it = 0;
prevKernel = '';
wGps = ones(numel(facS.gpsNode), 1);
cost = inf;

for it = 1:maxIter
  if facS.estBias
    for k = 1:Kcur-1
      dba = norm(Xs.ba(k,:)' - facS.PI{k}.ba0);
      dbg = norm(Xs.bg(k,:)' - facS.PI{k}.bg0);
      if dba > opts.repreintThreshA || dbg > opts.repreintThreshG
        m = facS.nodeIdx(k):facS.nodeIdx(k+1);
        facS.PI{k} = preintegrate_bias(facS.acc(m,:), facS.gyr(m,:), facS.dtI, ...
                                       Xs.ba(k,:)', Xs.bg(k,:)', facS.sAcc, facS.sGyr);
        fac.PI{k} = facS.PI{k};
      end
    end
  end

  [kName, kDelta] = pick_kernel(opts, it, isBatchPhase);
  if ~strcmp(kName, prevKernel)
    cost = eval_robust_cost(Xs, facS, kName, kDelta);
    prevKernel = kName;
  end
  wGps = compute_gps_weights(Xs, facS, kName, kDelta);

  [r, Jac] = build_system(Xs, facS, wGps, true);
  H  = Jac' * Jac;
  gr = Jac' * r;
  D  = spdiags(max(diag(H), 1e-8), 0, size(H,1), size(H,2));
  dx = -(H + lambda * D) \ gr;

  Xn = apply_update(Xs, dx, facS.dof);
  costN = eval_robust_cost(Xn, facS, kName, kDelta);

  if costN < cost
    rel = (cost - costN) / max(cost, 1e-12);
    Xs = Xn;
    cost = costN;
    lambda = max(lambda / 3, 1e-10);
    if rel < opts.tolRel || norm(dx) < 1e-6
      if ~((strcmpi(opts.robustKernel,'cauchy') || strcmpi(opts.robustKernel,'dcs')) ...
           && ~isBatchPhase && it <= opts.huberWarmup)
        break;
      end
    end
  else
    lambda = lambda * 10;
    if lambda > 1e6, break; end
  end
end

wGps = compute_gps_weights(Xs, facS, prevKernel, kDelta);
X = assign_slice(X, Xs, Kcur);
end

function wGps = compute_gps_weights(X, fac, kName, kDelta)
nG = numel(fac.gpsNode);
wGps = ones(nG, 1);
for i = 1:nG
  k = fac.gpsNode(i);
  pAnt = X.p(k,:)' + X.R(:,:,k) * fac.leverArm;
  u = norm(fac.Wgps * (pAnt - fac.zG(i,:)'));
  wGps(i) = robust_weight(u, kName, kDelta);
end
end

function F = eval_robust_cost(X, fac, kName, kDelta)
K = size(X.p, 1);
n1 = node(X, 1);
rp0 = res_prior(n1, fac.X0, fac.Wprior, fac.estBias);
F = 0.5 * (rp0' * rp0);

for k = 1:K-1
  ni = node(X, k); nj = node(X, k+1);
  ri = res_imu(ni, nj, fac.PI{k}, fac.g);
  F = F + 0.5 * (ri' * ri);
  if fac.estBias
    Wb = bias_weight(fac, fac.PI{k}.dT);
    rb = Wb * [nj.ba - ni.ba; nj.bg - ni.bg];
    F = F + 0.5 * (rb' * rb);
  end
end

for i = 1:numel(fac.gpsNode)
  k = fac.gpsNode(i);
  pAnt = X.p(k,:)' + X.R(:,:,k) * fac.leverArm;
  u = norm(fac.Wgps * (pAnt - fac.zG(i,:)'));
  F = F + robust_rho(u, kName, kDelta);
  if fac.useGpsVel
    uv = norm(fac.Wvel * (X.v(k,:)' - fac.zVel(i,:)'));
    F = F + 0.5 * uv^2;
  end
end

if fac.useZupt
  for k = 1:K
    if fac.staticNode(k)
      rz = fac.Wzupt * X.v(k,:)';
      F = F + 0.5 * (rz' * rz);
    end
  end
end
end

% =========================================================================
%  DỰNG HỆ THƯA r VÀ J
% =========================================================================
function [r, Jac] = build_system(X, fac, wGps, needJ)
K   = size(X.p, 1);
dof = fac.dof;
nG  = numel(fac.gpsNode);
nZ  = 0; if fac.useZupt, nZ = nnz(fac.staticNode(1:K)); end
nRes = dof + 9*(K-1) + (6*(K-1))*fac.estBias + 3*nG + (3*nG)*fac.useGpsVel + 3*nZ;

r = zeros(nRes, 1);
row = 0;  e = 1e-6;
I = []; Jc = []; V = []; nz = 0;
if needJ
  cap = dof^2 + (K-1)*9*(2*dof) + (K-1)*6*12*fac.estBias + nG*18 + nG*9*fac.useGpsVel + nZ*9;
  I = zeros(cap, 1); Jc = I; V = I;
end

% 1) Prior factor
n1 = node(X, 1);
rr = res_prior(n1, fac.X0, fac.Wprior, fac.estBias);
r(1:dof) = rr;
if needJ
  Jl = fac.Wprior;
  for c = 1:3
    Jl(:,c) = (res_prior(perturb(n1, c, e), fac.X0, fac.Wprior, fac.estBias) - rr) / e;
  end
  [I, Jc, V, nz] = put(I, Jc, V, nz, Jl, 0, 0);
end
row = dof;

% 2) IMU Preintegration factor
for k = 1:K-1
  ni = node(X, k); nj = node(X, k+1); P = fac.PI{k};
  rr = res_imu(ni, nj, P, fac.g);
  r(row+(1:9)) = rr;
  if needJ
    Ji = zeros(9, dof);
    Jj = zeros(9, 9);
    for c = 1:dof
      Ji(:,c) = (res_imu(perturb(ni, c, e), nj, P, fac.g) - rr) / e;
    end
    for c = 1:9
      Jj(:,c) = (res_imu(ni, perturb(nj, c, e), P, fac.g) - rr) / e;
    end
    [I, Jc, V, nz] = put(I, Jc, V, nz, Ji, row, dof*(k-1));
    [I, Jc, V, nz] = put(I, Jc, V, nz, Jj, row, dof*k);
  end
  row = row + 9;
end

% 3) Bias Random-Walk factor (tự điều chỉnh theo khoảng thời gian dT của từng đoạn)
if fac.estBias
  for k = 1:K-1
    ni = node(X, k); nj = node(X, k+1);
    Wb = bias_weight(fac, fac.PI{k}.dT);
    r(row+(1:6)) = Wb * [nj.ba - ni.ba; nj.bg - ni.bg];
    if needJ
      [I, Jc, V, nz] = put(I, Jc, V, nz, -Wb, row, dof*(k-1) + 9);
      [I, Jc, V, nz] = put(I, Jc, V, nz,  Wb, row, dof*k     + 9);
    end
    row = row + 6;
  end
end

% 4) GPS Position factor (+ Lever-Arm + Robust IRLS)
hasLever = norm(fac.leverArm) > 0;
SkL = Frames.skew(fac.leverArm);
for i = 1:nG
  k  = fac.gpsNode(i);
  sw = sqrt(wGps(i));
  Rk = X.R(:,:,k);
  pAnt = X.p(k,:)' + Rk * fac.leverArm;
  r(row+(1:3)) = (sw * fac.Wgps) * (pAnt - fac.zG(i,:)');
  if needJ
    [I, Jc, V, nz] = put(I, Jc, V, nz, sw * fac.Wgps, row, dof*(k-1) + 3);
    if hasLever
      Jth = -(sw * fac.Wgps) * Rk * SkL;
      [I, Jc, V, nz] = put(I, Jc, V, nz, Jth, row, dof*(k-1));
    end
  end
  row = row + 3;
end

% 5) GPS Velocity factor (tùy chọn)
if fac.useGpsVel
  for i = 1:nG
    k = fac.gpsNode(i);
    r(row+(1:3)) = fac.Wvel * (X.v(k,:)' - fac.zVel(i,:)');
    if needJ
      [I, Jc, V, nz] = put(I, Jc, V, nz, fac.Wvel, row, dof*(k-1) + 6);
    end
    row = row + 3;
  end
end

% 6) ZUPT factor (tùy chọn cho Stop-and-Go)
if fac.useZupt
  for k = 1:K
    if fac.staticNode(k)
      r(row+(1:3)) = fac.Wzupt * X.v(k,:)';
      if needJ
        [I, Jc, V, nz] = put(I, Jc, V, nz, fac.Wzupt, row, dof*(k-1) + 6);
      end
      row = row + 3;
    end
  end
end

Jac = [];
if needJ, Jac = sparse(I(1:nz), Jc(1:nz), V(1:nz), nRes, dof*K); end
end

function [I, Jc, V, nz] = put(I, Jc, V, nz, B, r0, c0)
[ii, jj, vv] = find(B); n = numel(vv);
if n == 0, return; end
if nz + n > numel(I)
  grow = max(n, numel(I));
  I(end+grow) = 0; Jc(end+grow) = 0; V(end+grow) = 0;
end
I(nz+(1:n)) = r0 + ii; Jc(nz+(1:n)) = c0 + jj; V(nz+(1:n)) = vv;
nz = nz + n;
end

% =========================================================================
%  TIỆN ÍCH TRẠNG THÁI (CÓ TRỰC GIAO HÓA SO(3))
% =========================================================================
function facS = subset_gps(fac, Kcur)
facS = fac;
mask = fac.gpsAll <= Kcur;
facS.gpsNode = fac.gpsAll(mask);
facS.zG      = fac.zAll(mask, :);
facS.zVel    = fac.zVelAll(mask, :);
end

function Xs = slice_state(X, Kcur)
Xs.R = X.R(:,:,1:Kcur); Xs.p = X.p(1:Kcur,:); Xs.v = X.v(1:Kcur,:);
Xs.ba = X.ba(1:Kcur,:); Xs.bg = X.bg(1:Kcur,:);
end

function X = assign_slice(X, Xs, Kcur)
X.R(:,:,1:Kcur) = Xs.R; X.p(1:Kcur,:) = Xs.p; X.v(1:Kcur,:) = Xs.v;
X.ba(1:Kcur,:) = Xs.ba; X.bg(1:Kcur,:) = Xs.bg;
end

function n = node(X, k)
n.R = X.R(:,:,k); n.p = X.p(k,:)'; n.v = X.v(k,:)';
n.ba = X.ba(k,:)'; n.bg = X.bg(k,:)';
end

function X = set_node(X, k, n)
X.R(:,:,k) = n.R; X.p(k,:) = n.p'; X.v(k,:) = n.v';
X.ba(k,:) = n.ba'; X.bg(k,:) = n.bg';
end

function n = perturb(n, c, e)
d = zeros(15, 1); d(c) = e;
n.R  = n.R * Frames.expSO3(d(1:3));
n.p  = n.p  + d(4:6);  n.v  = n.v  + d(7:9);
n.ba = n.ba + d(10:12); n.bg = n.bg + d(13:15);
end

function X = apply_update(X, dx, dof)
K = size(X.p, 1);
d = reshape(dx, dof, K);
for k = 1:K
  Rk = X.R(:,:,k) * Frames.expSO3(d(1:3, k));
  [U, ~, V] = svd(Rk);
  Rk = U * V';
  if det(Rk) < 0, U(:,3) = -U(:,3); Rk = U * V'; end
  X.R(:,:,k) = Rk;
end
X.p = X.p + d(4:6, :)';
X.v = X.v + d(7:9, :)';
if dof == 15
  X.ba = X.ba + d(10:12, :)';
  X.bg = X.bg + d(13:15, :)';
end
end

function n = predict_node(ni, P, g)
T = P.dT;
[dR, dv, dp] = correct_preint(P, ni.ba, ni.bg);
n.R  = ni.R * dR;
n.v  = ni.v + g*T + ni.R*dv;
n.p  = ni.p + ni.v*T + 0.5*g*T^2 + ni.R*dp;
n.ba = ni.ba; n.bg = ni.bg;
end

% =========================================================================
%  VẼ 4 HÌNH KẾT QUẢ
% =========================================================================
function plot_adv_results(folder, tag, cfg, tN, X, eulFG, gt, nodeIdx, ...
                          tG, zG, nav, eFG, eGPS, inOut, sigmaH, baTrue, bgTrue)
f1 = figure('Name',[tag ' - ban do'],'Position',[40 40 950 720]); hold on; grid on; axis equal;
plot(gt.p(:,1), gt.p(:,2), 'g-', 'LineWidth', 2.5);
plot(zG(:,1), zG(:,2), 'b.', 'MarkerSize', 10);
plot(X.p(:,1), X.p(:,2), 'r.-', 'LineWidth', 1.5, 'MarkerSize', 9);
if any(inOut), plot(X.p(inOut,1), X.p(inOut,2), 'ko', 'MarkerSize', 6, 'LineWidth', 1.2); end
lim = axis;
plot(nav.pos(:,1), nav.pos(:,2), '--', 'Color', [.6 .6 .6]);
axis(lim + [-1 1 -1 1]*0.12*max(lim(2)-lim(1), lim(4)-lim(3)));
xlabel('Đông E [m]'); ylabel('Bắc N [m]');
title(sprintf('%s | RMSE ngang: GPS %.2f m, FG %.2f m', strrep(tag,'_','\_'), ...
      sqrt(mean(sum(eGPS(:,1:2).^2,2))), sqrt(mean(sum(eFG(:,1:2).^2,2)))));
L = {'Đường thật', 'GPS', 'FG Advanced'};
if any(inOut), L{end+1} = 'FG lúc mất GPS'; end
L{end+1} = 'Chỉ IMU';
legend(L, 'Location', 'northeast');

f2 = figure('Name',[tag ' - sai so'],'Position',[70 70 1000 430]); hold on; grid on;
eH = sqrt(sum(eFG(:,1:2).^2, 2));
yTop = max([5, 1.2*max(eH), 1.2*max(3*sigmaH(~isnan(sigmaH)))]);
if isfield(cfg.gps, 'outages') && ~isempty(cfg.gps.outages)
  for j = 1:size(cfg.gps.outages, 1)
    o = cfg.gps.outages(j,:);
    fill([o(1) o(2) o(2) o(1)], [0 0 yTop yTop], [.9 .9 .9], 'EdgeColor', 'none');
  end
end
plot(tG, sqrt(sum(eGPS(:,1:2).^2,2)), 'b.', 'MarkerSize', 9);
plot(tN, eH, 'r-', 'LineWidth', 1.7);
if ~all(isnan(sigmaH)), plot(tN, 3*sigmaH, 'm--', 'LineWidth', 1.4); end
ylim([0 yTop]); xlabel('t [s]'); ylabel('Sai số ngang [m]');
title('Sai số vị trí ngang & biên tin cậy 3\sigma (vùng xám = mất GPS)');
L2 = {};
if isfield(cfg.gps, 'outages') && size(cfg.gps.outages, 1) > 0, L2{end+1} = 'Mất GPS'; end
L2 = [L2, {'Chỉ GPS', 'FG Advanced'}];
if ~all(isnan(sigmaH)), L2{end+1} = 'Biên 3\sigma'; end
legend(L2, 'Location', 'northeast');

f3 = figure('Name',[tag ' - bias'],'Position',[100 100 1050 560]);
ax = {'x','y','z'};
for i = 1:3
  subplot(2,3,i); hold on; grid on;
  if ~all(isnan(baTrue(:,i))), plot(tN, baTrue(:,i)/9.81*1e3, 'k-', 'LineWidth', 1.5); end
  plot(tN, X.ba(:,i)/9.81*1e3, 'r-', 'LineWidth', 1.3);
  title(['Bias acc ' ax{i} ' [mg]']); xlabel('t [s]');
  if i == 1, legend({'Thật','Ước lượng'}); end

  subplot(2,3,3+i); hold on; grid on;
  if ~all(isnan(bgTrue(:,i))), plot(tN, rad2deg(bgTrue(:,i)), 'k-', 'LineWidth', 1.5); end
  plot(tN, rad2deg(X.bg(:,i)), 'b-', 'LineWidth', 1.3);
  title(['Bias gyro ' ax{i} ' [deg/s]']); xlabel('t [s]');
  if i == 1, legend({'Thật','Ước lượng'}); end
end

f4 = figure('Name',[tag ' - huong'],'Position',[130 130 1100 380]);
lb = {'roll','pitch','yaw'};
eulGT_N = interp1(gt.t, unwrap(gt.eul), tN, 'linear', 'extrap');
for i = 1:3
  subplot(1,3,i); hold on; grid on;
  plot(tN, rad2deg(eulGT_N(:,i)), 'k-', 'LineWidth', 1.4);
  plot(tN, rad2deg(eulFG(:,i)), 'r.');
  title([lb{i} ' [deg]']); xlabel('t [s]');
  if i == 1, legend({'Thật','FG Advanced'}); end
end

figs = [f1 f2 f3 f4];
nm   = {'_map', '_error', '_bias', '_attitude'};
for i = 1:numel(figs)
  try
    drawnow;
    print(figs(i), fullfile(folder, [tag nm{i} '.png']), '-dpng', '-r150');
    close(figs(i));
  catch err
    warning('Không lưu được %s: %s', [tag nm{i}], err.message);
  end
end
end
