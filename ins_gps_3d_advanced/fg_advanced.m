function res = fg_advanced(folder, opts)
% =========================================================================
%  FACTOR GRAPH 3D ADVANCED: INS/GPS FUSION TRÊN SO(3)
% =========================================================================
%  Nâng cấp thực dụng từ fg_simple.m với đúng 4 cải tiến cốt lõi:
%    1) Ước lượng Bias IMU động (15 ẩn/nút: R, p, v, ba, bg) + Preintegration
%       có trừ bias & 5 Jacobian cập nhật bậc 1 + Bias Random-Walk factor
%    2) Robust Kernel IRLS (3 vòng đầu Huber -> Cauchy) chống GPS outlier
%    3) Bù lệch ăng-ten GPS (Lever-Arm: p_k + R_k * l_arm)
%    4) Tính hiệp phương sai biên P = (J'*J)^-1 để vẽ biên tin cậy 3-sigma
%
%  Cách chạy:
%    res = fg_advanced('datasets_advanced/S2_figure8_consumer');
%    res = fg_advanced('datasets_advanced/S4_figure8_outliers', fg_options());
% =========================================================================
tStart = tic;
if nargin < 1, folder = fullfile('datasets_advanced', 'S2_figure8_consumer'); end
if nargin < 2, opts = fg_options(); else, opts = fg_options(opts); end
g = [0; 0; -9.81];

%% ========== 1) ĐỌC DỮ LIỆU ==========
imuM = dlmread(fullfile(folder, 'imu.csv'), ',', 1, 0);
gpsM = dlmread(fullfile(folder, 'gps.csv'), ',', 1, 0);
gtM  = dlmread(fullfile(folder, 'ground_truth.csv'), ',', 1, 0);   % chỉ để chấm điểm + prior đầu
S    = load(fullfile(folder, 'dataset.mat'), 'cfg', 'imu', 'gps');
cfg  = S.cfg;  prm = S.imu.prm;

tI  = imuM(:,1);  acc = imuM(:,2:4);  gyr = imuM(:,5:7);
fs  = round(1/median(diff(tI)));  dtI = 1/fs;
tG  = gpsM(:,1);
zG  = Frames.lla2enu(gpsM(:,2:4), cfg.lla0);
hasVelCol = size(gpsM, 2) >= 10;
if hasVelCol, zV = gpsM(:,8:10); else, zV = zeros(size(zG)); end

gt.t = gtM(:,1); gt.p = gtM(:,2:4); gt.v = gtM(:,5:7); gt.eul = deg2rad(gtM(:,8:10));

%% ========== 2) CHỌN NÚT: MỖI GIÂY 1 NÚT ==========
step    = round(fs/opts.nodeRate);
nodeIdx = (1:step:numel(tI))';
K       = numel(nodeIdx);
tN      = tI(nodeIdx);

gpsNode = zeros(numel(tG),1);
for i = 1:numel(tG)
  [d, k] = min(abs(tN - tG(i)));
  if d < 0.5*dtI, gpsNode(i) = k; end
end
hasG = gpsNode > 0;

%% ========== 3) MA TRẬN TRỌNG SỐ (ĐỘ TIN CẬY) ==========
sAcc = max(prm.acc.noiseDensity(1),  1e-4) / sqrt(dtI);
sGyr = max(prm.gyro.noiseDensity(1), 1e-6) / sqrt(dtI);

% Gộp nhiễu trắng + nhiễu tương quan GPS vào sigma hiệu dụng
sigGPS = max([hypot(cfg.gps.sigmaH, cfg.gps.corrSigmaH)*[1 1], ...
              hypot(cfg.gps.sigmaV, cfg.gps.corrSigmaV)], 0.05);
sigVel = max(cfg.gps.sigmaVel, 0.05) * [1 1 1];

% Độ mềm Bias Random-Walk quy đổi từ randomWalk + biasInstability
rwA = prm.acc.randomWalk(1);   biA = prm.acc.biasInstability(1);   tauA = max(prm.acc.biasTau, 1);
rwG = prm.gyro.randomWalk(1);  biG = prm.gyro.biasInstability(1);  tauG = max(prm.gyro.biasTau, 1);
sigBaRW = max(opts.biasRWSafety * sqrt(rwA^2 + 2*biA^2/tauA), 1e-4);
sigBgRW = max(opts.biasRWSafety * sqrt(rwG^2 + 2*biG^2/tauG), 1e-5);
dTnode  = 1 / opts.nodeRate;

sigPrior9 = [deg2rad([1 1 2]), 0.1*[1 1 1], 0.05*[1 1 1]];
if opts.estimateBias
  dof = 15;
  sigPrior = [sigPrior9, opts.priorBiasAccSigma*[1 1 1], opts.priorBiasGyrSigma*[1 1 1]];
else
  dof = 9;
  sigPrior = sigPrior9;
end

%% ========== 4) PRIOR & KHỞI TẠO BIAS TỪ ĐOẠN ĐỨNG YÊN ==========
X0.R = Frames.euler2rotm(gt.eul(1,1), gt.eul(1,2), gt.eul(1,3));
X0.p = gt.p(1,:)';  X0.v = gt.v(1,:)';
X0.ba = zeros(3,1); X0.bg = zeros(3,1);

if opts.estimateBias && opts.initBiasFromStill && isfield(cfg, 'tStill') && cfg.tStill > 0.5
  stillMask = (tI <= cfg.tStill);
  if nnz(stillMask) >= 20
    X0.bg = mean(gyr(stillMask, :), 1)';    % chỉ dùng số đo con quay lúc xe đứng yên
  end
end

%% ========== 5) PREINTEGRATION BAN ĐẦU (CÓ TRỪ BIAS + 5 JACOBIAN) ==========
PI = cell(K-1, 1);
for k = 1:K-1
  m = nodeIdx(k):nodeIdx(k+1);
  PI{k} = preintegrate_bias(acc(m,:), gyr(m,:), dtI, X0.ba, X0.bg, sAcc, sGyr);
end

%% ========== 6) CẤU TRÚC GRAPH & GIẢI TĂNG DẦN + TOÀN CỤC ==========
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
fac.Wbias     = diag([1/(sigBaRW*sqrt(dTnode))*[1 1 1], 1/(sigBgRW*sqrt(dTnode))*[1 1 1]]);
fac.Wgps      = diag(1 ./ sigGPS);
fac.Wvel      = diag(1 ./ sigVel);
fac.gpsAll    = gpsNode(hasG);
fac.zAll      = zG(hasG, :);
fac.zVelAll   = zV(hasG, :);
fac.useGpsVel = opts.useGpsVel && hasVelCol;
if opts.useLeverArm && isfield(cfg.gps, 'leverArm')
  fac.leverArm = cfg.gps.leverArm(:);
else
  fac.leverArm = zeros(3,1);
end

X.R  = repmat(X0.R, [1 1 K]);
X.p  = zeros(K, 3);  X.v  = zeros(K, 3);
X.ba = repmat(X0.ba', K, 1);
X.bg = repmat(X0.bg', K, 1);
X.p(1,:) = X0.p';  X.v(1,:) = X0.v';

if opts.verbose
  fprintf('\n===== FACTOR GRAPH 3D ADVANCED (%s): %s =====\n', opts.saveTag, folder);
  fprintf('Nút: %d (%d ẩn/nút = %d ẩn) | Bias=%d | Robust=%s | LeverArm=%d | GpsVel=%d\n', ...
          K, dof, dof*K, opts.estimateBias, opts.robustKernel, opts.useLeverArm, fac.useGpsVel);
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

%% ========== 7) TÍNH BIÊN TIN CẬY 3-SIGMA TỪ P = (J'*J)^-1 ==========
sigmaH = nan(K, 1);
sigmaU = nan(K, 1);
if opts.computeCov
  facFull = subset_gps(fac, K);
  [~, Jfinal] = build_system(X, facFull, wGpsFinal, true);
  Hfinal = Jfinal' * Jfinal;
  Pcov = inv(full(Hfinal + 1e-12*speye(size(Hfinal,1))));
  for k = 1:K
    idxP = dof*(k-1) + (4:6);
    sigmaH(k) = sqrt(max(0, Pcov(idxP(1), idxP(1)) + Pcov(idxP(2), idxP(2))));
    sigmaU(k) = sqrt(max(0, Pcov(idxP(3), idxP(3))));
  end
end

runtime = toc(tStart);
if opts.verbose
  fprintf('Hội tụ sau %d vòng cuối | Chi phí F = %.2f | Thời gian: %.2f s\n', nIt, cost, runtime);
end

%% ========== 8) CHẤM ĐIỂM & ĐÓNG GÓI KẾT QUẢ ==========
pT   = gt.p(nodeIdx, :);
eFG  = X.p - pT;
eGPS = zG - gt.p(round(tG*fs)+1, :);
nav  = ins_integrate(tI, acc, gyr, X0.p', X0.v', X0.R);
eIMU = nav.pos(nodeIdx, :) - pT;

rmsH = @(e) sqrt(mean(sum(e(:,1:2).^2, 2)));
rms3 = @(e) sqrt(mean(sum(e.^2, 2)));
mxH  = @(e) max(sqrt(sum(e(:,1:2).^2, 2)));

eulFG = zeros(K, 3);
for k = 1:K, eulFG(k,:) = Frames.rotm2euler(X.R(:,:,k)); end
eAtt = mod(eulFG - gt.eul(nodeIdx,:) + pi, 2*pi) - pi;

inOut = false(K, 1);
for j = 1:size(cfg.gps.outages, 1)
  inOut = inOut | (tN >= cfg.gps.outages(j,1) & tN <= cfg.gps.outages(j,2));
end

eHoriz = sqrt(sum(eFG(:,1:2).^2, 2));
cov3Sigma = NaN;
if opts.computeCov
  cov3Sigma = 100 * mean(eHoriz <= 3*sigmaH);
end

% Sai số ước lượng bias (nếu dataset.mat có lưu bias thật)
hasBiasTrue = isfield(S, 'imu') && isfield(S.imu, 'bias_acc') && isfield(S.imu, 'bias_gyro');
if hasBiasTrue
  baTrue    = S.imu.bias_acc(nodeIdx, :);
  bgTrue    = S.imu.bias_gyro(nodeIdx, :);
  rmseBa    = rms3(X.ba - baTrue);
  rmseBgDeg = rad2deg(rms3(X.bg - bgTrue));
else
  baTrue    = nan(K, 3);
  bgTrue    = nan(K, 3);
  rmseBa    = NaN;
  rmseBgDeg = NaN;
end

res.t             = tN;
res.X             = X;
res.eul           = eulFG;
res.sigmaH        = sigmaH;
res.sigmaU        = sigmaU;
res.wGps          = wGpsFinal;
res.opts          = opts;
res.runtime       = runtime;
res.nIter         = nIt;
res.cost          = cost;
res.rmse.gps      = [rmsH(eGPS), rms3(eGPS), mxH(eGPS)];
res.rmse.imu      = [rmsH(eIMU), rms3(eIMU), mxH(eIMU)];
res.rmse.fg       = [rmsH(eFG),  rms3(eFG),  mxH(eFG)];
res.rmseGpsOn     = rmsH(eFG(~inOut, :));
res.rmseOutageFG  = NaN;
if any(inOut), res.rmseOutageFG = rmsH(eFG(inOut, :)); end
res.rmseVel       = rms3(X.v - gt.v(nodeIdx, :));
res.rmseAttDeg    = rad2deg(sqrt(mean(eAtt.^2, 1)));
res.rmseBa        = rmseBa;
res.rmseBgDeg     = rmseBgDeg;
res.cov3Sigma     = cov3Sigma;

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

%% ========== 9) LƯU CSV & VẼ HÌNH ==========
if opts.saveOutputs
  csvPath = fullfile(folder, [opts.saveTag '_estimate.csv']);
  fid = fopen(csvPath, 'w');
  fprintf(fid, 't,pE,pN,pU,vE,vN,vU,roll_deg,pitch_deg,yaw_deg\n');
  fprintf(fid, [repmat('%.6f,', 1, 9) '%.6f\n'], [tN, X.p, X.v, rad2deg(eulFG)]');
  fclose(fid);
end

if opts.makePlots
  pDir = opts.plotDir;
  if isempty(pDir), pDir = folder; end
  if ~exist(pDir, 'dir'), mkdir(pDir); end
  plot_adv_results(pDir, opts.saveTag, cfg, tN, X, eulFG, gt, nodeIdx, ...
                   tG, zG, nav, eFG, eGPS, inOut, sigmaH, baTrue, bgTrue);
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

  % 1) Cập nhật 5 Jacobian theo bias (TRƯỚC khi cập nhật dR, dv, dp)
  J_p_ba = J_p_ba + J_v_ba*dt - 0.5*dR*dt^2;
  J_p_bg = J_p_bg + J_v_bg*dt - 0.5*dR*SkA*J_R_bg*dt^2;
  J_v_ba = J_v_ba - dR*dt;
  J_v_bg = J_v_bg - dR*SkA*J_R_bg*dt;
  J_R_bg = dRm'*J_R_bg - Jr_m*dt;

  % 2) Truyền hiệp phương sai 9x9
  A = eye(9); B = zeros(9, 6);
  A(1:3,1:3) = dRm';
  A(4:6,1:3) = -dR*SkA*dt;
  A(7:9,1:3) = -0.5*dR*SkA*dt^2;
  A(7:9,4:6) = eye(3)*dt;
  B(1:3,1:3) = Jr_m*dt;
  B(4:6,4:6) = dR*dt;
  B(7:9,4:6) = 0.5*dR*dt^2;
  C = A*C*A' + B*Qn*B';

  % 3) Cập nhật đại lượng tích phân (quy tắc hình thang)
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
if estBias
  r = W * [r9; n.ba - X0.ba; n.bg - X0.bg];
else
  r = W * r9;
end
end

function r = res_imu(ni, nj, P, g)
T = P.dT;
[dR, dv, dp] = correct_preint(P, ni.ba, ni.bg);
rR = Frames.logSO3(dR' * ni.R' * nj.R)';
rv = ni.R' * (nj.v - ni.v - g*T) - dv;
rp = ni.R' * (nj.p - ni.p - ni.v*T - 0.5*g*T^2) - dp;
r  = P.W * [rR; rv; rp];
end

function r = res_bias(ni, nj, Wb)
r = Wb * [nj.ba - ni.ba; nj.bg - ni.bg];
end

% =========================================================================
%  ROBUST KERNEL (HUBER / CAUCHY)
% =========================================================================
function [kName, kDelta] = pick_kernel(opts, it, isBatchPhase)
kName = lower(opts.robustKernel);
if isBatchPhase
  % Giai đoạn xây đồ thị tăng dần: dùng L2 để kéo quỹ đạo bám GPS sau đoạn mất sóng
  % (tránh robust kernel tưởng nhầm các điểm GPS đúng sau hầm là outlier!)
  kName  = 'none';
  kDelta = 1;
  return;
end
if strcmp(kName, 'none')
  kDelta = 1;
elseif strcmp(kName, 'huber')
  kDelta = opts.huberDelta;
elseif strcmp(kName, 'cauchy')
  if it <= opts.huberWarmup
    kName  = 'huber';
    kDelta = opts.huberDelta;
  else
    kDelta = opts.cauchyDelta;
  end
else
  error('robustKernel phải là none / huber / cauchy');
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
  % 1) Re-preintegrate nếu bias lệch vượt ngưỡng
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

  % 2) Chọn kernel (Huber warmup -> Cauchy) & tính trọng số IRLS
  [kName, kDelta] = pick_kernel(opts, it, isBatchPhase);
  if ~strcmp(kName, prevKernel)
    cost = eval_robust_cost(Xs, facS, kName, kDelta);
    prevKernel = kName;
  end
  wGps = compute_gps_weights(Xs, facS, kName, kDelta);

  % 3) Dựng hệ thưa & giải bước LM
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
      % Đừng dừng sớm nếu vẫn đang trong pha Huber warmup của Cauchy
      if ~(strcmpi(opts.robustKernel, 'cauchy') && ~isBatchPhase && it <= opts.huberWarmup)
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
    rb = res_bias(ni, nj, fac.Wbias);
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
end

% =========================================================================
%  DỰNG HỆ THƯA r VÀ J
% =========================================================================
function [r, Jac] = build_system(X, fac, wGps, needJ)
K   = size(X.p, 1);
dof = fac.dof;
nG  = numel(fac.gpsNode);
nRes = dof + 9*(K-1) + (6*(K-1))*fac.estBias + 3*nG + (3*nG)*fac.useGpsVel;

r = zeros(nRes, 1);
row = 0;  e = 1e-6;
I = []; Jc = []; V = []; nz = 0;
if needJ
  cap = dof^2 + (K-1)*9*(2*dof) + (K-1)*6*12*fac.estBias + nG*18 + nG*9*fac.useGpsVel;
  I = zeros(cap, 1); Jc = I; V = I;
end

% 1) Prior factor (giải tích / sai phân số cực nhỏ)
n1 = node(X, 1);
rr = res_prior(n1, fac.X0, fac.Wprior, fac.estBias);
r(1:dof) = rr;
if needJ
  Jl = fac.Wprior;
  % Chính xác cho phần góc bằng sai phân (3 cột đầu)
  for c = 1:3
    Jl(:,c) = (res_prior(perturb(n1, c, e), fac.X0, fac.Wprior, fac.estBias) - rr) / e;
  end
  [I, Jc, V, nz] = put(I, Jc, V, nz, Jl, 0, 0);
end
row = dof;

% 2) IMU Preintegration factor (9 chiều; sai phân số sạch, ít bug SO(3))
for k = 1:K-1
  ni = node(X, k); nj = node(X, k+1); P = fac.PI{k};
  rr = res_imu(ni, nj, P, fac.g);
  r(row+(1:9)) = rr;
  if needJ
    Ji = zeros(9, dof);
    Jj = zeros(9, 9);   % bias nút j không nằm trong IMU factor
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

% 3) Bias Random-Walk factor (6 chiều; Jacobian giải tích hằng số +-Wb)
if fac.estBias
  for k = 1:K-1
    ni = node(X, k); nj = node(X, k+1);
    r(row+(1:6)) = res_bias(ni, nj, fac.Wbias);
    if needJ
      [I, Jc, V, nz] = put(I, Jc, V, nz, -fac.Wbias, row, dof*(k-1) + 9);
      [I, Jc, V, nz] = put(I, Jc, V, nz,  fac.Wbias, row, dof*k     + 9);
    end
    row = row + 6;
  end
end

% 4) GPS Position factor (+ Lever-Arm + Robust IRLS; Jacobian giải tích)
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

% 5) GPS Velocity factor (tùy chọn phụ, L2 vì vận tốc GPS không có outlier)
if fac.useGpsVel
  for i = 1:nG
    k  = fac.gpsNode(i);
    r(row+(1:3)) = fac.Wvel * (X.v(k,:)' - fac.zVel(i,:)');
    if needJ
      [I, Jc, V, nz] = put(I, Jc, V, nz, fac.Wvel, row, dof*(k-1) + 6);
    end
    row = row + 3;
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
%  TIỆN ÍCH TRẠNG THÁI
% =========================================================================
function facS = subset_gps(fac, Kcur)
facS = fac;
mask = fac.gpsAll <= Kcur;
facS.gpsNode = fac.gpsAll(mask);
facS.zG      = fac.zAll(mask, :);
facS.zVel    = fac.zVelAll(mask, :);
end

function Xs = slice_state(X, Kcur)
Xs.R  = X.R(:,:,1:Kcur);
Xs.p  = X.p(1:Kcur,:);
Xs.v  = X.v(1:Kcur,:);
Xs.ba = X.ba(1:Kcur,:);
Xs.bg = X.bg(1:Kcur,:);
end

function X = assign_slice(X, Xs, Kcur)
X.R(:,:,1:Kcur) = Xs.R;
X.p(1:Kcur,:)   = Xs.p;
X.v(1:Kcur,:)   = Xs.v;
X.ba(1:Kcur,:)  = Xs.ba;
X.bg(1:Kcur,:)  = Xs.bg;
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
n.p  = n.p  + d(4:6);
n.v  = n.v  + d(7:9);
n.ba = n.ba + d(10:12);
n.bg = n.bg + d(13:15);
end

function X = apply_update(X, dx, dof)
K = size(X.p, 1);
d = reshape(dx, dof, K);
for k = 1:K
  X.R(:,:,k) = X.R(:,:,k) * Frames.expSO3(d(1:3, k));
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
n.ba = ni.ba;
n.bg = ni.bg;
end

% =========================================================================
%  VẼ 4 HÌNH KẾT QUẢ (BẢN ĐỒ, SAI SỐ + 3-SIGMA, BIAS, HƯỚNG)
% =========================================================================
function plot_adv_results(folder, tag, cfg, tN, X, eulFG, gt, nodeIdx, ...
                          tG, zG, nav, eFG, eGPS, inOut, sigmaH, baTrue, bgTrue)
% 1) Bản đồ quỹ đạo
f1 = figure('Name',[tag ' - ban do'],'Position',[40 40 950 720]); hold on; grid on; axis equal;
plot(gt.p(:,1), gt.p(:,2), 'g-', 'LineWidth', 2.5);
plot(zG(:,1), zG(:,2), 'b.', 'MarkerSize', 10);
plot(X.p(:,1), X.p(:,2), 'r.-', 'LineWidth', 1.5, 'MarkerSize', 9);
if any(inOut), plot(X.p(inOut,1), X.p(inOut,2), 'ko', 'MarkerSize', 6, 'LineWidth', 1.2); end
lim = axis;
plot(nav.pos(:,1), nav.pos(:,2), '--', 'Color', [.6 .6 .6]);
axis(lim + [-1 1 -1 1]*0.12*max(lim(2)-lim(1), lim(4)-lim(3)));
xlabel('Đông E [m]'); ylabel('Bắc N [m]');
title(sprintf('%s | RMSE ngang: GPS %.2f m, FG %.2f m', tag, ...
      sqrt(mean(sum(eGPS(:,1:2).^2,2))), sqrt(mean(sum(eFG(:,1:2).^2,2)))));
L = {'Đường thật', 'GPS', 'FG Advanced'};
if any(inOut), L{end+1} = 'FG lúc mất GPS'; end
L{end+1} = 'Chỉ IMU';
legend(L, 'Location', 'northeast');

% 2) Sai số vị trí ngang + biên tin cậy 3-sigma
f2 = figure('Name',[tag ' - sai so'],'Position',[70 70 1000 430]); hold on; grid on;
eH = sqrt(sum(eFG(:,1:2).^2, 2));
yTop = max([5, 1.2*max(eH), 1.2*max(3*sigmaH(~isnan(sigmaH)))]);
for j = 1:size(cfg.gps.outages, 1)
  o = cfg.gps.outages(j,:);
  fill([o(1) o(2) o(2) o(1)], [0 0 yTop yTop], [.9 .9 .9], 'EdgeColor', 'none');
end
plot(tG, sqrt(sum(eGPS(:,1:2).^2,2)), 'b.', 'MarkerSize', 9);
plot(tN, eH, 'r-', 'LineWidth', 1.7);
if ~all(isnan(sigmaH))
  plot(tN, 3*sigmaH, 'm--', 'LineWidth', 1.4);
end
ylim([0 yTop]);
xlabel('t [s]'); ylabel('Sai số ngang [m]');
title('Sai số vị trí ngang & biên tin cậy 3\sigma (vùng xám = mất GPS)');
L2 = {};
if size(cfg.gps.outages, 1) > 0, L2{end+1} = 'Mất GPS'; end
L2 = [L2, {'Chỉ GPS', 'FG Advanced'}];
if ~all(isnan(sigmaH)), L2{end+1} = 'Biên 3\sigma'; end
legend(L2, 'Location', 'northeast');

% 3) Hội tụ bias ước lượng vs bias thật
f3 = figure('Name',[tag ' - bias'],'Position',[100 100 1050 560]);
ax = {'x','y','z'};
for i = 1:3
  subplot(2,3,i); hold on; grid on;
  plot(tN, baTrue(:,i)/9.81*1e3, 'k-', 'LineWidth', 1.5);
  plot(tN, X.ba(:,i)/9.81*1e3,   'r-', 'LineWidth', 1.3);
  title(['Bias acc ' ax{i} ' [mg]']); xlabel('t [s]');
  if i == 1, legend({'Thật','Ước lượng'}); end

  subplot(2,3,3+i); hold on; grid on;
  plot(tN, rad2deg(bgTrue(:,i)), 'k-', 'LineWidth', 1.5);
  plot(tN, rad2deg(X.bg(:,i)),   'b-', 'LineWidth', 1.3);
  title(['Bias gyro ' ax{i} ' [deg/s]']); xlabel('t [s]');
  if i == 1, legend({'Thật','Ước lượng'}); end
end

% 4) Góc hướng Roll / Pitch / Yaw
f4 = figure('Name',[tag ' - huong'],'Position',[130 130 1100 380]);
lb = {'roll','pitch','yaw'};
for i = 1:3
  subplot(1,3,i); hold on; grid on;
  plot(tN, rad2deg(gt.eul(nodeIdx,i)), 'k-', 'LineWidth', 1.4);
  plot(tN, rad2deg(eulFG(:,i)), 'r.');
  title([lb{i} ' [deg]']); xlabel('t [s]');
  if i == 1, legend({'Thật','FG Advanced'}); end
end

figs = [f1 f2 f3 f4];
nm   = {'_map', '_error', '_bias', '_attitude'};
for i = 1:numel(figs)
  try
    drawnow;
    outPng = fullfile(folder, [tag nm{i} '.png']);
    print(figs(i), outPng, '-dpng', '-r150');
    close(figs(i));
  catch err
    warning('Không lưu được %s: %s', [tag nm{i}], err.message);
  end
end
end
