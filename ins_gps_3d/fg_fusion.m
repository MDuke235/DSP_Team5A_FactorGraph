function est = fg_fusion(imu_file, gps_file, config_file, opts)
% =========================================================================
%  FACTOR GRAPH INS/GPS CỦA NHÓM (phát triển từ baseline fg_simple.m)
% =========================================================================
%  Cách gọi:
%    est = fg_fusion('imu.csv', 'gps.csv', 'config.json')          % bản đầy đủ
%    est = fg_fusion('imu.csv', 'gps.csv', 'config.json', opts)    % bật/tắt từng phần
%
%  CHỈ đọc 3 file trên. KHÔNG đọc ground_truth.csv, gps_truth.csv, dataset.mat.
%
%  So với baseline, thêm 5 phần, mỗi phần có một công tắc trong opts:
%    useBias    : ước lượng bias gia tốc kế + con quay (thay đổi chậm theo thời gian)
%    useVel     : dùng thêm vận tốc GPS
%    useLever   : bù khoảng lệch ăng-ten GPS - IMU (lever arm)
%    useRobust  : hàm phạt Cauchy để giảm ảnh hưởng của outlier
%    useCorr    : mô hình hóa sai số GPS trôi chậm (Gauss-Markov)
%
%  Mỗi nút có 18 ẩn:  [ hướng(3) vị trí(3) vận tốc(3) | bias_gyro(3) bias_acc(3) | c(3) ]
%    c = phần sai số GPS trôi chậm. Phần nào tắt thì cột tương ứng bị bỏ khỏi hệ.
%
%  Hàm mục tiêu:
%    J = 1/2 { ||prior||^2 + sum ||IMU||^2 + sum ||bias_{k+1} - bias_k||^2
%              + sum ||c_{k+1} - phi*c_k||^2 + sum ||v_k - vGPS_k||^2
%              + sum rho( ||p_k + R_k*l + c_k - zGPS_k||^2 ) }
%
%  Trạng thái đầu: opts.x0 = struct('R','p','v') nếu biết trước (như baseline);
%  để trống thì tự tính từ dữ liệu (xem init_from_data).
%
%  Đầu ra est (struct):
%    .t .p .v .eul        100 Hz: thời gian, vị trí, vận tốc, [roll pitch yaw] (rad)
%    .node                1 Hz: t, X (toàn bộ ẩn), sigP (độ lệch chuẩn vị trí),
%                         wGPS (trọng số từng điểm GPS, gần 0 = bị coi là outlier)
%    .cost .iter
% =========================================================================
if nargin < 4, opts = struct(); end
opts = fg_options(opts);
g = [0; 0; -9.81];

%% ---------- 1) Đọc dữ liệu (hỗ trợ cả Team-5A và định dạng nhóm khác) ----------
imuM = dlmread(imu_file, ',', 1, 0);
gpsM = dlmread(gps_file, ',', 1, 0);
cfg  = jsondecode(fileread(config_file));
isTeam5A = isfield(cfg, 'imuGrade') && isfield(cfg, 'gps');

tI  = imuM(:,1);  acc = imuM(:,2:4);  gyr = imuM(:,5:7);
fs  = round(1/median(diff(tI)));  dt = 1/fs;
tG  = gpsM(:,1);

if isTeam5A
  prm = imu_params(cfg.imuGrade);         % chỉ dùng mức nhiễu, KHÔNG dùng prm.*.bias
  if isfield(cfg.gps, 'timeOffset')
    tG = tG - cfg.gps.timeOffset;         % bù độ lệch đồng bộ thời gian GPS (nếu có)
  end
  if isfield(cfg.gps, 'fs') && cfg.gps.fs > 0
    opts.nodeRate = cfg.gps.fs;           % khớp tần số nút theo GPS
  end
  zP  = Frames.lla2enu(gpsM(:,2:4), reshape(cfg.lla0, 1, 3));
  zV  = gpsM(:,8:10);
else
  if isfield(cfg, 'gps_time_offset_s')
    tG = tG - cfg.gps_time_offset_s;      % bù độ lệch đồng bộ thời gian GPS (nếu có)
  end
  if isfield(cfg, 'gps_hz') && cfg.gps_hz > 0
    opts.nodeRate = cfg.gps_hz;           % tự khớp tần số nút theo GPS (vd 1 hoặc 2 Hz)
  end
  zP = gpsM(:,2:4);                       % dữ liệu định dạng ngoài ở hệ ENU [x, y, z]
  if size(gpsM,2) >= 10
    zV = gpsM(:,8:10);
  else
    zV = zeros(size(zP));
    opts.useVel = false;                  % dataset không có đo vận tốc GPS
  end
end

%% ---------- 2) Nút: theo nodeRate (1 Hz Team-5A hoặc gps_hz với nhóm khác) ----------
step    = max(1, round(fs/opts.nodeRate));
nodeIdx = (1:step:numel(tI))';
K       = numel(nodeIdx);
tN      = tI(nodeIdx);
gNode   = zeros(numel(tG),1);
for i = 1:numel(tG)
  [d, k] = min(abs(tN - tG(i)));
  if d <= max(0.51*dt, 0.02), gNode(i) = k; end
end
ok = gNode > 0;
zP = zP(ok,:);  zV = zV(ok,:);  gNode = gNode(ok);  tG_ok = tG(ok);

%% ---------- 3) Trạng thái đầu + bias con quay lúc đứng yên ----------
sigP0 = [0.1 0.1 0.1];
sigV0 = [0.05 0.05 0.05];
sigBg0 = opts.sigBg0;
sigBa0 = opts.sigBa0;

if isTeam5A
  nStill = round(opts.tStill*fs);
  bg0 = zeros(3,1);
  if opts.useBias, bg0 = mean(gyr(1:nStill,:), 1)'; end
  if isempty(opts.x0)
    [x0, sigR] = init_from_data(acc, gyr, bg0, tI, nodeIdx(gNode), zV, nStill);
  else
    x0 = opts.x0;  sigR = deg2rad([1 1 2]);          % giống baseline
  end
else
  bg0 = zeros(3,1);                                  % định dạng ngoài có thể không đứng yên đầu hành trình
  sigBg0 = max(opts.sigBg0, 0.05);
  sigBa0 = max(opts.sigBa0, 0.5);
  if isempty(opts.x0)
    [x0, sigR, sigP0, sigV0] = init_external_data(zP, tG_ok);
  else
    x0 = opts.x0;
    sigR  = [0.05 0.05 0.05];
    sigP0 = [0.3  0.3  0.3];
    sigV0 = [0.2  0.2  0.2];
  end
end
if ~isempty(opts.sigR0), sigR  = reshape(opts.sigR0, 1, 3); end
if ~isempty(opts.sigP0), sigP0 = reshape(opts.sigP0, 1, 3); end
if ~isempty(opts.sigV0), sigV0 = reshape(opts.sigV0, 1, 3); end

%% ---------- 4) Độ tin cậy ----------
T = 1/opts.nodeRate;
if isTeam5A
  sAcc = max(prm.acc.noiseDensity(1),  1e-4) / sqrt(dt);
  sGyr = max(prm.gyro.noiseDensity(1), 1e-6) / sqrt(dt);
  % Bias thay đổi giữa 2 nút: random walk + bias instability, nhân hệ số rwScale
  % vì sai hệ số tỉ lệ và lệch trục (không mô hình hóa) trông giống bias thay đổi.
  qA = max(opts.rwScaleAcc *drift_rate(prm.acc),  1e-5) * sqrt(T);
  qG = max(opts.rwScaleGyro*drift_rate(prm.gyro), 1e-7) * sqrt(T);

  sW = max([cfg.gps.sigmaH     cfg.gps.sigmaH     cfg.gps.sigmaV],     0.05);
  sC = max([cfg.gps.corrSigmaH cfg.gps.corrSigmaH cfg.gps.corrSigmaV], 0.01);
  if ~opts.useCorr, sW = sqrt(sW.^2 + sC.^2); end    % gộp hai loại nhiễu, như baseline
  phi = exp(-T/cfg.gps.corrTau);
  sVel = max(cfg.gps.sigmaVel, 0.02);
  leverCfg = reshape(cfg.gps.leverArm, 3, 1);
else
  sAcc = max(cfg.accel_noise_std, 1e-4);             % std từng mẫu m/s^2
  sGyr = max(cfg.gyro_noise_std,  1e-6);             % std từng mẫu rad/s
  qA   = max(cfg.accel_bias_rw_std, 1e-5) * sqrt(T);
  qG   = max(cfg.gyro_bias_rw_std,  1e-7) * sqrt(T);

  sW = max(reshape(cfg.gps_noise_std, 1, 3), 0.05);
  sC = [0.01 0.01 0.01];
  phi = 0.5;
  opts.useCorr = false;                              % định dạng ngoài dùng nhiễu GPS trắng
  sVel = 0.2;
  if isfield(cfg, 'lever_arm_b')
    leverCfg = reshape(cfg.lever_arm_b, 3, 1);
  else
    leverCfg = zeros(3,1);
  end
end

f.g = g;  f.phi = phi;  f.x0 = x0;  f.bg0 = bg0;
f.Wprior = 1./[sigR, sigP0, sigV0, ...
               sigBg0*[1 1 1], sigBa0*[1 1 1], sC]';
f.Wbias  = 1./[qG*[1 1 1], qA*[1 1 1]]';
f.Wcorr  = 1./(sC*sqrt(1 - phi^2))';
f.Wpos   = 1./sW';
f.Wvel   = 1/sVel;
f.lever  = zeros(3,1);
if opts.useLever, f.lever = leverCfg; end
f.useVel = opts.useVel;
f.cauchy = Inf;
if opts.useRobust, f.cauchy = opts.cauchy; end
f.act = logical([ones(1,9), opts.useBias*ones(1,6), opts.useCorr*ones(1,3)]);
f.gNode = gNode;  f.zP = zP;  f.zV = zV;

%% ---------- 5) Preintegration ----------
f.PI = cell(K-1,1);
for k = 1:K-1
  m = nodeIdx(k):nodeIdx(k+1);
  f.PI{k} = preintegrate(acc(m,:), gyr(m,:), bg0, dt, sAcc, sGyr);
end

%% ---------- 6) Dựng graph dần rồi giải toàn bộ ----------
X.R = repmat(x0.R, [1 1 K]);
X.p = zeros(3,K);  X.v = zeros(3,K);
X.bg = repmat(bg0, 1, K);  X.ba = zeros(3,K);  X.c = zeros(3,K);
X.p(:,1) = x0.p(:);  X.v(:,1) = x0.v(:);

if isTeam5A
  Kcur = 1;
  while Kcur < K
    Knew = min(K, Kcur + opts.batch);
    for k = Kcur:Knew-1, X = predict(X, k, f); end
    Kcur = Knew;
    X = lm_solve(X, f, Kcur, 8);
  end
  [X, cost, it, H] = lm_solve(X, f, K, opts.maxIter);
else
  % Định dạng ngoài (ngoại lai dày hoặc không đứng yên): khởi tạo quỹ đạo bằng trung vị GPS
  % rồi giải GNC 2 bước (Cauchy rộng trước cho bias hội tụ, sau đó thắt Cauchy chuẩn)
  zP_med = movmedian(zP, min(5, size(zP,1)), 1);
  [uT, ia] = unique(tN(gNode), 'stable');
  X.p = interp1(uT, zP_med(ia,:), tN, 'linear', 'extrap')';
  if K >= 2
    X.v(:,1:end-1) = diff(X.p, 1, 2) / T;
    X.v(:,end) = X.v(:,end-1);
  end
  if ~isempty(opts.x0)
    X.p(:,1) = x0.p(:);
    X.v(:,1) = x0.v(:);
  else
    X.p(:,1) = zP_med(1,:)';
    bestYaw = 0;  bestErr = Inf;
    mAlign = min(K - 1, 12);
    for yTry = (0:7)*(pi/4)
      Rt = Frames.euler2rotm(0, 0, yTry);
      errY = 0;  Rcur = Rt;
      for kk = 1:mAlign
        errY = errY + sum((Rcur * f.PI{kk}.dv - (X.v(:,kk+1) - X.v(:,kk) - f.g*f.PI{kk}.dT)).^2);
        Rcur = Rcur * f.PI{kk}.dR;
      end
      if errY < bestErr, bestErr = errY; bestYaw = yTry; end
    end
    x0.R = Frames.euler2rotm(0, 0, bestYaw);
    f.x0.R = x0.R;  f.x0.p = X.p(:,1);  f.x0.v = X.v(:,1);
    X.R(:,:,1) = x0.R;
  end
  for k = 1:K-1, X.R(:,:,k+1) = X.R(:,:,k) * f.PI{k}.dR; end

  fWarm = f;
  if f.cauchy < Inf, fWarm.cauchy = max(f.cauchy, 6.0); end
  X = lm_solve(X, fWarm, K, 15);
  [X, cost, it, H] = lm_solve(X, f, K, opts.maxIter);
end

%% ---------- 7) Độ bất định vị trí + trọng số GPS ----------
nA  = nnz(f.act);
sc  = 1./sqrt(full(diag(H)));                  % đưa các ẩn về cùng thang đo trước khi nghịch đảo,
P   = inv(full(H).*(sc*sc'));                  % nếu không MATLAB báo "badly scaled" với IMU lý tưởng
dP  = reshape(diag(P).*sc.^2, nA, K);
[~, ~, ~, w] = build_system(X, f, K, false);

%% ---------- 8) Xuất 100 Hz ----------
est = dense_output(X, f, tI, acc, gyr, nodeIdx, dt);
est.node.t = tN;  est.node.X = X;  est.node.idx = nodeIdx;
est.node.sigP = sqrt(dP(4:6,:))';
est.node.tGPS = tN(gNode);  est.node.wGPS = w;
est.cost = cost;  est.iter = it;

if ~isempty(opts.outFile)
  fid = fopen(opts.outFile, 'w');
  fprintf(fid, 't,E,N,U\n');
  fprintf(fid, '%.4f,%.6f,%.6f,%.6f\n', [est.t est.p]');
  fclose(fid);
end
end

% =========================================================================
%  KHỞI TẠO KHÔNG CẦN ĐÁP ÁN
% =========================================================================
function [x0, sigR] = init_from_data(acc, gyr, bg0, tI, idxG, zV, nStill)
% - Vị trí = 0, vận tốc = 0: theo quy ước chung (gốc ENU = điểm xuất phát, xe đứng yên)
% - Roll, pitch: từ hướng trọng lực lúc đứng yên
% - Yaw: xe chạy theo hướng mũi xe, nên lấy hướng vận tốc GPS trừ đi góc đã quay
%   (tích phân con quay) trong 10 s đầu tiên xe chạy
a  = mean(acc(1:nStill,:), 1)';
rl = atan2(a(2), a(3));
pt = atan2(-a(1), hypot(a(2), a(3)));
R  = Frames.euler2rotm(rl, pt, 0);

spd  = sqrt(sum(zV(:,1:2).^2, 2));
iMov = find(spd > 2, 1);                       % mẫu GPS đầu tiên xe chạy > 2 m/s
if isempty(iMov), error('fg_fusion: xe không chạy, không xác định được yaw'); end
iEnd = min(numel(tI), idxG(iMov) + round(10/(tI(2) - tI(1))));
s = 0;  c = 0;  j = iMov;
for m = 1:iEnd-1
  if j <= numel(idxG) && idxG(j) == m
    e = Frames.rotm2euler(R);
    d = atan2(zV(j,2), zV(j,1)) - e(3);        % yaw ban đầu theo mẫu GPS này
    s = s + spd(j)^2*sin(d);  c = c + spd(j)^2*cos(d);
    j = j + 1;
  end
  w = 0.5*(gyr(m,:) + gyr(m+1,:))' - bg0;
  R = R*Frames.expSO3(w*(tI(m+1) - tI(m)));
end
x0.R = Frames.euler2rotm(rl, pt, atan2(s, c));
x0.p = zeros(3,1);  x0.v = zeros(3,1);
sigR = deg2rad([2 2 3]);                       % bias gia tốc kế làm lệch roll/pitch cỡ 1-2 độ
end

function [x0, sigR, sigP0, sigV0] = init_external_data(zP, tG)
% Tự ước lượng trạng thái đầu cho dữ liệu nhóm khác (miễn nhiễm outlier ở t = 0)
zMed = movmedian(zP, min(5, size(zP,1)), 1);
x0.p = zMed(1,:)';
m = min(size(zMed,1), 4);
if m >= 2 && (tG(m) - tG(1)) > 0.05
  x0.v = (zMed(m,:) - zMed(1,:))' / (tG(m) - tG(1));
else
  x0.v = zeros(3,1);
end
x0.R = eye(3);
sigR  = deg2rad([20 20 60]);
sigP0 = [4 4 6];
sigV0 = [3 3 3];
end

function q = drift_rate(p)
q = sqrt(p.randomWalk(1)^2 + 2*p.biasInstability(1)^2/p.biasTau);
end

% =========================================================================
%  PREINTEGRATION, kèm đạo hàm theo bias (D) để không phải tích phân lại
% =========================================================================
function P = preintegrate(acc, gyr, bg0, dt, sA, sG)
dR = eye(3); dv = zeros(3,1); dp = zeros(3,1);
C  = zeros(9);  D = zeros(9,6);                % thứ tự: [hướng; vận tốc; vị trí] x [gyro, acc]
Qn = diag([sG^2*[1 1 1], sA^2*[1 1 1]]);
for m = 1:size(acc,1)-1
  Rs = Frames.expSO3((0.5*(gyr(m,:) + gyr(m+1,:))' - bg0)*dt);
  Rn = dR*Rs;
  a0 = dR*acc(m,:)';  a1 = Rn*acc(m+1,:)';
  S  = dR*Frames.skew(0.5*(acc(m,:) + acc(m+1,:))');
  A = eye(9);  B = zeros(9,6);
  A(1:3,1:3) = Rs';
  A(4:6,1:3) = -S*dt;
  A(7:9,1:3) = -0.5*S*dt^2;
  A(7:9,4:6) = eye(3)*dt;
  B(1:3,1:3) = eye(3)*dt;
  B(4:6,4:6) = dR*dt;
  B(7:9,4:6) = 0.5*dR*dt^2;
  C = A*C*A' + B*Qn*B';
  D = A*D - B;                                 % bias tăng thì số đo đã trừ bias giảm
  dp = dp + dv*dt + (2*a0 + a1)/6*dt^2;
  dv = dv + 0.5*(a0 + a1)*dt;
  dR = Rn;
end
P.dR = dR; P.dv = dv; P.dp = dp; P.D = D; P.dT = (size(acc,1)-1)*dt;
P.W  = chol(inv(C + 1e-12*eye(9)));
end

function [dR, dv, dp] = correct_bias(P, bg, ba, bg0)
% Sửa bản tóm tắt IMU theo bias hiện tại (xấp xỉ bậc nhất)
d  = P.D*[bg - bg0; ba];
dR = P.dR*Frames.expSO3(d(1:3));
dv = P.dv + d(4:6);
dp = P.dp + d(7:9);
end

function X = predict(X, k, f)
% Đoán nút k+1 từ nút k
P = f.PI{k};  T = P.dT;  R = X.R(:,:,k);
[dR, dv, dp] = correct_bias(P, X.bg(:,k), X.ba(:,k), f.bg0);
X.R(:,:,k+1) = R*dR;
X.v(:,k+1)   = X.v(:,k) + f.g*T + R*dv;
X.p(:,k+1)   = X.p(:,k) + X.v(:,k)*T + 0.5*f.g*T^2 + R*dp;
X.bg(:,k+1)  = X.bg(:,k);
X.ba(:,k+1)  = X.ba(:,k);
X.c(:,k+1)   = f.phi*X.c(:,k);
end

% =========================================================================
%  FACTOR IMU: độ lệch + đạo hàm giải tích (9 x 15 cho mỗi nút)
% =========================================================================
function [r, Ji, Jj] = imu_factor(X, k, f)
P  = f.PI{k};  T = P.dT;
Ri = X.R(:,:,k);  Rj = X.R(:,:,k+1);
[dR, dv, dp] = correct_bias(P, X.bg(:,k), X.ba(:,k), f.bg0);
eR = Frames.logSO3(dR'*Ri'*Rj)';
uv = Ri'*(X.v(:,k+1) - X.v(:,k) - f.g*T);
up = Ri'*(X.p(:,k+1) - X.p(:,k) - X.v(:,k)*T - 0.5*f.g*T^2);
r  = P.W*[eR; uv - dv; up - dp];

Ti = jr_inv(eR);
Ji = zeros(9,15);  Jj = zeros(9,15);           % cột: hướng, vị trí, vận tốc, bias gyro, bias acc
Ji(1:3,1:3) = -Ti*Rj'*Ri;
Ji(1:3,10:12) = -Ti*Frames.expSO3(eR)'*P.D(1:3,1:3);
Ji(4:6,1:3) = Frames.skew(uv);
Ji(4:6,7:9) = -Ri';
Ji(7:9,1:3) = Frames.skew(up);
Ji(7:9,4:6) = -Ri';
Ji(7:9,7:9) = -Ri'*T;
Ji(4:9,10:15) = -P.D(4:9,:);
Jj(1:3,1:3) = Ti;
Jj(4:6,7:9) = Ri';
Jj(7:9,4:6) = Ri';
Ji = P.W*Ji;  Jj = P.W*Jj;
end

function J = jr_inv(w)
% Nghịch đảo Jacobian phải của SO(3)
th = norm(w);  S = Frames.skew(w);
if th < 1e-5, J = eye(3) + 0.5*S + S*S/12; return; end
J = eye(3) + 0.5*S + (1/th^2 - (1 + cos(th))/(2*th*sin(th)))*S*S;
end

% =========================================================================
%  DỰNG HỆ trên K nút đầu: r, Jacobian thưa, tổng phạt, trọng số GPS
% =========================================================================
function [r, Jac, cost, w] = build_system(X, f, K, needJ)
use = find(f.gNode <= K);  nG = numel(use);
n   = 18 + 18*(K-1) + 6*nG;
r   = zeros(n,1);  w = ones(nG,1);  rob = 0;
cap = 18 + (K-1)*(2*9*15 + 24) + nG*(9 + 3 + 3 + 3);
Is = zeros(cap,1); Js = Is; Vs = Is; nz = 0;

% --- Prior nút đầu ---
e = [Frames.logSO3(f.x0.R'*X.R(:,:,1))'; X.p(:,1) - f.x0.p(:); X.v(:,1) - f.x0.v(:); ...
     X.bg(:,1) - f.bg0; X.ba(:,1); X.c(:,1)];
r(1:18) = f.Wprior.*e;
if needJ
  Jp = diag(f.Wprior);
  Jp(1:3,1:3) = diag(f.Wprior(1:3))*jr_inv(e(1:3));
  [Is,Js,Vs,nz] = put(Is,Js,Vs,nz, Jp, 0, 0);
end
row = 18;

for k = 1:K-1
  ci = 18*(k-1);  cj = 18*k;
  % --- IMU ---
  if needJ
    [ri, Ji, Jj] = imu_factor(X, k, f);
    [Is,Js,Vs,nz] = put(Is,Js,Vs,nz, Ji, row, ci);
    [Is,Js,Vs,nz] = put(Is,Js,Vs,nz, Jj, row, cj);
  else
    ri = imu_factor(X, k, f);
  end
  r(row+(1:9)) = ri;
  % --- Bias thay đổi chậm ---
  r(row+(10:15)) = f.Wbias.*[X.bg(:,k+1) - X.bg(:,k); X.ba(:,k+1) - X.ba(:,k)];
  % --- Sai số GPS trôi chậm ---
  r(row+(16:18)) = f.Wcorr.*(X.c(:,k+1) - f.phi*X.c(:,k));
  if needJ
    [Is,Js,Vs,nz] = put(Is,Js,Vs,nz, -diag(f.Wbias),       row+9,  ci+9);
    [Is,Js,Vs,nz] = put(Is,Js,Vs,nz,  diag(f.Wbias),       row+9,  cj+9);
    [Is,Js,Vs,nz] = put(Is,Js,Vs,nz, -f.phi*diag(f.Wcorr), row+15, ci+15);
    [Is,Js,Vs,nz] = put(Is,Js,Vs,nz,  diag(f.Wcorr),       row+15, cj+15);
  end
  row = row + 18;
end

for q = 1:nG
  i = use(q);  k = f.gNode(i);  c0 = 18*(k-1);  R = X.R(:,:,k);
  % --- GPS vị trí (có lever arm, sai số trôi chậm, hàm phạt Cauchy) ---
  e  = f.Wpos.*(X.p(:,k) + R*f.lever + X.c(:,k) - f.zP(i,:)');
  s2 = e'*e;
  if f.cauchy < Inf
    w(q) = 1/(1 + s2/f.cauchy^2);
    rob  = rob + 0.5*f.cauchy^2*log(1 + s2/f.cauchy^2) - 0.5*w(q)*s2;
  end
  sw = sqrt(w(q));
  r(row+(1:3)) = sw*e;
  % --- GPS vận tốc ---
  if f.useVel, r(row+(4:6)) = f.Wvel*(X.v(:,k) - f.zV(i,:)'); end
  if needJ
    Wp = sw*diag(f.Wpos);
    [Is,Js,Vs,nz] = put(Is,Js,Vs,nz, -Wp*R*Frames.skew(f.lever), row, c0);
    [Is,Js,Vs,nz] = put(Is,Js,Vs,nz, Wp, row, c0+3);
    [Is,Js,Vs,nz] = put(Is,Js,Vs,nz, Wp, row, c0+15);
    if f.useVel, [Is,Js,Vs,nz] = put(Is,Js,Vs,nz, f.Wvel*eye(3), row+3, c0+6); end
  end
  row = row + 6;
end

cost = 0.5*(r'*r) + rob;                       % tổng phạt đúng, gồm cả hàm Cauchy
Jac  = [];
if needJ
  Jac = sparse(Is(1:nz), Js(1:nz), Vs(1:nz), n, 18*K);
  Jac = Jac(:, repmat(f.act, 1, K));           % bỏ cột của các phần đang tắt
end
end

function [Is,Js,Vs,nz] = put(Is,Js,Vs,nz, B, r0, c0)
[ii, jj, vv] = find(B);  n = numel(vv);
if n == 0, return; end
Is(nz+(1:n)) = r0 + ii;  Js(nz+(1:n)) = c0 + jj;  Vs(nz+(1:n)) = vv;  nz = nz + n;
end

% =========================================================================
%  LEVENBERG-MARQUARDT (với Cauchy: lặp gán lại trọng số - IRLS)
% =========================================================================
function [X, cost, it, H] = lm_solve(X, f, K, maxIter)
[r, Jac, cost] = build_system(X, f, K, true);
H = Jac'*Jac;
lambda = 1e-9;      % gần như Gauss-Newton. Baseline dùng 1e-4, nhưng khi IMU rất chính xác
                    % thì mức phanh đó lấn át GPS, bộ giải bò chậm và dừng trước khi hội tụ
for it = 1:maxIter
  dx = -(H + lambda*spdiags(diag(H), 0, size(H,1), size(H,2))) \ (Jac'*r);
  Xn = apply_update(X, dx, f.act, K);
  [~, ~, costN] = build_system(Xn, f, K, false);
  if costN < cost
    rel = (cost - costN)/cost;
    X = Xn;  lambda = max(lambda/3, 1e-12);
    [r, Jac, cost] = build_system(X, f, K, true);
    H = Jac'*Jac;
    if rel < 1e-6 || norm(dx) < 1e-6, break; end
  else
    lambda = lambda*100;
    if lambda > 1e6, break; end
  end
end
end

function X = apply_update(X, dx, act, K)
d = zeros(18, K);
d(act,:) = reshape(dx, nnz(act), K);
for k = 1:K, X.R(:,:,k) = X.R(:,:,k)*Frames.expSO3(d(1:3,k)); end
m = 1:K;
X.p(:,m)  = X.p(:,m)  + d(4:6,:);
X.v(:,m)  = X.v(:,m)  + d(7:9,:);
X.bg(:,m) = X.bg(:,m) + d(10:12,:);
X.ba(:,m) = X.ba(:,m) + d(13:15,:);
X.c(:,m)  = X.c(:,m)  + d(16:18,:);
end

% =========================================================================
%  XUẤT 100 Hz: tích phân IMU (đã trừ bias) từ nút k, chia đều phần hụt tới nút k+1
% =========================================================================
function est = dense_output(X, f, tI, acc, gyr, nodeIdx, dt)
N = numel(tI);  K = numel(nodeIdx);
p = zeros(3,N);  v = zeros(3,N);  eul = zeros(N,3);
for k = 1:K
  i0 = nodeIdx(k);
  if k < K, i1 = nodeIdx(k+1); else, i1 = N; end
  n = i1 - i0 + 1;
  P = zeros(3,n);  V = zeros(3,n);  Q = zeros(3,3,n);
  P(:,1) = X.p(:,k);  V(:,1) = X.v(:,k);  Q(:,:,1) = X.R(:,:,k);
  for j = 1:n-1
    m  = i0 + j - 1;  R = Q(:,:,j);
    Rn = R*Frames.expSO3((0.5*(gyr(m,:) + gyr(m+1,:))' - X.bg(:,k))*dt);
    a0 = R *(acc(m,:)'   - X.ba(:,k)) + f.g;
    a1 = Rn*(acc(m+1,:)' - X.ba(:,k)) + f.g;
    P(:,j+1) = P(:,j) + V(:,j)*dt + (2*a0 + a1)/6*dt^2;
    V(:,j+1) = V(:,j) + 0.5*(a0 + a1)*dt;
    Q(:,:,j+1) = Rn;
  end
  if k < K
    s  = (0:n-1)/(n-1);
    P  = P + (X.p(:,k+1) - P(:,n))*s;
    V  = V + (X.v(:,k+1) - V(:,n))*s;
    th = Frames.logSO3(Q(:,:,n)'*X.R(:,:,k+1))';
    for j = 1:n, Q(:,:,j) = Q(:,:,j)*Frames.expSO3(th*s(j)); end
  end
  p(:,i0:i1) = P;  v(:,i0:i1) = V;
  for j = 1:n, eul(i0+j-1,:) = Frames.rotm2euler(Q(:,:,j)); end
end
est.t = tI;  est.p = p';  est.v = v';  est.eul = eul;
end
