function m = evaluate_est(folder, estCsv)
% =========================================================================
%  HÀM ĐÁNH GIÁ CHUẨN CHUNG (CHO CẢ FACTOR GRAPH / EKF / UKF)
% =========================================================================
%  Đọc file ước lượng 10 cột:
%    t, pE, pN, pU, vE, vN, vU, roll_deg, pitch_deg, yaw_deg
%  và so với ground_truth.csv trong thư mục dataset `folder`.
%
%  Ví dụ:
%    m = evaluate_est('datasets_advanced/S2_figure8_consumer', ...
%                     'datasets_advanced/S2_figure8_consumer/fg_advanced_estimate.csv');
% =========================================================================
if nargin < 2
  estCsv = fullfile(folder, 'fg_advanced_estimate.csv');
end

estM = dlmread(estCsv, ',', 1, 0);
gtM  = dlmread(fullfile(folder, 'ground_truth.csv'), ',', 1, 0);
S    = load(fullfile(folder, 'dataset.mat'), 'cfg');
cfg  = S.cfg;

tE  = estM(:,1);
pE  = estM(:,2:4);
vE  = estM(:,5:7);
eulE = deg2rad(estM(:,8:10));

% Nội suy ground truth đúng vào các mốc thời gian tE
tGT = gtM(:,1);
pGT = interp1(tGT, gtM(:,2:4), tE, 'linear');
vGT = interp1(tGT, gtM(:,5:7), tE, 'linear');
eulGT = deg2rad(interp1(tGT, unwrap(deg2rad(gtM(:,8:10))), tE, 'linear'));

ep   = pE - pGT;
ev   = vE - vGT;
eAtt = mod(eulE - eulGT + pi, 2*pi) - pi;

inOut = false(numel(tE), 1);
for j = 1:size(cfg.gps.outages, 1)
  inOut = inOut | (tE >= cfg.gps.outages(j,1) & tE <= cfg.gps.outages(j,2));
end

rmsH = @(e) sqrt(mean(sum(e(:,1:2).^2, 2)));
rms3 = @(e) sqrt(mean(sum(e.^2, 2)));
mxH  = @(e) max(sqrt(sum(e(:,1:2).^2, 2)));

m.rmseH       = rmsH(ep);
m.rmse3D      = rms3(ep);
m.maxH        = mxH(ep);
m.rmseGpsOn   = rmsH(ep(~inOut, :));
m.rmseOutage  = NaN;
if any(inOut), m.rmseOutage = rmsH(ep(inOut, :)); end
m.rmseVel     = rms3(ev);
m.rmseAttDeg  = rad2deg(sqrt(mean(eAtt.^2, 1)));
end
