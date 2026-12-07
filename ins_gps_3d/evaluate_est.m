function r = evaluate_est(folder, t, p, v, eul)
% =========================================================================
%  CHẤM ĐIỂM: so kết quả ước lượng với ground_truth.csv
% =========================================================================
%  Cách gọi:
%    r = evaluate_est(folder)                 đọc est.csv (t,E,N,U) trong folder
%    r = evaluate_est(folder, t, p)           p: N x 3 [E N U]
%    r = evaluate_est(folder, t, p, v, eul)   thêm vận tốc, [roll pitch yaw] (rad)
%
%  Đáp án được nội suy về đúng thời điểm của kết quả, nên nhóm khác xuất
%  tần số nào cũng chấm được.
%  Kết quả (mét): .rmseENU (E,N,U) .rmseH .rmse3D .maxH .max3D
%                 .rmseOutH .maxOutH (trong đoạn mất GPS, NaN nếu không có)
%                 .rmseVel [m/s] .rmseAtt [độ]
% =========================================================================
if nargin < 2
  M = dlmread(fullfile(folder, 'est.csv'), ',', 1, 0);
  t = M(:,1);  p = M(:,2:4);
end
if any(isnan(p(:))) || any(diff(t) <= 0)
  error('evaluate_est: kết quả có NaN hoặc thời gian không tăng dần');
end
G = dlmread(fullfile(folder, 'ground_truth.csv'), ',', 1, 0);
if t(1) < G(1,1) - 1e-6 || t(end) > G(end,1) + 1e-6
  error('evaluate_est: thời gian nằm ngoài khoảng của ground truth');
end
tq = min(max(t, G(1,1)), G(end,1));
e  = p - interp1(G(:,1), G(:,2:4), tq);
eH = sqrt(sum(e(:,1:2).^2, 2));
e3 = sqrt(sum(e.^2, 2));

r.t = t;  r.e = e;  r.eH = eH;
r.rmseENU = sqrt(mean(e.^2, 1));
r.rmseH = sqrt(mean(eH.^2));  r.rmse3D = sqrt(mean(e3.^2));
r.maxH  = max(eH);            r.max3D  = max(e3);

cfg = jsondecode(fileread(fullfile(folder, 'config.json')));
out = cfg.gps.outages;
if numel(out) == 2, out = reshape(out, 1, 2); end    % jsondecode trả về vector cột
r.outages = out;
in = false(numel(t), 1);
for j = 1:size(out,1), in = in | (t >= out(j,1) & t <= out(j,2)); end
r.rmseOutH = NaN;  r.maxOutH = NaN;
if any(in), r.rmseOutH = sqrt(mean(eH(in).^2));  r.maxOutH = max(eH(in)); end

r.rmseVel = NaN;  r.rmseAtt = NaN(1,3);
if nargin >= 4
  r.rmseVel = sqrt(mean(sum((v - interp1(G(:,1), G(:,5:7), tq)).^2, 2)));
end
if nargin >= 5
  yawT = unwrap(deg2rad(G(:,8:10)));
  d = mod(eul - interp1(G(:,1), yawT, tq) + pi, 2*pi) - pi;
  r.rmseAtt = rad2deg(sqrt(mean(d.^2, 1)));
end
end
