function T = run_monte_carlo(seeds)
% =========================================================================
%  THỬ TRÊN NHIỀU SEED: kết quả có phụ thuộc may rủi của một bộ nhiễu không?
% =========================================================================
%  run_monte_carlo             10 seed 201..210, kịch bản S2, S3, S4
%  run_monte_carlo(301:330)    tự chọn seed
%
%  Không dùng seed 2026 (bộ data của nhóm) và 101..104 (đã dùng để chọn thông số).
%  Baseline lấy trạng thái đầu từ ground truth; bản của nhóm tự khởi tạo.
%  Kết quả: results/monte_carlo.csv và bảng trung bình / xấu nhất.
% =========================================================================
if nargin < 1, seeds = 201:210; end
sc  = {'S2', 'S3', 'S4'};
pO  = [0.03 0.03 0.10];
out = {[40 55], [40 70], zeros(0,2)};
if ~exist('results', 'dir'), mkdir('results'); end

% Cột của T: kịch bản, seed, baseline RMSE ngang, nhóm RMSE ngang, nhóm RMSE 3D,
%            nhóm max ngang, baseline RMSE lúc mất GPS, nhóm RMSE lúc mất GPS
T = zeros(numel(sc)*numel(seeds), 8);  n = 0;
for s = 1:numel(sc)
  for j = 1:numel(seeds)
    c = default_config();
    c.name = sprintf('%s_seed%d', sc{s}, seeds(j));  c.outRoot = 'datasets_mc';
    c.seed = seeds(j);  c.gps.outlierProb = pO(s);  c.gps.outages = out{s};
    traj = traj_generate(c);
    imu  = imu_generate(traj, imu_params(c.imuGrade), c.seed);
    gps  = gps_generate(traj, c.gps, c.lla0, c.seed + 1);
    d    = save_dataset(traj, imu, gps, c);

    b   = fg_simple(d, struct('makePlots', false, 'verbose', false));
    rB  = evaluate_est(d, b.t, b.X.p);
    est = fg_fusion(fullfile(d,'imu.csv'), fullfile(d,'gps.csv'), fullfile(d,'config.json'));
    r   = evaluate_est(d, est.t(est.node.idx), est.p(est.node.idx,:));
    n = n + 1;
    T(n,:) = [s+1, seeds(j), rB.rmseH, r.rmseH, r.rmse3D, r.maxH, rB.rmseOutH, r.rmseOutH];
    fprintf('S%d seed %d: baseline %.2f m, nhóm %.2f m\n', T(n,1:4));
  end
end

fid = fopen(fullfile('results', 'monte_carlo.csv'), 'w');
fprintf(fid, 'kich_ban,seed,baseline_rmse_ngang,nhom_rmse_ngang,nhom_rmse_3d,nhom_max_ngang,baseline_mat_gps,nhom_mat_gps\n');
fprintf(fid, 'S%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n', T');
fclose(fid);

fprintf('\n====== %d seed: RMSE ngang (m) ======\n', numel(seeds));
fprintf('%-6s %16s %16s %16s %18s\n', '', 'Baseline TB', 'Nhóm TB', 'Nhóm xấu nhất', 'Nhóm lúc mất GPS');
for s = 2:4
  q = T(T(:,1) == s, :);
  fprintf('S%-5d %16.2f %16.2f %16.2f %18.2f\n', s, mean(q(:,3)), mean(q(:,4)), max(q(:,4)), mean(q(:,8)));
end
end
