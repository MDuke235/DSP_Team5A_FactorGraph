%% =========================================================================
%  SINH BỘ DỮ LIỆU CHALLENGE RIÊNG CỦA TEAM-5A (data/challenge/C1_hill_tunnel_sync)
% =========================================================================
%  Chạy từ thư mục ins_gps_3d/:
%    >> generate_challenge_data
%
%  Tham khảo các yếu tố thử thách từ nhóm 5B (địa hình dốc 3D rõ rệt, GPS 2 Hz,
%  trễ đồng bộ thời gian GPS 30 ms, mất sóng GPS kép) kết hợp với mô hình
%  IMU 6 thành phần sai số & nhiễu GPS tương quan Gauss-Markov của Team-5A.
% =========================================================================
clear; clc; close all;

c = default_config();
c.outRoot         = fullfile('..', 'data', 'challenge');
c.name            = 'C1_hill_tunnel_sync';
c.seed            = 202605;
c.scenario        = 'figure8';
c.duration        = 120;
c.hillHeight      = 20;                 % leo dốc 3D +/-20 m
c.imuGrade        = 'consumer';
c.gps.fs          = 2;                  % GPS 2 Hz
c.gps.timeOffset  = 0.03;               % lệch đồng bộ đồng hồ GPS 30 ms
c.gps.leverArm    = [0.35 -0.12 0.50];  % lever arm 3D đủ 3 trục [m]
c.gps.outages     = [30 50; 75 95];     % 2 đoạn mất GPS liên tiếp (tổng 40 s)
c.gps.outlierProb = 0.08;               % mật độ outlier 8% (15-40 m)

traj = traj_generate(c);
imu  = imu_generate(traj, imu_params(c.imuGrade), c.seed);
gps  = gps_generate(traj, c.gps, c.lla0, c.seed + 1);
rep  = check_dataset(traj, imu, gps, c);
save_dataset(traj, imu, gps, c);

d  = fullfile(c.outRoot, c.name);
fI = fullfile(d, 'imu.csv');
fG = fullfile(d, 'gps.csv');
fC = fullfile(d, 'config.json');

b   = fg_simple(d, struct('makePlots', false, 'verbose', false));
rB  = evaluate_est(d, b.t, b.X.p, b.X.v, b.eul);
est = fg_fusion(fI, fG, fC, struct('outFile', fullfile(d, 'est.csv')));
k   = est.node.idx;
R   = evaluate_est(d, est.t(k), est.p(k,:), est.v(k,:), est.eul(k,:));

if ~exist('results', 'dir'), mkdir('results'); end
plot_fusion(d, est, b, R, rB, fullfile('results', c.name));

fprintf('\n================ KẾT QUẢ CHALLENGE TEAM-5A: %s ================\n', c.name);
fprintf('  Baseline (fg_simple) : Pos RMSE ngang = %7.3f m | Outage = %7.3f m | Max = %7.3f m\n', rB.rmseH, rB.rmseOutH, rB.maxH);
fprintf('  Team-5A  (fg_fusion) : Pos RMSE ngang = %7.3f m | Outage = %7.3f m | Max = %7.3f m\n', R.rmseH, R.rmseOutH, R.maxH);
fprintf('  Team-5A 3D & Att     : Pos RMSE 3D = %6.3f m | Vel = %.3f m/s | Att = [%.2f %.2f %.2f] deg\n', R.rmse3D, R.rmseVel, R.rmseAtt);
fprintf('=========================================================================\n');

fid = fopen(fullfile('results', 'challenge_benchmark.csv'), 'w');
fprintf(fid, 'scenario,method,rmse_ngang_m,rmse_3d_m,max_ngang_m,rmse_outage_m,vel_rmse_mps\n');
fprintf(fid, '%s,Baseline,%.4f,%.4f,%.4f,%.4f,%.4f\n', c.name, rB.rmseH, rB.rmse3D, rB.maxH, rB.rmseOutH, rB.rmseVel);
fprintf(fid, '%s,Team-5A,%.4f,%.4f,%.4f,%.4f,%.4f\n', c.name, R.rmseH, R.rmse3D, R.maxH, R.rmseOutH, R.rmseVel);
fclose(fid);
