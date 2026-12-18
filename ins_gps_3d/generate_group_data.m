function generate_group_data(seed)
% =========================================================================
%  SINH BỘ DATA RIÊNG CỦA NHÓM: 4 kịch bản S1..S4, seed 2026
% =========================================================================
%  generate_group_data          seed mặc định 2026
%  generate_group_data(7)       seed khác
%
%  Cùng mô hình và cùng 4 kịch bản với generate_scenario_suite.m của baseline,
%  chỉ khác seed nên chuỗi nhiễu, outlier là của riêng nhóm.
%  CHÚ Ý: chạy file này sẽ GHI ĐÈ data đang có trong data/advanced/.
%  Chạy với Current Folder là ins_gps_3d.
% =========================================================================
if nargin < 1, seed = 2026; end
name  = {'S1_figure8_ideal', 'S2_figure8_consumer', 'S3_figure8_tunnel', 'S4_figure8_outliers'};
grade = {'ideal', 'consumer', 'consumer', 'consumer'};
pOut  = [0 0.03 0.03 0.10];
outg  = {zeros(0,2), [40 55], [40 70], zeros(0,2)};
for i = 1:numel(name)
  c = default_config();
  c.outRoot = fullfile('..', 'data', 'advanced');
  c.name = name{i};  c.seed = seed;  c.imuGrade = grade{i};
  c.gps.outlierProb = pOut(i);  c.gps.outages = outg{i};
  traj = traj_generate(c);
  imu  = imu_generate(traj, imu_params(c.imuGrade), c.seed);
  gps  = gps_generate(traj, c.gps, c.lla0, c.seed + 1);
  check_dataset(traj, imu, gps, c);
  save_dataset(traj, imu, gps, c);
end
end
