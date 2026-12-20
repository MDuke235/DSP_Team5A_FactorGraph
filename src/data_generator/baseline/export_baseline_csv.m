function outdir = export_baseline_csv(data, outdir)
%EXPORT_BASELINE_CSV Export a 2D baseline dataset to the shared CSV/JSON folder format.
%   outdir = export_baseline_csv(data, outdir)
%   outdir = export_baseline_csv([], outdir)   % generates 50 Hz / 2 Hz white-noise baseline
%
%   Writes:
%     - imu.csv          : t, ax, ay, gyro
%     - gps.csv          : t, x, y
%     - ground_truth.csv : t, x, y, vx, vy, theta, omega  (if data.gt is present)
%     - metadata.json    : compatible with Group-5B baseline schema

if nargin < 1 || isempty(data)
    cfg = baseline_config();
    cfg.duration            = 30;
    cfg.traj.A              = 30;
    cfg.traj.B              = 15;
    cfg.traj.period         = 2*pi / 0.2;
    cfg.imu.fs              = 50;
    cfg.imu.sigma_acc       = 0.15;
    cfg.imu.sigma_gyro      = 0.02;
    cfg.imu.bias_acc_sigma  = 0;
    cfg.imu.bias_gyro_sigma = 0;
    cfg.gps.fs              = 2;
    cfg.gps.sigma           = 1.2;
    cfg.gps.outages         = zeros(0, 2);
    data = generate_baseline(cfg);
end

outdir = char(outdir);
if ~isfolder(outdir)
    mkdir(outdir);
end

% ---- imu.csv ----
T_imu = table(data.imu.t(:), data.imu.acc(:, 1), data.imu.acc(:, 2), data.imu.gyro(:), ...
    'VariableNames', {'t', 'ax', 'ay', 'gyro'});
writetable(T_imu, fullfile(outdir, 'imu.csv'));

% ---- gps.csv (valid fixes only when outages exist, or all fixes) ----
valid = true(numel(data.gps.t), 1);
if isfield(data.gps, 'valid')
    valid = logical(data.gps.valid(:)) & all(isfinite(data.gps.pos), 2);
end
T_gps = table(data.gps.t(valid), data.gps.pos(valid, 1), data.gps.pos(valid, 2), ...
    'VariableNames', {'t', 'x', 'y'});
writetable(T_gps, fullfile(outdir, 'gps.csv'));

% ---- ground_truth.csv (optional) ----
if isfield(data, 'gt')
    gt = data.gt;
    theta = wrap_to_pi(gt.yaw(:));
    if isfield(gt, 'omega')
        omega = gt.omega(:);
    else
        omega = gradient(unwrap(gt.yaw(:)), gt.t(:));
    end
    T_gt = table(gt.t(:), gt.pos(:, 1), gt.pos(:, 2), gt.vel(:, 1), gt.vel(:, 2), theta, omega, ...
        'VariableNames', {'t', 'x', 'y', 'vx', 'vy', 'theta', 'omega'});
    writetable(T_gt, fullfile(outdir, 'ground_truth.csv'));
end

% ---- metadata.json ----
m = data.meta;
meta_out = struct();
meta_out.mode            = 'preset';
meta_out.preset_name     = 'figure8';
meta_out.equation        = m.description;
meta_out.duration_s      = double(data.imu.t(end) - data.imu.t(1));
meta_out.imu_hz          = double(m.imu_fs);
meta_out.gps_hz          = double(m.gps_fs);
meta_out.accel_noise_std = double(m.sigma_acc);
meta_out.gyro_noise_std  = double(m.sigma_gyro);
meta_out.gps_noise_std   = double(m.sigma_gps);
meta_out.seed            = double(m.seed);
meta_out.n_imu           = numel(data.imu.t);
meta_out.n_gps           = nnz(valid);

fid = fopen(fullfile(outdir, 'metadata.json'), 'w');
assert(fid ~= -1, 'export_baseline_csv:io', 'Cannot open metadata.json for writing');
fprintf(fid, '%s\n', jsonencode(meta_out));
fclose(fid);

fprintf('Exported CSV/JSON baseline dataset to %s\n', outdir);
end
