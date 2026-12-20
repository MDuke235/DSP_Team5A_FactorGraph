function data = load_dataset(path_in)
%LOAD_DATASET Load a 2D baseline dataset from a .mat file or a CSV/JSON directory.
%   data = load_dataset('path/to/dataset.mat')
%   data = load_dataset('path/to/csv_dataset_dir')
%
%   Supported formats:
%     1. Team-5A MATLAB .mat file containing fields: meta, imu, gps (and optional gt).
%     2. Shared CSV/JSON directory containing:
%          - imu.csv          (t, ax, ay, gyro)
%          - gps.csv          (t, x, y)
%          - metadata.json    (imu_hz, gps_hz, accel_noise_std, gyro_noise_std, gps_noise_std, ...)
%          - ground_truth.csv (optional: t, x, y, vx, vy, theta, omega)

path_in = char(path_in);

if isfolder(path_in)
    data = load_csv_dataset(path_in);
    return;
end

data = load(path_in);
required = {'meta', 'imu', 'gps'};
for k = 1:numel(required)
    if ~isfield(data, required{k})
        error('load_dataset:missingField', 'Dataset %s has no field "%s".', path_in, required{k});
    end
end
end

% =========================================================================
function data = load_csv_dataset(dir_path)
imu_file  = fullfile(dir_path, 'imu.csv');
gps_file  = fullfile(dir_path, 'gps.csv');
meta_file = fullfile(dir_path, 'metadata.json');
gt_file   = fullfile(dir_path, 'ground_truth.csv');

assert(isfile(imu_file),  'load_dataset:missingFile', 'Missing %s', imu_file);
assert(isfile(gps_file),  'load_dataset:missingFile', 'Missing %s', gps_file);
assert(isfile(meta_file), 'load_dataset:missingFile', 'Missing %s', meta_file);

% ---- IMU ----
T_imu    = readtable(imu_file);
imu.t    = double(T_imu.t(:));
imu.acc  = [double(T_imu.ax(:)), double(T_imu.ay(:))];
imu.gyro = double(T_imu.gyro(:));

% ---- GPS ----
T_gps     = readtable(gps_file);
gps.t     = double(T_gps.t(:));
gps.pos   = [double(T_gps.x(:)), double(T_gps.y(:))];
gps.valid = all(isfinite(gps.pos), 2);

% ---- Metadata ----
raw = jsondecode(fileread(meta_file));

dt_imu = median(diff(imu.t));
dt_gps = median(diff(gps.t));

meta.interface_version = '0.1.0';
meta.source_format     = 'csv_baseline_2d';
meta.description       = get_str(raw, {'equation', 'description', 'mode'}, 'CSV 2D baseline dataset');
meta.frame             = 'local ENU, planar (x=East, y=North); body: x forward, y left';
meta.units             = 'SI: m, s, rad, m/s, m/s^2, rad/s';
meta.seed              = get_num(raw, {'seed'}, 0);
meta.imu_fs            = get_num(raw, {'imu_hz', 'imu_fs'}, round(1 / dt_imu));
meta.gps_fs            = get_num(raw, {'gps_hz', 'gps_fs'}, round(1 / dt_gps));
meta.sigma_acc         = get_num(raw, {'accel_noise_std', 'sigma_acc'}, 0.15);
meta.sigma_gyro        = get_num(raw, {'gyro_noise_std', 'sigma_gyro'}, 0.02);
meta.sigma_gps         = get_num(raw, {'gps_noise_std', 'sigma_gps'}, 1.2);
meta.bias_acc_sigma    = get_num(raw, {'bias_acc_sigma', 'accel_bias_std'}, 0);
meta.bias_gyro_sigma   = get_num(raw, {'bias_gyro_sigma', 'gyro_bias_std'}, 0);

if isfield(raw, 'gps_outages') && ~isempty(raw.gps_outages)
    meta.gps_outages = double(raw.gps_outages);
else
    meta.gps_outages = zeros(0, 2);
end

if isfield(raw, 'init_state') && ~isempty(raw.init_state) && ...
   isfield(raw, 'init_sigma') && ~isempty(raw.init_sigma)
    meta.init_state = double(raw.init_state(:)).';
    meta.init_sigma = double(raw.init_sigma(:)).';
    meta.init_from_gps = false;
else
    % Self-initialize loose prior from valid GPS fixes (never reads gt)
    [x0, s0] = estimate_init_from_gps(gps, meta.sigma_gps);
    meta.init_state    = x0;
    meta.init_sigma    = s0;
    meta.init_from_gps = true;
end
meta.state_order = '[px py yaw vx vy]';

data.meta = meta;
data.imu  = imu;
data.gps  = gps;

% ---- Optional ground truth (evaluation only) ----
if isfile(gt_file)
    T_gt     = readtable(gt_file);
    gt.t     = double(T_gt.t(:));
    gt.pos   = [double(T_gt.x(:)), double(T_gt.y(:))];
    gt.vel   = [double(T_gt.vx(:)), double(T_gt.vy(:))];
    gt.yaw   = unwrap(double(T_gt.theta(:)));
    if ismember('omega', T_gt.Properties.VariableNames)
        gt.omega = double(T_gt.omega(:));
    end
    gt.bias  = [0 0 0];
    data.gt  = gt;
end
end

function [x0, s0] = estimate_init_from_gps(gps, sigma_gps)
idx = find(gps.valid);
p0  = gps.pos(idx(1), :);
v0  = [0 0];
if numel(idx) >= 2
    % Use up to first 3 valid GPS fixes for a less noisy initial velocity slope
    m = min(3, numel(idx));
    t_sub = gps.t(idx(1:m)) - gps.t(idx(1));
    p_sub = gps.pos(idx(1:m), :);
    if t_sub(end) > 0
        A = [ones(m, 1), t_sub(:)];
        coef = A \ p_sub;
        p0 = coef(1, :);
        v0 = coef(2, :);
    end
end
yaw0 = 0;
if norm(v0) > 0.2
    yaw0 = atan2(v0(2), v0(1));
end
x0 = [p0(1), p0(2), yaw0, v0(1), v0(2)];
sg = max(double(sigma_gps), 1.0);
s0 = [2*sg, 2*sg, pi, 10.0, 10.0];
end

function val = get_num(s, names, default_val)
val = default_val;
for k = 1:numel(names)
    if isfield(s, names{k}) && ~isempty(s.(names{k}))
        val = double(s.(names{k}));
        return;
    end
end
end

function val = get_str(s, names, default_val)
val = default_val;
for k = 1:numel(names)
    if isfield(s, names{k}) && ~isempty(s.(names{k}))
        val = char(string(s.(names{k})));
        return;
    end
end
end
