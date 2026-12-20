function out_csv = export_estimate_csv(data, est, out_csv)
%EXPORT_ESTIMATE_CSV Export 2D estimate to CSV aligned to IMU timestamps.
%   out_csv = export_estimate_csv(data, est, out_csv)
%
%   Writes columns: t,x,y,vx,vy,theta (matching Group-5B baseline_evaluator.py).
%   Between consecutive GPS keyframes [t_k, t_{k+1}], states are propagated with
%   IMU measurements and linearly blended at the interval endpoint so the
%   trajectory stays smooth and passes exactly through every keyframe estimate.

t_imu = data.imu.t(:);
N     = numel(t_imu);
dt    = 1 / data.meta.imu_fs;

if isfield(est, 'bias') && ~isempty(est.bias)
    b = est.bias(:).';
else
    b = [0 0 0];
end

K   = numel(est.t);
idx = round((est.t(:) - t_imu(1)) * data.meta.imu_fs) + 1;
idx = max(1, min(N, idx));

pos = zeros(N, 2);
vel = zeros(N, 2);
yaw = zeros(N, 1);

est_yaw_unwrapped = unwrap(est.yaw(:));

for k = 1:K-1
    i0 = idx(k);
    i1 = idx(k+1);
    M  = i1 - i0;
    if M <= 0, continue; end

    xk = [est.pos(k, :), est_yaw_unwrapped(k), est.vel(k, :)];
    xn = [est.pos(k+1, :), est_yaw_unwrapped(k+1), est.vel(k+1, :)];

    fwd = zeros(M + 1, 5);
    fwd(1, :) = xk;
    for j = 1:M
        s = i0 + j - 1;
        fwd(j + 1, :) = imu_propagate_2d(fwd(j, :), b, data.imu.acc(s, :), data.imu.gyro(s), dt);
    end

    % Linear correction across the interval so endpoint matches xn exactly
    diff_end = xn - fwd(end, :);
    diff_end(3) = wrap_to_pi(diff_end(3));
    alpha = (0:M).' / M;
    blended = fwd + alpha * diff_end;

    pos(i0:i1, :) = blended(:, 1:2);
    yaw(i0:i1)    = blended(:, 3);
    vel(i0:i1, :) = blended(:, 4:5);
end

% Handle any trailing IMU samples after the last GPS epoch
if idx(end) < N
    x_cur = [est.pos(end, :), est_yaw_unwrapped(end), est.vel(end, :)];
    pos(idx(end), :) = x_cur(1:2);
    yaw(idx(end))    = x_cur(3);
    vel(idx(end), :) = x_cur(4:5);
    for s = idx(end):N-1
        x_cur = imu_propagate_2d(x_cur, b, data.imu.acc(s, :), data.imu.gyro(s), dt);
        pos(s + 1, :) = x_cur(1:2);
        yaw(s + 1)    = x_cur(3);
        vel(s + 1, :) = x_cur(4:5);
    end
end

theta = wrap_to_pi(yaw);

outdir = fileparts(char(out_csv));
if ~isempty(outdir) && ~isfolder(outdir)
    mkdir(outdir);
end

T = table(t_imu, pos(:, 1), pos(:, 2), vel(:, 1), vel(:, 2), theta, ...
    'VariableNames', {'t', 'x', 'y', 'vx', 'vy', 'theta'});
writetable(T, char(out_csv));
fprintf('Exported IMU-rate estimate to %s (%d rows)\n', char(out_csv), N);
end
