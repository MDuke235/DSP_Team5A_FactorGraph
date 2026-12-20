function est = fg_ins_gps_2d(data, opts)
%FG_INS_GPS_2D Baseline factor-graph INS/GPS smoother for planar motion.
%   est = fg_ins_gps_2d(data)          default options
%   est = fg_ins_gps_2d(data, opts)    see "Options" below
%
%   Unknowns (one state node per GPS epoch k = 1..K, plus one global bias):
%       x_k = [px py yaw vx vy],   b = [b_ax b_ay b_g] (constant in baseline)
%
%   Factors (each is a weighted residual r = (prediction - measurement)/sigma):
%       prior on x_1        : x_1 - init_state
%       prior on b          : b - 0
%       IMU factor  k->k+1  : x_{k+1} - f(x_k, b, IMU samples in [t_k, t_{k+1}))
%       GPS factor  k       : p_k - z_k            (only where gps.valid)
%
%   Solver: Levenberg-Marquardt on the sparse nonlinear least-squares problem
%       min_X  sum_i rho( ||r_i(X)||^2 )
%   with numerical Jacobians for the IMU factor (simple and easy to check).
%
%   Options (fields of opts):
%       max_iter    [30]       maximum LM iterations
%       tol         [1e-6]     stop when max |dx| < tol
%       robust      ['none']   'none' or 'huber' (applied to GPS factors)
%       huber_k     [1.345]    Huber threshold in units of sigma
%       sigma_floor [0.02 0.02 1e-3 0.01 0.01]  minimum IMU-factor std
%       verbose     [true]

if nargin < 2, opts = struct(); end
opts = set_default(opts, 'max_iter', 30);
opts = set_default(opts, 'tol', 1e-6);
opts = set_default(opts, 'robust', 'none');
opts = set_default(opts, 'huber_k', 1.345);
opts = set_default(opts, 'sigma_floor', [0.02 0.02 1e-3 0.01 0.01]);
opts = set_default(opts, 'verbose', true);

meta = data.meta;
ctx.dt   = 1 / meta.imu_fs;
ctx.acc  = data.imu.acc;
ctx.gyro = data.imu.gyro;
ctx.idx  = round((data.gps.t - data.imu.t(1)) * meta.imu_fs) + 1;  % IMU sample of each epoch
ctx.K    = numel(ctx.idx);
ctx.z    = data.gps.pos;
ctx.valid = logical(data.gps.valid(:)) & all(isfinite(data.gps.pos), 2);
ctx.sigma_gps = meta.sigma_gps;

has_init = isfield(meta, 'init_state') && ~isempty(meta.init_state) && ...
           isfield(meta, 'init_sigma') && ~isempty(meta.init_sigma);
init_from_gps = (isfield(meta, 'init_from_gps') && logical(meta.init_from_gps)) || ~has_init;
if has_init
    ctx.x0_prior = meta.init_state(:).';
    ctx.sigma_x0 = meta.init_sigma(:).';
else
    [ctx.x0_prior, ctx.sigma_x0] = default_init_from_gps(data.gps, ctx.valid, ctx.sigma_gps);
end

ba_sig = get_meta_num(meta, 'bias_acc_sigma', 0);
bg_sig = get_meta_num(meta, 'bias_gyro_sigma', 0);
ctx.estimate_bias = (ba_sig > 0) || (bg_sig > 0);
if ctx.estimate_bias
    ctx.n       = 5*ctx.K + 3;
    ctx.sigma_b = 2 * [max(ba_sig, 1e-4), max(ba_sig, 1e-4), max(bg_sig, 1e-4)];
else
    ctx.n       = 5*ctx.K;
    ctx.sigma_b = [];
end
ctx.robust    = lower(opts.robust);
ctx.huber_k   = opts.huber_k;

% ---- IMU-factor uncertainty from white-noise propagation over each interval ----
%   velocity random walk : sigma_v   = sigma_acc  * sqrt(N) * dt
%   heading random walk  : sigma_yaw = sigma_gyro * sqrt(N) * dt
%   position (integrated): sigma_p   = sigma_v * T / sqrt(3)
Nk  = diff(ctx.idx);
Tk  = Nk * ctx.dt;
sv  = meta.sigma_acc  * sqrt(Nk) * ctx.dt;
sy  = meta.sigma_gyro * sqrt(Nk) * ctx.dt;
sp  = sv .* Tk / sqrt(3);
ctx.sigma_imu = max([sp sp sy sv sv], repmat(opts.sigma_floor, ctx.K-1, 1));

% ---- initial guess ----
X = zeros(ctx.n, 1);
if init_from_gps
    % Seed nodes from GPS trajectory so LM starts near the basin of attraction
    X(1:5*ctx.K) = seed_nodes_from_gps(data.gps.t, ctx.z, ctx.valid);
else
    % Original baseline: dead reckoning from the prior, zero bias
    X(1:5) = ctx.x0_prior;
    for k = 1:ctx.K-1
        s = ctx.idx(k):ctx.idx(k+1)-1;
        X(sid(k+1)) = imu_propagate_2d(X(sid(k)).', [0 0 0], ctx.acc(s,:), ctx.gyro(s), ctx.dt);
    end
end

% ---- Levenberg-Marquardt ----
lambda = 1e-3;
[r, J, cost] = build_system(X, ctx, true);
for it = 1:opts.max_iter
    H  = J.' * J;
    g  = J.' * r;
    D  = spdiags(diag(H), 0, ctx.n, ctx.n);
    dx = -(H + lambda*D) \ g;
    Xn = X + dx;
    [~, ~, cost_new] = build_system(Xn, ctx, false);
    if cost_new < cost
        X = Xn;
        lambda = max(lambda/10, 1e-9);
        [r, J, cost] = build_system(X, ctx, true);
        if opts.verbose
            fprintf('  LM it %2d  cost %12.4f  max|dx| %.2e  lambda %.1e\n', it, cost, max(abs(dx)), lambda);
        end
        if max(abs(dx)) < opts.tol, break; end
    else
        lambda = lambda * 10;
        if lambda > 1e10, break; end
    end
end

% ---- outputs ----
S = reshape(X(1:5*ctx.K), 5, ctx.K).';
est.t    = data.gps.t;
est.pos  = S(:, 1:2);
est.yaw  = wrap_to_pi(S(:, 3));
est.vel  = S(:, 4:5);
if ctx.estimate_bias
    est.bias = X(end-2:end).';
else
    est.bias = [0 0 0];
end
est.method = sprintf('fg_ins_gps_2d (robust=%s)', ctx.robust);
est.info.iterations = it;
est.info.final_cost = cost;
est.info.n_gps_used = nnz(ctx.valid);

% marginal standard deviations from the information matrix H = J'J
H = J.' * J;
if ctx.n <= 6000
    P = inv(full(H));
    dP = diag(P);
    est.pos_std = sqrt([dP(1:5:5*ctx.K) dP(2:5:5*ctx.K)]);
    if ctx.estimate_bias
        est.bias_std = sqrt(dP(end-2:end)).';
    else
        est.bias_std = [0 0 0];
    end
end
end

% =========================================================================
function c = sid(k)
%SID Column indices of state node k in the unknown vector.
c = 5*(k-1) + (1:5);
end

function [r, J, cost] = build_system(X, ctx, needJ)
%BUILD_SYSTEM Stack all weighted residuals and (optionally) the sparse Jacobian.
K = ctx.K;  n = ctx.n;
nv = nnz(ctx.valid);
if ctx.estimate_bias
    bcol = n-2:n;
    b    = X(bcol).';
    m    = 5 + 3 + 5*(K-1) + 2*nv;
    nt   = 25 + 9 + 65*(K-1) + 4*nv;
else
    bcol = [];
    b    = [0 0 0];
    m    = 5 + 5*(K-1) + 2*nv;
    nt   = 25 + 50*(K-1) + 4*nv;
end
r  = zeros(m, 1);
I = zeros(nt, 1);  Jc = zeros(nt, 1);  V = zeros(nt, 1);
row = 0;  t = 0;
cost_gps = 0;

% --- prior on x_1 ---
e = X(1:5).' - ctx.x0_prior;  e(3) = wrap_to_pi(e(3));
r(row+(1:5)) = e ./ ctx.sigma_x0;
if needJ, add_block(row+(1:5), 1:5, diag(1 ./ ctx.sigma_x0)); end
row = row + 5;

% --- prior on bias (only when bias estimation is enabled) ---
if ctx.estimate_bias
    r(row+(1:3)) = b ./ ctx.sigma_b;
    if needJ, add_block(row+(1:3), bcol, diag(1 ./ ctx.sigma_b)); end
    row = row + 3;
end

% --- IMU factors ---
epsd = 1e-6;
for k = 1:K-1
    s   = ctx.idx(k):ctx.idx(k+1)-1;
    xk  = X(sid(k)).';  xn = X(sid(k+1)).';
    f   = imu_propagate_2d(xk, b, ctx.acc(s,:), ctx.gyro(s), ctx.dt);
    e   = xn - f;  e(3) = wrap_to_pi(e(3));
    w   = 1 ./ ctx.sigma_imu(k, :);
    r(row+(1:5)) = (e .* w).';
    if needJ
        Wd = diag(w);
        if ctx.estimate_bias
            y  = [xk b];
            Jf = zeros(5, 8);
            for j = 1:8                               % numerical df/d[x_k, b]
                yp = y;  yp(j) = yp(j) + epsd;
                Jf(:, j) = (imu_propagate_2d(yp(1:5), yp(6:8), ctx.acc(s,:), ctx.gyro(s), ctx.dt) - f).' / epsd;
            end
            add_block(row+(1:5), sid(k+1), Wd);       % d e / d x_{k+1} = I
            add_block(row+(1:5), sid(k),   -Wd*Jf(:,1:5));
            add_block(row+(1:5), bcol,     -Wd*Jf(:,6:8));
        else
            Jf = zeros(5, 5);
            for j = 1:5                               % numerical df/dx_k
                xkp = xk;  xkp(j) = xkp(j) + epsd;
                Jf(:, j) = (imu_propagate_2d(xkp, b, ctx.acc(s,:), ctx.gyro(s), ctx.dt) - f).' / epsd;
            end
            add_block(row+(1:5), sid(k+1), Wd);
            add_block(row+(1:5), sid(k),   -Wd*Jf);
        end
    end
    row = row + 5;
end

% --- GPS factors (optionally robust) ---
for k = find(ctx.valid).'
    c = sid(k);
    e = (X(c(1:2)).' - ctx.z(k, :)) / ctx.sigma_gps;
    en = norm(e);
    if strcmp(ctx.robust, 'huber') && en > ctx.huber_k
        sw = sqrt(ctx.huber_k / en);                  % IRLS weight sqrt(w)
        cost_gps = cost_gps + ctx.huber_k*en - 0.5*ctx.huber_k^2;
    else
        sw = 1;
        cost_gps = cost_gps + 0.5*en^2;
    end
    r(row+(1:2)) = sw * e.';
    if needJ, add_block(row+(1:2), c(1:2), sw*eye(2)/ctx.sigma_gps); end
    row = row + 2;
end

ng = 2*nv;
cost = 0.5*sum(r(1:end-ng).^2) + cost_gps;
if needJ
    J = sparse(I(1:t), Jc(1:t), V(1:t), m, n);
else
    J = [];
end

    function add_block(rows, cols, B)
        [rr, cc] = ndgrid(rows, cols);
        q = numel(B);
        I(t+(1:q))  = rr(:);
        Jc(t+(1:q)) = cc(:);
        V(t+(1:q))  = B(:);
        t = t + q;
    end
end

function s = set_default(s, name, value)
if ~isfield(s, name) || isempty(s.(name)), s.(name) = value; end
end

function v = get_meta_num(meta, name, default_val)
if isfield(meta, name) && ~isempty(meta.(name))
    v = double(meta.(name));
else
    v = default_val;
end
end

function [x0, s0] = default_init_from_gps(gps, valid, sigma_gps)
idx = find(valid);
p0  = gps.pos(idx(1), :);
v0  = [0 0];
if numel(idx) >= 2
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
if norm(v0) > 0.2, yaw0 = atan2(v0(2), v0(1)); end
x0 = [p0(1), p0(2), yaw0, v0(1), v0(2)];
sg = max(double(sigma_gps), 1.0);
s0 = [2*sg, 2*sg, pi, 10.0, 10.0];
end

function X0 = seed_nodes_from_gps(t_gps, z, valid)
K = numel(t_gps);
idx = find(valid);
p = zeros(K, 2);
p(:, 1) = interp1(t_gps(idx), z(idx, 1), t_gps, 'linear', 'extrap');
p(:, 2) = interp1(t_gps(idx), z(idx, 2), t_gps, 'linear', 'extrap');
v = zeros(K, 2);
for k = 1:K
    k0 = max(1, k - 1);
    k1 = min(K, k + 1);
    dt = t_gps(k1) - t_gps(k0);
    if dt > 0
        v(k, :) = (p(k1, :) - p(k0, :)) / dt;
    end
end
yaw = zeros(K, 1);
for k = 1:K
    if norm(v(k, :)) > 0.2
        yaw(k) = atan2(v(k, 2), v(k, 1));
    elseif k > 1
        yaw(k) = yaw(k - 1);
    end
end
yaw = unwrap(yaw);
S0 = [p, yaw, v];
X0 = reshape(S0.', [], 1);
end
