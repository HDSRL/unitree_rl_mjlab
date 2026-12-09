%% MAIN_G1_COOP_NMPC
% Closed-loop simulation of the centralized kinematic CBF-NMPC for two
% rigidly coupled Unitree G1 humanoids carrying a common payload.
%
% Plant model: ideal WBC tracking of the commanded task-space velocities
% (the note's nominal assumption), integrated with the same grasp-consistent
% discrete model, followed by the measurement-reconciliation step of
% Sec. 9.1 (projection onto the rigid-grasp manifold).
%
% Requirements: MATLAB R2016b+, CasADi >= 3.6 on the path, e.g.
%   addpath('/path/to/casadi-3.6.x-matlab');

clear; close all; clc;
import casadi.*

P = g1_params();
fprintf('Building NLP ... '); tic;
M = build_g1_nmpc(P);
fprintf('done (%.1f s), %d barrier constraints per node.\n', toc, M.nh);

nx = M.nx;  nu = M.nu;  N = P.N;  Ts = P.Ts;
nsim = round(P.Tsim/Ts);

x     = initial_state(P);
Xg    = repmat(x, 1, N+1);
Ug    = zeros(nu, N);
uprev = zeros(nu, 1);
LAM   = zeros(M.ng, 1);      % constraint multipliers, warm-started between solves

xlog = zeros(nx, nsim+1);  xlog(:,1) = x;
ulog = zeros(nu, nsim);
hlog = zeros(M.nh, nsim+1); hlog(:,1) = full(M.Hf(x));
glog = zeros(1, nsim);      % grasp residual of the model update (before projection)
tlog = zeros(1, nsim);
oklog = false(1, nsim);

for k = 1:nsim
    t   = (k-1)*Ts;
    REF = reference(P, t + (0:N)*Ts);

    ts = tic;
    try
        [Xs, Us, LAMs] = M.F(x, uprev, REF, Xg, Ug, LAM);   % one compiled call
        Xs = full(Xs);  Us = full(Us);  LAM = full(LAMs);
        oklog(k) = true;
    catch err
        % Fallback (Sec. 9.1, step 4): zero command = stop. It satisfies the
        % grasp equalities trivially. A validated fallback is needed on hardware.
        warning('NLP failed at t = %.2f s: %s', t, strtok(err.message, newline));
        Xs = repmat(x, 1, N+1);  Us = zeros(nu, N);  LAM = zeros(M.ng, 1);
    end
    tlog(k) = toc(ts);

    u0 = Us(:,1);                       % u1*, u2*, uo* (uo is not applied)

    % ---- plant: ideal task-space tracking over one interval
    xp = full(M.Fd(x, u0));
    glog(k) = norm(full(M.Gres(xp)), inf);

    % ---- measurement (+ optional noise) and reconciliation (Sec. 9.1, step 1)
    if P.sim.meas_noise > 0
        s = P.sim.meas_noise;
        xp(1:6)   = xp(1:6) + s*randn(6,1);
        xp(55:57) = xp(55:57) + s*randn(3,1);
        Ro = reshape(xp(58:66), 3, 3);
        Ro = expm(skew(s*randn(3,1)))*Ro;
        xp(58:66) = Ro(:);
    end
    x = project_to_grasp(xp, P);

    % ---- warm start by shifting
    Xg = [x, Xs(:,3:end), Xs(:,end)];
    Ug = [Us(:,2:end), Us(:,end)];
    uprev = u0;

    xlog(:,k+1) = x;  ulog(:,k) = u0;  hlog(:,k+1) = full(M.Hf(x));
    if mod(k, 20) == 0
        fprintf('t = %5.1f s | solve %.0f ms | min h = %+.3f | grasp res = %.1e\n', ...
            t+Ts, 1e3*tlog(k), min(hlog(:,k+1)), glog(k));
    end
end

fprintf('\nSolved %d/%d NLPs | median %.0f ms, mean %.0f ms, max %.0f ms\n', ...
    nnz(oklog), nsim, 1e3*median(tlog), 1e3*mean(tlog), 1e3*max(tlog));
fprintf('min_j,k h_j = %.4f | max model grasp residual = %.2e\n', ...
    min(hlog(:)), max(glog));

reflog = reference(P, (0:nsim)*Ts);          % payload reference at the state samples
plot_g1_results(P, M, xlog, ulog, hlog, glog, tlog, reflog, oklog);

%% ======================================================== local functions
function x = initial_state(P)
x = zeros(66, 1);
x(1:3)   = P.b1_0;
x(4:6)   = P.b2_0;
x(55:57) = P.po0;
x(58:66) = reshape(eye(3), 9, 1);
x = project_to_grasp(x, P);
end

function x = project_to_grasp(x, P)
% Re-orthonormalize Ro and place all hands on the rigid-grasp manifold.
po = x(55:57);
Ro = reshape(x(58:66), 3, 3);
[U, ~, V] = svd(Ro);
Ro = U*diag([1 1 det(U*V')])*V';
x(58:66) = Ro(:);
for h = 1:4
    o = 6 + (h-1)*12;
    x(o + (1:3)) = po + Ro*P.r(:,h);
    R = Ro*P.Q{h};
    x(o + (4:12)) = R(:);
end
end

function REF = reference(P, tvec)
% Quintic time-scaling of payload position and yaw; columns = [po_d; vec(Ro_d); uo_d]
REF = zeros(18, numel(tvec));
dp  = P.ref.pf - P.ref.p0;
for j = 1:numel(tvec)
    tau = min(max(tvec(j)/P.ref.Tf, 0), 1);
    s   = 10*tau^3 - 15*tau^4 + 6*tau^5;
    ds  = (30*tau^2 - 60*tau^3 + 30*tau^4)/P.ref.Tf;
    Rd  = Rz(s*P.ref.yawf);
    REF(:,j) = [P.ref.p0 + s*dp; Rd(:); ds*dp; 0; 0; ds*P.ref.yawf];
end
end

function R = Rz(a)
R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end

function S = skew(w)
S = [0 -w(3) w(2); w(3) 0 -w(1); -w(2) w(1) 0];
end
