function M = build_g1_nmpc(P)
%BUILD_G1_NMPC  Builds the centralized kinematic CBF-NMPC (eqs. 36-37) with
%   CasADi Opti / IPOPT, multiple shooting.
%
%   State  x (66):  [b1(3); b2(3); p1L(3); vec(R1L)(9); p1R; R1R; p2L; R2L;
%                    p2R; R2R; po(3); vec(Ro)(9)]
%   Input  u (36):  [uB1(3); u1L(6); u1R(6); uB2(3); u2L(6); u2R(6); uo(6)]
%                   hand/payload twists = [linear velocity; spatial angular velocity]
%
%   Returns M with the Opti object, the compiled solver call M.F, and CasADi
%   Functions (Fd, Hf, Geq, Cmd, Gres) reused by the simulation.

import casadi.*

nx = 66;  nu = 36;  N = P.N;  Ts = P.Ts;
x = SX.sym('x', nx);
u = SX.sym('u', nu);
S = unpack(x);
uo = u(31:36);  vo = uo(1:3);  wo = uo(4:6);

%% 1) Constraint-consistent discrete-time model (eqs. 29-33)
bn = cell(1,2);
for i = 1:2
    uB  = u((i-1)*15 + (1:3));
    psi = S.b{i}(3);
    Bi  = [cos(psi) -sin(psi) 0; sin(psi) cos(psi) 0; 0 0 1];
    bn{i} = S.b{i} + Ts*Bi*uB;                                   % (29)
end
[Ek, Gk] = so3_exp(Ts*wo);          % Ek = exp(Ts*wo^), Gk = Ek - I - Ts*wo^
pon = S.po + Ts*vo;                                              % (30)
Ron = Ek*S.Ro;                                                   % (31)
hn = cell(1,4);
for h = 1:4
    uh = hand_u(u, h, P);
    Eh = so3_exp(Ts*uh(4:6));
    pn = S.pH{h} + Ts*uh(1:3) + Gk*S.Ro*P.r(:,h);                % (33)
    Rn = Eh*S.RH{h};                                             % (32)
    hn{h} = [pn; Rn(:)];
end
xn = vertcat(bn{1}, bn{2}, hn{:}, pon, Ron(:));
Fd = Function('Fd', {x,u}, {xn});

%% 2) Grasp velocity equalities  S*u_i = A_i(q_o)*u_o  (eqs. 9-10)
geq = SX.zeros(0,1);
for h = 1:4
    uh = hand_u(u, h, P);
    Ar = S.Ro*P.r(:,h);
    geq = [geq; uh(1:3) - (vo - hat(Ar)*wo); uh(4:6) - wo];      %#ok<AGROW>
end
Geq = Function('Geq', {x,u}, {geq});

%% 3) Node-level grasp residual (monitored, not imposed; Sec. 8)
gres = SX.zeros(0,1);
for h = 1:4
    Re = (S.Ro*P.Q{h})'*S.RH{h};
    gres = [gres; S.pH{h} - S.po - S.Ro*P.r(:,h); 0.5*vee(Re - Re')]; %#ok<AGROW>
end
Gres = Function('Gres', {x}, {gres});

%% 4) Hand commands in the WBC (pelvis) frame (eq. 6), for bounds
cmd = SX.zeros(0,1);
for h = 1:4
    i  = P.rob(h);
    uB = u((i-1)*15 + (1:3));
    uh = hand_u(u, h, P);
    [pB, RB] = pelvis(S.b{i}, P.zbar(i));
    pBdot = RB*[uB(1); uB(2); 0];
    wB    = [0; 0; uB(3)];
    xidot = RB'*(uh(1:3) - pBdot - hat(wB)*(S.pH{h} - pB));
    wrel  = RB'*(uh(4:6) - wB);
    cmd = [cmd; xidot; wrel];                                     %#ok<AGROW>
end
Cmd = Function('Cmd', {x,u}, {cmd});

%% 5) Barrier functions h(q) (Secs. 5-6, plus Type V)
L  = size(P.obs, 2);
Mo = size(P.a, 2);
hv = SX.zeros(0,1);  beta = [];  cls = [];
% Type I: hand-torso
for h = 1:4
    i = P.rob(h);
    [pB, RB] = pelvis(S.b{i}, P.zbar(i));
    d = S.pH{h} - (pB + RB*P.torso_off);
    hv = [hv; d'*d - (P.rhoH + P.rhoT + P.delI)^2];               %#ok<AGROW>
    beta(end+1,1) = P.beta(1);  cls(end+1,1) = 1;                 %#ok<AGROW>
end
% Type II: payload-obstacle
for l = 1:L
    for m = 1:Mo
        d = S.po + S.Ro*P.a(:,m) - P.obs(:,l);
        hv = [hv; d'*d - (P.rhom + P.rhol(l) + P.delII)^2];       %#ok<AGROW>
        beta(end+1,1) = P.beta(2);  cls(end+1,1) = 2;             %#ok<AGROW>
    end
end
% Type III: hand-obstacle
for h = 1:4
    for l = 1:L
        d = S.pH{h} - P.obs(:,l);
        hv = [hv; d'*d - (P.rhoH + P.rhol(l) + P.delIII)^2];      %#ok<AGROW>
        beta(end+1,1) = P.beta(3);  cls(end+1,1) = 3;             %#ok<AGROW>
    end
end
% Type IV: hand workspace ellipsoid (pelvis frame)
for h = 1:4
    i = P.rob(h);
    [pB, RB] = pelvis(S.b{i}, P.zbar(i));
    e = RB'*(S.pH{h} - pB) - P.xibar(:,h);
    hv = [hv; 1 - e'*P.Pws{h}*e];                                 %#ok<AGROW>
    beta(end+1,1) = P.beta(4);  cls(end+1,1) = 4;                 %#ok<AGROW>
end
% Type V (extra): base-obstacle (vertical cylinders) and base-base
if P.use_base_cbf
    for i = 1:2
        for l = 1:L
            d = S.b{i}(1:2) - P.obs(1:2,l);
            hv = [hv; d'*d - (P.rhoB + P.rhol(l) + P.delV)^2];    %#ok<AGROW>
            beta(end+1,1) = P.beta(5);  cls(end+1,1) = 5;         %#ok<AGROW>
        end
    end
    d = S.b{1}(1:2) - S.b{2}(1:2);
    hv = [hv; d'*d - (2*P.rhoB + P.delV)^2];
    beta(end+1,1) = P.beta(5);  cls(end+1,1) = 5;
end
Hf = Function('Hf', {x}, {hv});
nh = numel(beta);

%% 6) Stage and terminal costs (eqs. 25-26, 36)
ref = SX.sym('ref', 18);                 % [po_d(3); vec(Ro_d)(9); uo_d(6)]
pod = ref(1:3);  Rod = reshape(ref(4:12), 3, 3);  uod = ref(13:18);
Re  = Rod'*S.Ro;
eo  = [S.po - pod; 0.5*vee(Re - Re')];   % smooth Log approximation (exact to 1st order)
lx  = eo'*P.Qo*eo;
lu  = (uo - uod)'*P.Wo*(uo - uod);
for h = 1:4
    i = P.rob(h);
    [pB, RB] = pelvis(S.b{i}, P.zbar(i));
    Rrel = P.Rbar{h}'*RB'*S.RH{h};
    eh = [RB'*(S.pH{h} - pB) - P.xibar(:,h); 0.5*vee(Rrel - Rrel')];
    lx = lx + eh'*P.Qh*eh;
end
for i = 1:2
    ui = u((i-1)*15 + (1:15));
    lu = lu + ui'*blkdiag(P.WB, P.WH, P.WH)*ui;
end
Lx = Function('Lx', {x,ref}, {lx});
Lu = Function('Lu', {x,u,ref}, {lu});

%% 7) NLP (eq. 36-37), multiple shooting
opti  = casadi.Opti();
X     = opti.variable(nx, N+1);
U     = opti.variable(nu, N);
x0    = opti.parameter(nx, 1);
uprev = opti.parameter(nu, 1);
REF   = opti.parameter(18, N+1);

WdU   = diag(P.wdu);
idxB  = [1:3, 16:18, 31:36];
lbB   = [P.uB_lb; P.uB_lb; -P.uo_max];
ubB   = [P.uB_ub; P.uB_ub;  P.uo_max];

J = 0;
opti.subject_to(X(:,1) == x0);
for k = 1:N
    xk = X(:,k);  uk = U(:,k);
    if k == 1, du = uk - uprev; else, du = uk - U(:,k-1); end
    J = J + Ts*(Lx(xk, REF(:,k)) + Lu(xk, uk, REF(:,k)) + du'*WdU*du);

    opti.subject_to(X(:,k+1) == Fd(xk, uk));          % model (grasp-consistent)
    opti.subject_to(Geq(xk, uk) == 0);                % S u_i = A_i(q_o) u_o
    opti.subject_to(lbB <= uk(idxB) <= ubB);          % U_i (base), U_o
    opti.subject_to(-P.cmd_max <= Cmd(xk, uk) <= P.cmd_max);  % U_i (hands, WBC frame)

    hk  = Hf(xk);
    hk1 = Hf(X(:,k+1));
    opti.subject_to(hk1 >= (1 - beta).*hk);           % discrete CBF (also implies h >= 0
                                                      % at all nodes whenever h(q_0) >= 0)
    % NOTE: no separate h(q_k) >= 0 rows and no h(q_0) >= 0 (q_0 is measured, not decided).
end
J = J + P.wT*Lx(X(:,N+1), REF(:,N+1));
opti.minimize(J);

opts = struct('expand', true, 'print_time', false, 'error_on_fail', true);
opts.ipopt.print_level     = 0;
opts.ipopt.sb              = 'yes';
opts.ipopt.max_iter        = P.ipopt.max_iter;
opts.ipopt.tol             = P.ipopt.tol;
opts.ipopt.acceptable_tol  = 1e-3;
opts.ipopt.acceptable_iter = 3;
% Warm start: stay close to the shifted previous primal-dual solution.
% (Requires passing the previous multipliers; see M.F below.)
opts.ipopt.warm_start_init_point      = 'yes';
opts.ipopt.mu_init                    = 1e-4;
opts.ipopt.warm_start_bound_push      = 1e-6;
opts.ipopt.warm_start_mult_bound_push = 1e-6;
if isfield(P.ipopt, 'linear_solver')
    opts.ipopt.linear_solver = P.ipopt.linear_solver;   % e.g. 'ma27' if HSL is installed
end
opti.solver('ipopt', opts);

% Compiled solver call without Opti overhead:
%   [X, U, lam] = F(x0, uprev, REF, X_guess, U_guess, lam_guess)
% Failed solves throw an error (error_on_fail = true).
F = opti.to_function('nmpc', {x0, uprev, REF, X, U, opti.lam_g}, {X, U, opti.lam_g});
ng = size(opti.lam_g, 1);

M = struct('opti',opti, 'F',F, 'ng',ng, 'X',X, 'U',U, 'x0',x0, 'uprev',uprev, ...
           'REF',REF, 'Fd',Fd, 'Hf',Hf, 'Geq',Geq, 'Cmd',Cmd, 'Gres',Gres, ...
           'nx',nx, 'nu',nu, 'nh',nh, 'cls',cls, 'beta',beta);
end

%% ---------------------------------------------------------------- helpers
function S = unpack(x)
S.b = {x(1:3), x(4:6)};
S.pH = cell(1,4);  S.RH = cell(1,4);
for h = 1:4
    o = 6 + (h-1)*12;
    S.pH{h} = x(o + (1:3));
    S.RH{h} = reshape(x(o + (4:12)), 3, 3);
end
S.po = x(55:57);
S.Ro = reshape(x(58:66), 3, 3);
end

function uh = hand_u(u, h, P)
i  = P.rob(h);
uh = u((i-1)*15 + 3 + 6*P.side(h) + (1:6));
end

function [pB, RB] = pelvis(b, zbar)
pB = [b(1); b(2); zbar];
RB = [cos(b(3)) -sin(b(3)) 0; sin(b(3)) cos(b(3)) 0; 0 0 1];
end

function [E, G] = so3_exp(W)
% Rodrigues formula with a smooth small-angle branch (no NaN gradients).
% E = exp(W^),  G = E - I - W^
import casadi.*
th2   = W'*W;
small = th2 < 1e-8;
th    = sqrt(if_else(small, 1, th2));
A = if_else(small, 1 - th2/6 + th2^2/120,  sin(th)/th);
B = if_else(small, 0.5 - th2/24 + th2^2/720, (1 - cos(th))/th^2);
K = hat(W);
K2 = K*K;
E = eye(3) + A*K + B*K2;
G = (A - 1)*K + B*K2;
end

function S = hat(w)
S = [0, -w(3), w(2); w(3), 0, -w(1); -w(2), w(1), 0];
end

function w = vee(S)
w = [S(3,2); S(1,3); S(2,1)];
end
