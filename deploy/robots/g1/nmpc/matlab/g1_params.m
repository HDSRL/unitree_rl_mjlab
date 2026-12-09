function P = g1_params()
%G1_PARAMS  Parameters for the centralized kinematic CBF-NMPC of two
%   rigidly coupled Unitree G1 humanoids carrying a common payload.
%
%   Hand ordering used everywhere:  h = 1:(1,L)  2:(1,R)  3:(2,L)  4:(2,R)
%   All geometry below is a NOMINAL placeholder (envelopes, workspace
%   ellipsoids, limits) and must be identified for the actual loaded G1.

%% Horizon / simulation
P.Ts   = 0.10;          % sampling time [s]
P.N    = 20;            % prediction horizon (2 s)
P.Tsim = 30;            % closed-loop simulation length [s]

%% Robots
P.zbar = [0.75 0.75];   % constant pelvis heights [m]
P.rob  = [1 1 2 2];     % robot index of each hand
P.side = [0 1 0 1];     % 0 = left, 1 = right
P.b1_0 = [-0.60; 0; 0]; % initial base poses (x, y, psi)
P.b2_0 = [ 0.60; 0; pi];

%% Payload and rigid grasps (Fig. 2 of the note)
P.box  = [0.25 0.20 0.05];               % payload half-dimensions [m]
P.po0  = [0; 0; 0.85];                   % initial payload position
P.r    = [-0.25 -0.25  0.25  0.25;       % grasp positions in payload frame
           0.20 -0.20 -0.20  0.20;
           0     0     0     0   ];
P.Q    = {eye(3), eye(3), Rz(pi), Rz(pi)};  % grasp orientations in payload frame

%% Preferred pelvis-relative hand poses and workspace ellipsoids (Sec. 4.1)
xiL = [0.35;  0.20; 0.10];
xiR = [0.35; -0.20; 0.10];
P.xibar = [xiL xiR xiL xiR];
P.Rbar  = {eye(3), eye(3), eye(3), eye(3)};
ax      = [0.15 0.12 0.12];              % ellipsoid semi-axes [m]
P.Pws   = repmat({diag(1./ax.^2)}, 1, 4);

%% Collision envelopes (Sec. 5)
P.torso_off = [0; 0; 0.25];  % torso sphere center in pelvis frame
P.rhoH = 0.05;  P.rhoT = 0.17;  P.delI = 0.05;          % Type I
P.a    = [ 0.125  0.125 -0.125 -0.125;                  % Type II payload spheres
           0.10  -0.10   0.10  -0.10;
           0      0      0      0    ];
P.rhom = 0.17;  P.delII = 0.05;
P.delIII = 0.05;                                         % Type III
P.use_base_cbf = true;                                   % Type V (extra): base-obstacle, base-base
P.rhoB = 0.25;  P.delV = 0.05;

%% Static obstacles: spheres (Types II, III), vertical cylinders (Type V)
% P.obs  = [1.50  3.00;
%           0.45 -0.50;
%           0.85  0.85];
% P.rhol = [0.20 0.20];

P.obs  = [1.50  3.00  2.20  0.8;      % x
          0.45 -0.50 -0.70  0.55;      % y  (obstacle 4 moved from 0.45 so the start is safe)
          0.85  0.85  0.85  0.85];    % z (height of the sphere center)
P.rhol = [0.20  0.20  0.15  0.2];    % radii

%% Discrete CBF decay rates beta_j in (0,1], per class I..V
P.beta = [0.3 0.3 0.3 0.3 0.3];

%% Command bounds
P.uB_lb  = [-0.40; -0.30; -0.80];         % base (vx, vy, wz), body frame
P.uB_ub  = [ 0.60;  0.30;  0.80];
P.uo_max = [0.5; 0.5; 0.5; 0.6; 0.6; 0.6];% virtual payload twist limits
P.cmd_max = repmat([0.6; 0.6; 0.6; 1.5; 1.5; 1.5], 4, 1); % pelvis-frame hand cmds

%% Cost weights (eqs. 25-26, 36)
P.Qo  = diag([40 40 40 10 10 10]);
P.Wo  = 0.05*eye(6);
P.Qh  = diag([5 5 5 0.5 0.5 0.5]);       % per-hand manipulation error weight
P.WB  = diag([0.2 0.2 0.2]);
P.WH  = 0.01*eye(6);
P.wdu = [ones(3,1); 0.05*ones(12,1); ones(3,1); 0.05*ones(12,1); 0.5*ones(6,1)];
P.wT  = 10;                               % terminal cost scale

%% Payload reference: quintic time-scaling from p0 to pf with yaw ramp
P.ref.p0   = P.po0;
P.ref.pf   = [4.0; 0; 0.85];
P.ref.yawf = pi/4;
P.ref.Tf   = 24;

%% Simulation options
P.sim.meas_noise = 0.0;     % std of base/payload pose measurement noise [m, rad]

%% Plotting
P.plot.save = false;        % true: export vector PDFs of all figures
P.plot.dir  = 'figures_out';

%% IPOPT
P.ipopt.max_iter = 50;      % cap; a solve that hits it triggers the fallback
P.ipopt.tol = 1e-4;
% P.ipopt.linear_solver = 'ma27';   % uncomment if HSL (MA27/MA57) is installed
end

function R = Rz(a)
R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end
