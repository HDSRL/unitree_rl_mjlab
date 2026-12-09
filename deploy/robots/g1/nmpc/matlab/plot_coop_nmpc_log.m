function plot_coop_nmpc_log(csvFile, outDir)
%PLOT_COOP_NMPC_LOG  Plots a log of the C++ coordinator g1_coop_nmpc with the advisor's
%   plot_g1_results.m (figures 1-5, unchanged), plus for runs with the MuJoCo G1s:
%   figure 6, commanded vs measured base velocities, real palms vs the model's grasp points,
%   box roll/pitch and heights; figure 7, the arms: palm commands to the RL policy vs the
%   palm poses it reached (pelvis frame).
%
%   plot_coop_nmpc_log('../../log/coop_nmpc/sim_2026-12-09_01-00-00.csv')
%   plot_coop_nmpc_log(csvFile, outDir)   % also saves PNG + PDF of every figure in outDir
%
%   The log has one row per NMPC step: t, ok, solve_ms, iters, x(66), u(36), h(49),
%   gres, ref(18), [extras]. The last row holds the final state (u = NaN).
%   Real-time runs are not exactly every Ts, so rows are resampled onto the Ts grid
%   (the latest row at or before each grid time), as plot_g1_results assumes t = k*Ts.
%
%   Needs CasADi on the MATLAB path (build_g1_nmpc gives M.Cmd and M.cls).

if nargin < 2, outDir = ''; end
casadiDir = '/home/trec/WorkRaj/matlab_legged/Library/casadi_3_7/casadi-3.7.0-linux64-matlab2018b';
if exist(casadiDir, 'dir'), addpath(casadiDir); end
addpath(fileparts(mfilename('fullpath')));

P = g1_params();
T = readtable(csvFile, 'VariableNamingRule', 'preserve');
col = @(prefix, n) T{:, arrayfun(@(i) sprintf('%s%d', prefix, i), 0:n-1, 'UniformOutput', false)}';
t   = T.t';
X   = col('x', 66);
U   = col('u', 36);
REF = col('ref', 18);
nrow = numel(t);

% Scenario: the C++ solver has K obstacle slots (nh = 9 + 10 K barriers, in the order of
% build_g1_nmpc.m). Build M with K placeholder obstacles so M.cls matches the logged h; then
% draw the scenario's real obstacles (side file <log>_obstacles.csv) and its goal.
names = T.Properties.VariableNames;
nh = nnz(~cellfun(@isempty, regexp(names, '^h\d+$')));
K = (nh - 9)/10;
P.obs = repmat([100; 100; 0.85], 1, K);  P.rhol = 0.1*ones(1, K);
% Grasp layout of the run (side file <log>_layout.csv): grasp points r, preferred hand poses
% xibar and the box size, when they differ from g1_params.m (e.g. the side_palm layout).
layoutFile = strrep(csvFile, '.csv', '_layout.csv');
if exist(layoutFile, 'file')
    Lay = readmatrix(layoutFile);              % rows: hands 1..4; columns: hand, r(3), xibar(3), box half(3)
    P.r = Lay(:, 2:4)';  P.xibar = Lay(:, 5:7)';  P.box = Lay(1, 8:10);
end
M = build_g1_nmpc(P);
obsFile = strrep(csvFile, '.csv', '_obstacles.csv');
if exist(obsFile, 'file')
    O = readmatrix(obsFile);
    P.obs = O(:, 1:3)';  P.rhol = O(:, 4)';
else
    P0 = g1_params();  P.obs = P0.obs;  P.rhol = P0.rhol;   % old logs: the advisor's obstacles
end
H = col('h', nh);
P.ref.pf = REF(1:3, end);
moving = find(vecnorm(diff(REF(1:12, :), 1, 2)) > 1e-6, 1, 'last');  % reference (pose) stops here
if ~isempty(moving), P.ref.Tf = t(moving + 1) - t(1); end
Ts = P.Ts;

% ---- resample onto t0, t0 + Ts, ... (zero-order hold)
t0 = t(1);
nsim = floor((t(end) - t0)/Ts + 1e-6);
idx = zeros(1, nsim+1);
for j = 0:nsim
    idx(j+1) = find(t <= t0 + j*Ts + 1e-6, 1, 'last');
end
idx(end) = nrow;                       % final state
uidx = min(idx(1:end-1), nrow - 1);    % rows that carry an input

xlog   = X(:, idx);
ulog   = U(:, uidx);
hlog   = H(:, idx);
glog   = T.gres(uidx)';
tlog   = T.solve_ms(uidx)'/1e3;
reflog = REF(:, idx);
oklog  = T.ok(uidx)' == 1;
% A grid point that repeats the previous row (a solve longer than Ts) is not a new solve:
% NaN keeps it out of the solve-time plot.
dup = [false, diff(uidx) == 0];
tlog(dup) = NaN;

fprintf('%s: %d NMPC steps (%d rows), %d/%d solved, solve median %.0f ms, max %.0f ms\n', ...
    csvFile, nsim, nrow, nnz(T.ok(1:end-1) == 1), nrow-1, median(T.solve_ms(1:end-1)), max(T.solve_ms(1:end-1)));

figs = plot_g1_results(P, M, xlog, ulog, hlog, glog, tlog, reflog, oklog);

% Solver title from the real loop (every solve once), not from the resampled grid.
raw = T.solve_ms(1:end-1);
ax5 = findall(figs(5), 'Type', 'axes');
title(ax5(end), sprintf('IPOPT: %d/%d solved in %.1f s, median %.0f ms, mean %.0f ms, max %.0f ms', ...
      nnz(T.ok(1:end-1) == 1), nrow-1, t(end) - t0, median(raw), mean(raw), max(raw)), 'Interpreter', 'latex');

% ---- figure 6: the MuJoCo G1s (only in sim logs)
names = T.Properties.VariableNames;
if any(strcmp(names, 'vmeas_1x')) && any(~isnan(T.vmeas_1x))
    figs(end+1) = sim_figure(P, T, t - t0, X, REF);
end
% ---- figure 7: the arms, palm commands vs palms reached (sim logs with palm columns)
if any(strcmp(names, 'cmd_1L_z'))
    figs(end+1) = arms_figure(T, t - t0);
end
% ---- figure 8: contact and tape forces on the box (resting or taped box)
if any(strcmp(names, 'fn_1L')) && max(T.fn_1L + T.fn_1R + T.fn_2L + T.fn_2R) > 0
    figs(end+1) = contact_figure(T, t - t0);
end

if ~isempty(outDir)
    if ~exist(outDir, 'dir'), mkdir(outDir); end
    fn = {'topview', 'tracking', 'barriers', 'commands', 'solver', 'sim_tracking', 'arms', 'contact'};
    for f = 1:numel(figs)
        exportgraphics(figs(f), fullfile(outDir, [fn{f} '.png']), 'Resolution', 130);
        exportgraphics(figs(f), fullfile(outDir, [fn{f} '.pdf']), 'ContentType', 'vector');
    end
    fprintf('Figures saved in %s\n', outDir);
end
end

%% ------------------------------------------------------------------------
function f = sim_figure(P, T, t, X, REF)
C1 = [0.000 0.447 0.741];  C2 = [0.850 0.325 0.098];
f = figure('Name', 'G1 sim tracking', 'Color', 'w', 'Position', [180 60 1000 760]);
tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'MuJoCo G1s (RL policy) vs NMPC commands', 'Interpreter', 'latex', 'FontSize', 13);
u = @(i) T{:, sprintf('u%d', i)};
lab = {'$v_x$ [m/s]', '$v_y$ [m/s]', '$\omega_z$ [rad/s]'};
meas = {'vmeas_%dx', 'vmeas_%dy', 'wmeas_%dz'};
for j = 1:3
    ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'on');
    stairs(ax, t, u(j-1), '--', 'Color', C1, 'LineWidth', 1.1);
    plot(ax, t, T{:, sprintf(meas{j}, 1)}, '-', 'Color', C1, 'LineWidth', 1.2);
    stairs(ax, t, u(15+j-1), '--', 'Color', C2, 'LineWidth', 1.1);
    plot(ax, t, T{:, sprintf(meas{j}, 2)}, '-', 'Color', C2, 'LineWidth', 1.2);
    ylabel(ax, lab{j}, 'Interpreter', 'latex');
    if j == 1
        legend(ax, {'G1 \#1 cmd', 'G1 \#1 measured', 'G1 \#2 cmd', 'G1 \#2 measured'}, ...
               'Interpreter', 'latex', 'Location', 'best', 'NumColumns', 2);
    end
    title(ax, sprintf('(%c) base velocity, body frame', 'a' + j - 1), 'Interpreter', 'latex');
end

% real palm position vs the model's hand (the grasp point of the measured box)
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'on');
hn = {'1L', '1R', '2L', '2R'};  hc = {C1, C1, C2, C2};  ls = {'-', '--', '-', '--'};
for h = 1:4
    o = 6 + (h-1)*12;
    palm = [T{:, ['palm_' hn{h} '_x']}, T{:, ['palm_' hn{h} '_y']}, T{:, ['palm_' hn{h} '_z']}]';
    e = vecnorm(palm - X(o + (1:3), :));
    plot(ax, t, 100*e, ls{h}, 'Color', hc{h}, 'LineWidth', 1.2);
end
ylabel(ax, '$\|p_{\mathrm{palm}} - p_{i,s}\|$ [cm]', 'Interpreter', 'latex');
legend(ax, {'$(1,L)$', '$(1,R)$', '$(2,L)$', '$(2,R)$'}, 'Interpreter', 'latex', 'Location', 'best', 'NumColumns', 2);
title(ax, '(d) real palm vs model grasp point', 'Interpreter', 'latex');

% box roll and pitch (Z-Y-X angles of R_o): reference dashed, measured solid
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'on');
[rollM, pitchM] = roll_pitch(X(58:66, :));
[rollR, pitchR] = roll_pitch(REF(4:12, :));
cR = [0.145 0.490 0.878];  cP = [0.957 0.447 0.188];
plot(ax, t, rollR, '--', 'Color', cR, 'LineWidth', 1.1);
plot(ax, t, rollM, '-', 'Color', cR, 'LineWidth', 1.3);
plot(ax, t, pitchR, '--', 'Color', cP, 'LineWidth', 1.1);
plot(ax, t, pitchM, '-', 'Color', cP, 'LineWidth', 1.3);
ylabel(ax, 'angle [deg]', 'Interpreter', 'latex');  xlabel(ax, '$t$ [s]', 'Interpreter', 'latex');
legend(ax, {'roll ref', 'roll', 'pitch ref', 'pitch'}, 'Interpreter', 'latex', 'Location', 'best', 'NumColumns', 2);
title(ax, '(e) box roll and pitch', 'Interpreter', 'latex');

ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'on');
plot(ax, t, T.pelvis_z_1, '-', 'Color', C1, 'LineWidth', 1.2);
plot(ax, t, T.pelvis_z_2, '-', 'Color', C2, 'LineWidth', 1.2);
plot(ax, t, REF(3, :)', 'k--', 'LineWidth', 1.1);
plot(ax, t, X(57, :)', 'k-', 'LineWidth', 1.2);
yline(ax, P.zbar(1), 'k:');
ylabel(ax, 'height [m]', 'Interpreter', 'latex');  xlabel(ax, '$t$ [s]', 'Interpreter', 'latex');
legend(ax, {'pelvis G1 \#1', 'pelvis G1 \#2', 'box ref $p^d_{o,z}$', 'box $p_{o,z}$', '$\bar z$'}, ...
       'Interpreter', 'latex', 'Location', 'best', 'NumColumns', 2);
title(ax, '(f) heights', 'Interpreter', 'latex');
end

function [roll, pitch] = roll_pitch(vecR)
% Z-Y-X angles [deg] of rotations stored column after column (one per column of vecR).
n = size(vecR, 2);  roll = zeros(1, n);  pitch = zeros(1, n);
for k = 1:n
    R = reshape(vecR(:, k), 3, 3);
    pitch(k) = -asind(max(-1, min(1, R(3, 1))));
    roll(k) = atan2d(R(3, 2), R(3, 3));
end
end

function f = arms_figure(T, t)
% Palm pose commanded to the policy (pelvis heading frame, height above the floor) vs the palm
% pose reached. The command sent at step k-1 is the target for step k (one NMPC step ahead).
C1 = [0.000 0.447 0.741];  C2 = [0.850 0.325 0.098];  cL = [0.145 0.490 0.878];  cR = [0.957 0.447 0.188];
hn = {'1L', '1R', '2L', '2R'};  hc = {C1, C1, C2, C2};  ls = {'-', '--', '-', '--'};
palmCol = @(kind, h, a) T{:, sprintf('%s_%s_%s', kind, h, a)};   % one logged palm column
f = figure('Name', 'Arms', 'Color', 'w', 'Position', [200 60 1000 700]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Arms: palm poses commanded by the NMPC to the RL policy vs reached (pelvis frame)', ...
      'Interpreter', 'latex', 'FontSize', 13);
for r = 1:2
    ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'on');
    for s = 1:2
        h = hn{2*(r-1) + s};  c = cL*(s == 1) + cR*(s == 2);
        zc = palmCol('cmd', h, 'z');
        plot(ax, t(2:end), zc(1:end-1), '--', 'Color', c, 'LineWidth', 1.1);
        plot(ax, t, palmCol('meas', h, 'z'), '-', 'Color', c, 'LineWidth', 1.3);
    end
    ylabel(ax, 'palm height [m]', 'Interpreter', 'latex');
    legend(ax, {'left cmd', 'left reached', 'right cmd', 'right reached'}, 'Interpreter', 'latex', ...
           'Location', 'best', 'NumColumns', 2);
    title(ax, sprintf('(%c) G1 \\#%d palm heights', 'a' + r - 1, r), 'Interpreter', 'latex');
end
ax3 = nexttile(tl);  hold(ax3, 'on');  grid(ax3, 'on');  box(ax3, 'on');
ax4 = nexttile(tl);  hold(ax4, 'on');  grid(ax4, 'on');  box(ax4, 'on');
for k = 1:4
    h = hn{k};
    pc = [palmCol('cmd', h, 'x'), palmCol('cmd', h, 'y'), palmCol('cmd', h, 'z')]';
    pm = [palmCol('meas', h, 'x'), palmCol('meas', h, 'y'), palmCol('meas', h, 'z')]';
    qc = [palmCol('cmd', h, 'qw'), palmCol('cmd', h, 'qx'), palmCol('cmd', h, 'qy'), palmCol('cmd', h, 'qz')]';
    qm = [palmCol('meas', h, 'qw'), palmCol('meas', h, 'qx'), palmCol('meas', h, 'qy'), palmCol('meas', h, 'qz')]';
    ep = vecnorm(pm(:, 2:end) - pc(:, 1:end-1));
    eq = 2*acosd(min(1, abs(sum(qm(:, 2:end).*qc(:, 1:end-1), 1))));   % angle between the two rotations
    plot(ax3, t(2:end), 100*ep, ls{k}, 'Color', hc{k}, 'LineWidth', 1.2);
    plot(ax4, t(2:end), eq, ls{k}, 'Color', hc{k}, 'LineWidth', 1.2);
    fprintf('palm %s: position error median %.1f cm, max %.1f cm | rotation error median %.1f deg, max %.1f deg\n', ...
            h, 100*median(ep), 100*max(ep), median(eq), max(eq));
end
ylabel(ax3, '$\|p_{\mathrm{reached}} - p_{\mathrm{cmd}}\|$ [cm]', 'Interpreter', 'latex');  xlabel(ax3, '$t$ [s]', 'Interpreter', 'latex');
legend(ax3, {'$(1,L)$', '$(1,R)$', '$(2,L)$', '$(2,R)$'}, 'Interpreter', 'latex', 'Location', 'best', 'NumColumns', 2);
title(ax3, '(c) palm position error', 'Interpreter', 'latex');
ylabel(ax4, 'angle [deg]', 'Interpreter', 'latex');  xlabel(ax4, '$t$ [s]', 'Interpreter', 'latex');
title(ax4, '(d) palm orientation error', 'Interpreter', 'latex');
end

function f = contact_figure(T, t)
% Forces on the box from each hand: palm contact (normal) and, if taped, the tape.
C1 = [0.000 0.447 0.741];  C2 = [0.850 0.325 0.098];
hn = {'1L', '1R', '2L', '2R'};  hc = {C1, C1, C2, C2};  ls = {'-', '--', '-', '--'};
f = figure('Name', 'Contact', 'Color', 'w', 'Position', [220 60 1000 420]);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Forces on the box from each hand', 'Interpreter', 'latex', 'FontSize', 13);
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'on');
for k = 1:4, plot(ax, t, T{:, ['fn_' hn{k}]}, ls{k}, 'Color', hc{k}, 'LineWidth', 1.1); end
ylabel(ax, 'palm contact, normal [N]', 'Interpreter', 'latex');  xlabel(ax, '$t$ [s]', 'Interpreter', 'latex');
legend(ax, {'$(1,L)$', '$(1,R)$', '$(2,L)$', '$(2,R)$'}, 'Interpreter', 'latex', 'Location', 'best', 'NumColumns', 2);
title(ax, '(a) palm contact', 'Interpreter', 'latex');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'on');
if any(strcmp(T.Properties.VariableNames, 'tape_f_1L'))
    for k = 1:4, plot(ax, t, T{:, ['tape_f_' hn{k}]}, ls{k}, 'Color', hc{k}, 'LineWidth', 1.1); end
end
ylabel(ax, 'tape force [N]', 'Interpreter', 'latex');  xlabel(ax, '$t$ [s]', 'Interpreter', 'latex');
title(ax, '(b) tape (0 if not taped)', 'Interpreter', 'latex');
end
