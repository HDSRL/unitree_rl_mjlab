function figs = plot_g1_results(P, M, xlog, ulog, hlog, glog, tlog, reflog, oklog)
%PLOT_G1_RESULTS  Publication-style plots for the cooperative G1 CBF-NMPC.
%
%   figs = plot_g1_results(P, M, xlog, ulog, hlog, glog, tlog, reflog, oklog)
%
%   Figures (all text rendered with LaTeX):
%     1  Top view: obstacles with base safety margins, reference, payload and
%        base paths, and formation snapshots.
%     2  Tracking errors: payload position/orientation, headings, payload
%        speed, and the manipulation (hand-pose) errors of all four hands.
%     3  Safety: minimum barrier value of each CBF class.
%     4  Commands: base velocity commands with bounds, and the normalized
%        pelvis-frame hand command (max |cmd|/bound).
%     5  Solver: solve time per step (failed solves marked) and the model
%        grasp residual.
%
%   Set P.plot.save = true (and optionally P.plot.dir) to export vector PDFs.

Ts   = P.Ts;
nsim = size(ulog, 2);
t    = (0:nsim)*Ts;           % state time stamps
tu   = (0:nsim-1)*Ts;         % input time stamps
if nargin < 9 || isempty(oklog), oklog = true(1, nsim); end

% ---------------------------------------------------------------- style
C.r1   = [0.000 0.447 0.741];   % G1 #1
C.r2   = [0.850 0.325 0.098];   % G1 #2
C.pl   = [0.929 0.694 0.125];   % payload fill
C.pk   = [0.15 0.15 0.15];      % payload path
C.ref  = [0.45 0.45 0.45];      % reference
C.obs  = [0.78 0.18 0.18];      % obstacles
C.cls  = lines(5);              % CBF classes
handC  = {C.r1, C.r1, C.r2, C.r2};
handLS = {'-', '--', '-', '--'};
handLb = {'$(1,L)$', '$(1,R)$', '$(2,L)$', '$(2,R)$'};
th     = linspace(0, 2*pi, 120);

% ------------------------------------------------- derived tracking errors
ep    = xlog(55:57,:) - reflog(1:3,:);                 % payload position error
eR    = zeros(1, nsim+1);                              % payload orientation error
yaw   = zeros(1, nsim+1);  yawd = zeros(1, nsim+1);
exi   = zeros(4, nsim+1);                              % ||xi - xibar||
eRh   = zeros(4, nsim+1);                              % hand relative-orientation error
for k = 1:nsim+1
    Ro = reshape(xlog(58:66,k), 3, 3);
    Rd = reshape(reflog(4:12,k), 3, 3);
    eR(k)   = rot_angle(Rd'*Ro);
    yaw(k)  = atan2(Ro(2,1), Ro(1,1));
    yawd(k) = atan2(Rd(2,1), Rd(1,1));
    for h = 1:4
        i  = P.rob(h);
        b  = xlog(3*(i-1) + (1:3), k);
        RB = Rz(b(3));  pB = [b(1); b(2); P.zbar(i)];
        o  = 6 + (h-1)*12;
        pH = xlog(o + (1:3), k);
        RH = reshape(xlog(o + (4:12), k), 3, 3);
        exi(h,k) = norm(RB'*(pH - pB) - P.xibar(:,h));
        eRh(h,k) = rot_angle(P.Rbar{h}'*RB'*RH);
    end
end
yaw  = unwrap(yaw);  yawd = unwrap(yawd);
psi1 = unwrap(xlog(3,:));  psi2 = unwrap(xlog(6,:));
vo   = vecnorm(ulog(31:33,:));                         % ||v_o|| (applied plan)
vod  = vecnorm(reflog(13:15,1:nsim));

% normalized pelvis-frame hand command: max_j |cmd_j| / bound_j
cmdn = zeros(1, nsim);
for k = 1:nsim
    c = full(M.Cmd(xlog(:,k), ulog(:,k)));
    cmdn(k) = max(abs(c)./P.cmd_max);
end

figs = gobjects(1, 5);

%% ===================================================== 1) Top view
figs(1) = new_fig('Top view', [80 80 980 560]);
ax = axes(figs(1));  hold(ax, 'on');  axis(ax, 'equal');
L = size(P.obs, 2);
hObs = gobjects(1);  hMar = gobjects(1);
for l = 1:L
    rm = P.rhol(l) + P.rhoB + P.delV;          % base safety margin (Type V)
    hm = plot(ax, P.obs(1,l) + rm*cos(th), P.obs(2,l) + rm*sin(th), ':', ...
              'Color', C.obs, 'LineWidth', 1.0);
    ho = fill(ax, P.obs(1,l) + P.rhol(l)*cos(th), P.obs(2,l) + P.rhol(l)*sin(th), ...
              C.obs, 'FaceAlpha', 0.30, 'EdgeColor', C.obs, 'LineWidth', 1.1);
    text(ax, P.obs(1,l), P.obs(2,l), sprintf('$\\mathcal{O}_{%d}$', l), ...
         'HorizontalAlignment', 'center', 'FontSize', 10);
    if l == 1, hObs = ho; hMar = hm;
    else, ho.HandleVisibility = 'off'; hm.HandleVisibility = 'off'; end
end

% formation snapshots (lighter = earlier)
% every 4 s while moving (stop 4 s before T_f so labels near the goal don't overlap), plus the final state
kmov   = min(nsim+1, round(max(P.ref.Tf - 4, 0)/Ts) + 1);
ksnap  = unique([1:round(4/Ts):kmov, nsim+1]);
corners = [ P.box(1)  P.box(1) -P.box(1) -P.box(1);
            P.box(2) -P.box(2) -P.box(2)  P.box(2);
            0 0 0 0];
for j = 1:numel(ksnap)
    k  = ksnap(j);
    a  = 0.15 + 0.45*(j-1)/max(numel(ksnap)-1, 1);
    Ro = reshape(xlog(58:66,k), 3, 3);
    cc = xlog(55:57,k) + Ro*corners;
    for i = 1:2
        b  = xlog(3*(i-1) + (1:3), k);
        ci = C.r1*(i==1) + C.r2*(i==2);
        fill(ax, b(1) + P.rhoB*cos(th), b(2) + P.rhoB*sin(th), ci, ...
             'FaceAlpha', 0.5*a, 'EdgeColor', ci, 'EdgeAlpha', 0.6, ...
             'LineWidth', 0.6, 'HandleVisibility', 'off');
        plot(ax, b(1) + [0 0.32*cos(b(3))], b(2) + [0 0.32*sin(b(3))], '-', ...
             'Color', ci, 'LineWidth', 1.4, 'HandleVisibility', 'off');
        for h = find(P.rob == i)                 % grasp links pelvis -> hand
            o = 6 + (h-1)*12;
            plot(ax, [b(1) xlog(o+1,k)], [b(2) xlog(o+2,k)], '-', ...
                 'Color', [ci 0.5], 'LineWidth', 0.8, 'HandleVisibility', 'off');
        end
    end
    fill(ax, cc(1,:), cc(2,:), C.pl, 'FaceAlpha', a + 0.2, 'EdgeColor', ...
         0.6*C.pl, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    text(ax, xlog(55,k), xlog(56,k) + P.box(2) + 0.12, sprintf('$%.0f$ s', t(k)), ...
         'HorizontalAlignment', 'center', 'FontSize', 8, 'Color', [0.3 0.3 0.3]);
end

hRef = plot(ax, reflog(1,:), reflog(2,:), '--', 'Color', C.ref, 'LineWidth', 1.2);
hPl  = plot(ax, xlog(55,:), xlog(56,:), '-', 'Color', C.pk, 'LineWidth', 1.8);
hB1  = plot(ax, xlog(1,:), xlog(2,:), '-', 'Color', C.r1, 'LineWidth', 1.4);
hB2  = plot(ax, xlog(4,:), xlog(5,:), '-', 'Color', C.r2, 'LineWidth', 1.4);
plot(ax, P.ref.pf(1), P.ref.pf(2), 'p', 'MarkerSize', 12, 'MarkerFaceColor', ...
     [0.2 0.6 0.2], 'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
lgd(ax, [hObs hMar hRef hPl hB1 hB2], ...
       {'obstacle $\mathcal{O}_\ell$', 'base margin $\rho_B+\rho_\ell+\delta_V$', ...
        'payload reference $p_o^d$', 'payload $p_o$', 'G1 \#1 pelvis', 'G1 \#2 pelvis'}, ...
       'Location', 'northoutside', 'NumColumns', 3, 'Box', 'off');
xlabel(ax, '$x$ [m]');  ylabel(ax, '$y$ [m]');
pad = 0.6;
xs = [reshape(xlog([1 4 55],:), 1, []), P.obs(1,:) - P.rhol, P.obs(1,:) + P.rhol];
ys = [reshape(xlog([2 5 56],:), 1, []), P.obs(2,:) - P.rhol, P.obs(2,:) + P.rhol];
xlim(ax, [min(xs) - pad, max(xs) + pad]);
ylim(ax, [min(ys) - pad, max(ys) + pad]);

%% ===================================================== 2) Tracking errors
figs(2) = new_fig('Tracking errors', [100 60 1000 720]);
tl = tiledlayout(figs(2), 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Tracking performance', 'Interpreter', 'latex', 'FontSize', 13);

ax = nexttile(tl);  hold(ax, 'on');
plot(ax, t, 100*ep(1,:), 'Color', C.cls(1,:));
plot(ax, t, 100*ep(2,:), 'Color', C.cls(2,:));
plot(ax, t, 100*ep(3,:), 'Color', C.cls(3,:));
plot(ax, t, 100*vecnorm(ep), 'k-', 'LineWidth', 1.6);
ylabel(ax, '$p_o - p_o^d$ [cm]');
lgd(ax, {'$e_x$', '$e_y$', '$e_z$', '$\|e_p\|$'}, 'Location', 'best', 'NumColumns', 2);
title(ax, '(a) Payload position error');

ax = nexttile(tl);
plot(ax, t, rad2deg(eR), 'k-', 'LineWidth', 1.6);
ylabel(ax, '$\|\mathrm{Log}((R_o^d)^{\top}R_o)\|$ [deg]');
title(ax, '(b) Payload orientation error');

ax = nexttile(tl);  hold(ax, 'on');
plot(ax, t, rad2deg(yawd), '--', 'Color', C.ref, 'LineWidth', 1.4);
plot(ax, t, rad2deg(yaw), '-', 'Color', C.pk, 'LineWidth', 1.6);
plot(ax, t, rad2deg(psi1), '-', 'Color', C.r1);
plot(ax, t, rad2deg(psi2) - 180, '-', 'Color', C.r2);
ylabel(ax, 'angle [deg]');
lgd(ax, {'$\psi_o^d$', '$\psi_o$', '$\psi_1$', '$\psi_2-180^\circ$'}, ...
       'Location', 'best', 'NumColumns', 2);
title(ax, '(c) Payload yaw and pelvis headings');

ax = nexttile(tl);  hold(ax, 'on');
plot(ax, tu, vod, '--', 'Color', C.ref, 'LineWidth', 1.4);
plot(ax, tu, vo, '-', 'Color', C.pk, 'LineWidth', 1.6);
ylabel(ax, 'speed [m/s]');
lgd(ax, {'$\|v_o^d\|$', '$\|v_o\|$'}, 'Location', 'best');
title(ax, '(d) Payload speed');

ax = nexttile(tl);  hold(ax, 'on');
for h = 1:4
    plot(ax, t, 100*exi(h,:), handLS{h}, 'Color', handC{h});
end
ylabel(ax, '$\|\xi_{i,s} - \bar\xi_{i,s}\|$ [cm]');  xlabel(ax, '$t$ [s]');
lgd(ax, handLb, 'Location', 'best', 'NumColumns', 2);
title(ax, '(e) Hand position error (pelvis frame)');

ax = nexttile(tl);  hold(ax, 'on');
for h = 1:4
    plot(ax, t, rad2deg(eRh(h,:)), handLS{h}, 'Color', handC{h});
end
ylabel(ax, '$\|\mathrm{Log}(\bar R_{i,s}^{\top}\mathcal{R}_{i,s})\|$ [deg]');
xlabel(ax, '$t$ [s]');
lgd(ax, handLb, 'Location', 'best', 'NumColumns', 2);
title(ax, '(f) Hand orientation error (pelvis frame)');

%% ===================================================== 3) Safety
figs(3) = new_fig('Barriers', [120 60 760 760]);
names = {'I: hand--torso', 'II: payload--obstacle', 'III: hand--obstacle', ...
         'IV: hand workspace', 'V: base--obstacle / base--base'};
tl = tiledlayout(figs(3), 5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Control barrier functions: $\min_j h_j(q_k)$ per class', ...
      'Interpreter', 'latex', 'FontSize', 13);
for c = 1:5
    ax = nexttile(tl);  hold(ax, 'on');
    idx = M.cls == c;
    if any(idx)
        hmin = min(hlog(idx,:), [], 1);
        area(ax, t, max(hmin, 0), 'FaceColor', C.cls(c,:), 'FaceAlpha', 0.15, ...
             'EdgeColor', 'none');
        plot(ax, t, hmin, 'Color', C.cls(c,:), 'LineWidth', 1.5);
        yl = ylim(ax);  ylim(ax, [min(-0.05*yl(2), min(hmin)) yl(2)]);
    end
    yline(ax, 0, 'k--', 'LineWidth', 1.0);
    ylabel(ax, '$\min h$');
    title(ax, names{c});
    if c < 5, ax.XTickLabel = []; else, xlabel(ax, '$t$ [s]'); end
end

%% ===================================================== 4) Commands
figs(4) = new_fig('Commands', [140 60 760 720]);
tl = tiledlayout(figs(4), 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Commands sent to the whole-body controllers', 'Interpreter', 'latex', ...
      'FontSize', 13);
lab = {'$v_{x,i}$ [m/s]', '$v_{y,i}$ [m/s]', '$\omega_{B_i}$ [rad/s]'};
for j = 1:3
    ax = nexttile(tl);  hold(ax, 'on');
    stairs(ax, tu, ulog(j,:), 'Color', C.r1, 'LineWidth', 1.3);
    stairs(ax, tu, ulog(15+j,:), 'Color', C.r2, 'LineWidth', 1.3);
    yline(ax, P.uB_lb(j), 'k:', 'LineWidth', 1.0);
    yline(ax, P.uB_ub(j), 'k:', 'LineWidth', 1.0);
    rngj = P.uB_ub(j) - P.uB_lb(j);
    ylim(ax, [P.uB_lb(j) - 0.12*rngj, P.uB_ub(j) + 0.12*rngj]);   % bounds always visible
    ylabel(ax, lab{j});  ax.XTickLabel = [];
    if j == 1
        lgd(ax, {'G1 \#1', 'G1 \#2', 'bounds'}, 'Location', 'best', 'NumColumns', 3);
    end
end
ax = nexttile(tl);  hold(ax, 'on');
stairs(ax, tu, cmdn, 'k', 'LineWidth', 1.3);
yline(ax, 1, 'k:', 'LineWidth', 1.0);
ylim(ax, [0 1.1]);
ylabel(ax, '$\max_j |\dot\xi, \omega^{\mathrm{rel}}|_j / \bar u_j$');
xlabel(ax, '$t$ [s]');
title(ax, 'Normalized hand command in the pelvis frame');

%% ===================================================== 5) Solver
figs(5) = new_fig('Solver', [160 60 760 520]);
tl = tiledlayout(figs(5), 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl);  hold(ax, 'on');
semilogy(ax, tu, 1e3*tlog, '-', 'Color', C.r1, 'LineWidth', 1.1);
set(ax, 'YScale', 'log');
yline(ax, 1e3*Ts, 'r--', 'LineWidth', 1.2);
if any(~oklog)
    plot(ax, tu(~oklog), 1e3*tlog(~oklog), 'kx', 'MarkerSize', 8, 'LineWidth', 1.5);
    lgd(ax, {'solve time', '$T_s$', 'failed (fallback)'}, 'Location', 'best');
else
    lgd(ax, {'solve time', '$T_s$'}, 'Location', 'best');
end
ylabel(ax, 'solve time [ms]');  ax.XTickLabel = [];
title(ax, sprintf(['IPOPT: %d/%d solved, median %.0f ms, mean %.0f ms, ' ...
                   'max %.0f ms'], nnz(oklog), nsim, 1e3*median(tlog), ...
                   1e3*mean(tlog), 1e3*max(tlog)));
ax = nexttile(tl);
semilogy(ax, tu, max(glog, 1e-17), '-', 'Color', C.pk, 'LineWidth', 1.1);
ylabel(ax, '$\|c(q_{k+1})\|_\infty$');  xlabel(ax, '$t$ [s]');
title(ax, 'Rigid-grasp residual of the discrete model (not imposed)');

%% ------------------------------------------------- enforce LaTeX everywhere
for f = 1:numel(figs)
    set(findall(figs(f), 'Type', 'legend'), 'Interpreter', 'latex', 'FontSize', 10);
    set(findall(figs(f), 'Type', 'axes'), 'TickLabelInterpreter', 'latex');
    set(findall(figs(f), 'Type', 'text'), 'Interpreter', 'latex');
end

%% ---------------------------------------------------------------- export
if isfield(P, 'plot') && isfield(P.plot, 'save') && P.plot.save
    outdir = 'figures_out';
    if isfield(P.plot, 'dir'), outdir = P.plot.dir; end
    if ~exist(outdir, 'dir'), mkdir(outdir); end
    fn = {'topview', 'tracking', 'barriers', 'commands', 'solver'};
    for f = 1:numel(figs)
        exportgraphics(figs(f), fullfile(outdir, [fn{f} '.pdf']), 'ContentType', 'vector');
    end
    fprintf('Figures exported to %s\n', outdir);
end
end

%% ======================================================== helpers
function f = new_fig(name, pos)
f = figure('Name', name, 'Color', 'w', 'Position', pos);
set(f, 'DefaultTextInterpreter', 'latex', ...
       'DefaultAxesTickLabelInterpreter', 'latex', ...
       'DefaultAxesFontSize', 11, ...
       'DefaultAxesTitleFontWeight', 'normal', ...
       'DefaultAxesTitleFontSizeMultiplier', 1.0, ...
       'DefaultAxesBox', 'on', ...
       'DefaultAxesXGrid', 'on', 'DefaultAxesYGrid', 'on', ...
       'DefaultAxesGridAlpha', 0.15, ...
       'DefaultAxesLineWidth', 0.8, ...
       'DefaultAxesLayer', 'top', ...
       'DefaultLineLineWidth', 1.3);
end

function a = rot_angle(R)
% rotation angle of R in [0, pi] (norm of Log(R))
a = acos(max(-1, min(1, (trace(R) - 1)/2)));
end

function R = Rz(a)
R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end

function lg = lgd(ax, varargin)
% legend created directly with the LaTeX interpreter (avoids TeX parse warnings)
lg = legend(ax, varargin{:}, 'Interpreter', 'latex');
end
