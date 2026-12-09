function compare_coop_runs(idealCsv, simCsvs, outFile)
%COMPARE_COOP_RUNS  One figure comparing the ideal-tracking replay (= the MATLAB run) with
%   runs of the MuJoCo G1s: payload path (top view), payload position error, and the smallest
%   barrier value over all barriers. Also prints a table of the numbers.
%
%   compare_coop_runs('../../log/coop_nmpc/ideal_X.csv', {'../../log/coop_nmpc/sim_A.csv', ...}, 'cmp.png')

P = g1_params();
obsFile = strrep(idealCsv, '.csv', '_obstacles.csv');   % the scenario's obstacles, if logged
if exist(obsFile, 'file')
    O = readmatrix(obsFile);  P.obs = O(:, 1:3)';  P.rhol = O(:, 4)';
end
refGray = [0.40 0.40 0.40];                    % the ideal replay: neutral, dashed
runC = {[0.145 0.490 0.878], [0.957 0.447 0.188], [0.000 0.722 0.580]};  % blue, orange, aqua
runLS = {'-', '-.', ':'};
obsC = [0.78 0.18 0.18];
th = linspace(0, 2*pi, 120);

files = [{idealCsv}, simCsvs(:)'];
names = [{'ideal tracking (= MATLAB)'}, arrayfun(@(k) sprintf('MuJoCo G1s, run %d', k), 1:numel(simCsvs), 'UniformOutput', false)];

f = figure('Name', 'Ideal vs sim', 'Color', 'w', 'Position', [100 100 1100 760]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Cooperative NMPC: ideal tracking vs two simulated G1s (v2.5 policy) carrying a 1 kg box', ...
      'Interpreter', 'latex', 'FontSize', 13);
axTop = nexttile(tl, [1 2]);  hold(axTop, 'on');  axis(axTop, 'equal');  grid(axTop, 'on');  box(axTop, 'on');
for l = 1:size(P.obs, 2)
    fill(axTop, P.obs(1,l) + P.rhol(l)*cos(th), P.obs(2,l) + P.rhol(l)*sin(th), obsC, ...
         'FaceAlpha', 0.3, 'EdgeColor', obsC, 'HandleVisibility', 'off');
end
T0 = readtable(idealCsv, 'VariableNamingRule', 'preserve');
plot(axTop, T0.ref0(end), T0.ref1(end), 'p', 'MarkerSize', 12, 'MarkerFaceColor', [0.2 0.6 0.2], ...
     'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
plot(axTop, T0.ref0, T0.ref1, ':', 'Color', [0.6 0.6 0.6], 'HandleVisibility', 'off');   % reference path
axErr = nexttile(tl);  hold(axErr, 'on');  grid(axErr, 'on');  box(axErr, 'on');
axH = nexttile(tl);    hold(axH, 'on');    grid(axH, 'on');    box(axH, 'on');

fprintf('\n%-28s %8s %10s %10s %10s %12s %10s\n', 'run', 'solved', 'final e[cm]', 'max e[cm]', 'min h', 'median ms', 'max ms');
for k = 1:numel(files)
    T = readtable(files{k}, 'VariableNamingRule', 'preserve');
    t = T.t' - T.t(1);
    po = [T.x54, T.x55, T.x56]';
    pd = [T.ref0, T.ref1, T.ref2]';
    e = vecnorm(po - pd);
    H = T{:, ~cellfun(@isempty, regexp(T.Properties.VariableNames, '^h\d+$'))}';
    hmin = min(H, [], 1);
    if k == 1
        c = refGray;  ls = '--';  lw = 1.6;
    else
        c = runC{min(k-1, 3)};  ls = runLS{min(k-1, 3)};  lw = 1.4;
    end
    plot(axTop, T.x54, T.x55, ls, 'Color', c, 'LineWidth', lw, 'DisplayName', names{k});
    plot(axErr, t, 100*e, ls, 'Color', c, 'LineWidth', lw);
    plot(axH, t, hmin, ls, 'Color', c, 'LineWidth', lw);
    ok = T.ok(1:end-1);
    fprintf('%-28s %4d/%-4d %10.2f %10.1f %+10.3f %12.0f %10.0f\n', names{k}, nnz(ok == 1), numel(ok), ...
            100*e(end), 100*max(e), min(hmin), median(T.solve_ms(1:end-1)), max(T.solve_ms(1:end-1)));
end
xlabel(axTop, '$x$ [m]', 'Interpreter', 'latex');  ylabel(axTop, '$y$ [m]', 'Interpreter', 'latex');
legend(axTop, 'Location', 'northoutside', 'NumColumns', numel(files), 'Interpreter', 'latex', 'Box', 'off');
title(axTop, '(a) payload path; obstacles in red, goal star', 'Interpreter', 'latex');
xs = [P.obs(1, :) - P.rhol, P.obs(1, :) + P.rhol, T0.x54'];  ys = [P.obs(2, :) - P.rhol, P.obs(2, :) + P.rhol, T0.x55'];
xlim(axTop, [min(xs) - 0.5, max(xs) + 0.5]);  ylim(axTop, [min(ys) - 0.4, max(ys) + 0.4]);
ylabel(axErr, '$\|p_o - p_o^d\|$ [cm]', 'Interpreter', 'latex');  xlabel(axErr, '$t$ [s]', 'Interpreter', 'latex');
title(axErr, '(b) payload position error', 'Interpreter', 'latex');
yline(axH, 0, 'k--');
ylabel(axH, '$\min_j h_j$', 'Interpreter', 'latex');  xlabel(axH, '$t$ [s]', 'Interpreter', 'latex');
title(axH, sprintf('(c) smallest barrier value (all %d)', size(H, 1)), 'Interpreter', 'latex');
set(findall(f, 'Type', 'axes'), 'TickLabelInterpreter', 'latex', 'FontSize', 11);
if nargin >= 3 && ~isempty(outFile)
    exportgraphics(f, outFile, 'Resolution', 140);
    fprintf('Saved %s\n', outFile);
end
end
