%QUICKSTART  One-minute tour: an H-infinity controller at every morphing condition.
%   Trims and linearizes the span-sweep morphing UAV over a 5 x 5 grid of
%   span and sweep at 20 m/s and 300 m, designs one mixed-sensitivity
%   H-infinity angle-of-attack controller per condition (hinf_design), and
%   checks every loop: closed-loop stability and gamma < 1 on the linear
%   model, and a 1 deg AoA step on the nonlinear longitudinal model at the
%   corners and center of the envelope.
%
%   Runs in MATLAB (R2021b or later with the Control System, Robust Control,
%   Optimization and Aerospace Toolboxes) or in GNU Octave with the control
%   and optim packages (tested with Octave 8.4). From the repository root:
%
%       quickstart                                  % MATLAB
%       octave --no-gui --eval quickstart           % GNU Octave
%
%   Writes to results/:
%     hinf_dataset.csv      one row per condition: morphing parameters, trim,
%                           short-period derivatives, gamma, and the
%                           controller's transfer-function coefficients
%     short_period_poles.png, aoa_step.png
%
%   Nothing here is random, so every run gives the same numbers.

setup_paths
spec_data   % mass, geometry and control limits (globals)
aero_data   % aerodynamic tables (globals)

V = 20;                 % airspeed [m/s]
h = 300;                % altitude [m]
eta_grid = 0:0.25:1;    % span and sweep morphing parameters (0 to 1)
outdir = 'results';
if ~exist(outdir, 'dir'), mkdir(outdir); end

%% 1. (condition, controller) pairs across the morphing envelope
t_start = tic;
data = hinf_dataset(eta_grid, eta_grid, V, h);
n = numel(data);

% short-period mode of [Zalpha/V 1; Malpha 0]: s^2 - (Zalpha/V)*s - Malpha
wn = sqrt(-[data.Malpha]);
zeta = -([data.Zalpha]/V)./(2*wn);

fprintf('\n%d conditions at V = %g m/s, h = %g m\n\n', n, V, h);
fprintf(' span  sweep | AoA [deg] throttle elev [deg] | w_n [rad/s]  zeta | gamma\n');
fprintf('-------------+-------------------------------+-------------------+-------\n');
for k = 1:n
    d = data(k);
    fprintf(' %4.2f  %4.2f  | %8.3f  %7.4f  %8.3f  | %8.3f   %5.3f  | %.4f\n', ...
        d.eta1, d.eta2, rad2deg(d.alpha), d.throttle, rad2deg(d.elevator), ...
        wn(k), zeta(k), d.gamma);
end

%% 2. Closed-loop checks
% Linear: every weighted closed loop is stable and meets all specs (gamma < 1).
stable = false(n, 1);
for k = 1:n
    [Gsp, op] = shortperiod_model(V, h, data(k).eta1, data(k).eta2);
    G = Gsp(1, 1);
    stable(k) = isstable(feedback(G*data(k).K, 1));
end
gammas = [data.gamma];
assert(all(stable), 'quickstart: a closed loop is unstable');
assert(all(gammas < 1), 'quickstart: a design misses its weighted specifications');

% Nonlinear: 1 deg AoA step at the corners and center of the envelope.
% The throttle stays at trim, so after a few seconds the airspeed starts to
% decay through the phugoid, which an AoA-only inner loop does not regulate;
% the check therefore covers the short-period time scale, 1 to 3 s.
check_eta = [0 0; 1 0; 0 1; 1 1; 0.5 0.5];
dalpha = deg2rad(1);
t_final = 3;
runs = cell(size(check_eta, 1), 1);
tracking_error = zeros(size(check_eta, 1), 1);
for k = 1:size(check_eta, 1)
    idx = find([data.eta1] == check_eta(k, 1) & [data.eta2] == check_eta(k, 2));
    [~, op] = shortperiod_model(V, h, check_eta(k, 1), check_eta(k, 2));
    [t, y] = nonlinear_aoa_step(op, data(idx).K, dalpha, t_final);
    late = t >= 1;
    tracking_error(k) = max(abs(y(late, 2) - op.alpha - dalpha))/dalpha;
    runs{k} = struct('t', t, 'y', y, 'op', op);
end
assert(all(tracking_error < 0.05), 'quickstart: nonlinear AoA tracking error above 5%');

fprintf('\nAll %d linear loops stable; gamma from %.4f to %.4f (< 1: all specs met).\n', ...
    n, min(gammas), max(gammas));
fprintf('Nonlinear 1 deg AoA step, worst error from 1 to 3 s: %.1f%% of the step.\n', ...
    100*max(tracking_error));

%% 3. Dataset file
order = numel(data(1).Kden) - 1;
assert(all(arrayfun(@(d) numel(d.Kden), data) == order + 1), ...
    'quickstart: controllers of different orders');
csvfile = fullfile(outdir, 'hinf_dataset.csv');
fid = fopen(csvfile, 'w');
fprintf(fid, 'eta1,eta2,V_mps,h_m,alpha_deg,throttle,elevator_deg,Zalpha,Zdelta,Malpha,Mdelta,gamma');
fprintf(fid, ',Knum_s%d', order:-1:0);
fprintf(fid, ',Kden_s%d', order-1:-1:0);
fprintf(fid, '\n');
for k = 1:n
    d = data(k);
    row = [d.eta1, d.eta2, d.V, d.h, rad2deg(d.alpha), d.throttle, rad2deg(d.elevator), ...
           d.Zalpha, d.Zdelta, d.Malpha, d.Mdelta, d.gamma, d.Knum, d.Kden(2:end)];
    fprintf(fid, '%.10g', row(1));
    fprintf(fid, ',%.10g', row(2:end));
    fprintf(fid, '\n');
end
fclose(fid);
fprintf('Wrote %s (%d rows).\n', csvfile, n);

%% 4. Figures
% Short-period poles of the open-loop plant over the grid.
ne = numel(eta_grid);
P = zeros(ne, ne);              % upper-half-plane pole, P(span, sweep)
for k = 1:n
    p = eig([data(k).Zalpha/V 1; data(k).Malpha 0]);
    [~, i] = max(imag(p));
    P(eta_grid == data(k).eta1, eta_grid == data(k).eta2) = p(i);
end
fig1 = figure('Visible', 'off', 'Position', [100 100 560 460]);
hold on
for j = 1:ne
    plot(real(P(:, j)), imag(P(:, j)), 'k:');      % span varies, sweep fixed
    plot(real(P(j, :)), imag(P(j, :)), 'k:');      % sweep varies, span fixed
end
plot(real(P(:)), imag(P(:)), 'ko', 'MarkerFaceColor', [0.6 0.6 0.6]);
labels = {'[0 0]', '[1 0]', '[0 1]', '[1 1]'};
corner = [1 1; ne 1; 1 ne; ne ne];
for c = 1:4
    p = P(corner(c, 1), corner(c, 2));
    text(real(p) + 0.08, imag(p) + 0.25, ['\eta = ' labels{c}], 'FontSize', 10);
end
grid on, box on
xlabel('Real part [1/s]'), ylabel('Imaginary part [rad/s]')
title(sprintf('Short-period poles, %d x %d span-sweep grid, %g m/s', ne, ne, V))
print(fig1, fullfile(outdir, 'short_period_poles.png'), '-dpng', '-r150');
close(fig1);

% AoA steps: linear open loop vs closed loop, and the nonlinear check.
fig2 = figure('Visible', 'off', 'Position', [100 100 1150 380]);
tl = (0:0.005:3)';
nodes = find(ismember([data.eta1], [0 0.5 1]) & ismember([data.eta2], [0 0.5 1]));
colors = lines(numel(nodes));
subplot(1, 3, 1), hold on
for c = 1:numel(nodes)
    d = data(nodes(c));
    G = ss([d.Zalpha/V 1; d.Malpha 0], [d.Zdelta/V; d.Mdelta], [1 0], 0);
    yo = step(G/dcgain(G), tl);
    yc = step(feedback(G*d.K, 1), tl);
    plot(tl, yo, ':', 'Color', colors(c, :));
    plot(tl, yc, '-', 'Color', colors(c, :), 'LineWidth', 1.2);
end
grid on, box on
xlabel('Time [s]'), ylabel('\alpha / \alpha_{ref}')
title('Linear: open loop (dotted) vs H_\infty loop')
subplot(1, 3, 2), hold on
subplot(1, 3, 3), hold on
names = cell(numel(runs), 1);
for k = 1:numel(runs)
    s = runs{k};
    subplot(1, 3, 2)
    plot(s.t, rad2deg(s.y(:, 2) - s.op.alpha), 'LineWidth', 1.2);
    subplot(1, 3, 3)
    plot(s.t, rad2deg(s.y(:, 6)), 'LineWidth', 1.2);
    names{k} = sprintf('\\eta = [%g %g]', check_eta(k, 1), check_eta(k, 2));
end
subplot(1, 3, 2)
grid on, box on
xlabel('Time [s]'), ylabel('\Delta\alpha [deg]')
title('Nonlinear model: 1 deg AoA step')
subplot(1, 3, 3)
grid on, box on
xlabel('Time [s]'), ylabel('\delta_e [deg]')
title('Elevator')
legend(names, 'Location', 'southeast')
print(fig2, fullfile(outdir, 'aoa_step.png'), '-dpng', '-r150');
close(fig2);

fprintf('Saved figures to %s/. Total time %.1f s.\n', outdir, toc(t_start));
