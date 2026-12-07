% Mixed-sensitivity H-infinity designs across the morphing envelope, the
% (condition, controller) dataset, and closed-loop checks on the linear and
% nonlinear models.
%
% Script-based tests: each "%%" section is one test. From the repository
% root run  runtests("tests")  in MATLAB, or  addpath tests; run_tests  in
% GNU Octave.

addpath(repo_root())   % the tests do not rely on the current folder
setup_paths
spec_data
aero_data
V = 20;   % airspeed [m/s]
h = 300;  % altitude [m]

%% Every table node gets a stabilizing controller that meets all specs
for eta1 = [0 0.5 1]
    for eta2 = [0 0.5 1]
        [Gsp, op] = shortperiod_model(V, h, eta1, eta2);
        assert(isequal(size(Gsp), [2 1]) && isequal(size(Gsp.A), [2 2]), 'short-period model size');
        [K, CL, gamma, W] = hinf_design(Gsp);
        G = Gsp(1, 1);                                  % elevator -> AoA
        assert(size(K.A, 1) == 4, 'controller order %d, expected 4 (plant 2 + W1 1 + W3 1)', size(K.A, 1));
        assert(isstable(CL) && isstable(feedback(G*K, 1)), 'closed loop unstable at eta = [%g %g]', eta1, eta2);
        assert(gamma < 1 && gamma <= W.gamTry*(1 + 1e-6), 'gamma = %.4f at eta = [%g %g]', gamma, eta1, eta2);
        assert(abs(dcgain(feedback(1, G*K))) < 1e-3, 'steady-state AoA error above 0.1%% at eta = [%g %g]', eta1, eta2);
        % designed on the short-period model, the controller must also
        % stabilize the full longitudinal model (phugoid included)
        assert(isstable(feedback(op.Glon(2, 2)*K, 1)), 'full longitudinal loop unstable at eta = [%g %g]', eta1, eta2);
    end
end

%% Weighted sensitivities stay below gamma on a frequency grid
[Gsp, ~] = shortperiod_model(V, h, 1, 1);
[K, ~, gamma, W] = hinf_design(Gsp);
G = Gsp(1, 1);
w = logspace(-4, 5, 500);
S  = squeeze(freqresp(feedback(1, G*K), w));
KS = squeeze(freqresp(feedback(K, G), w));
T  = 1 - S;
w1 = squeeze(freqresp(W.W1, w));
w3 = squeeze(freqresp(W.W3, w));
assert(max(abs(w1.*S)) <= gamma*(1 + 1e-6), 'max |W1 S| = %.4f exceeds gamma', max(abs(w1.*S)));
assert(max(abs(W.W2*KS)) <= gamma*(1 + 1e-6), 'max |W2 K S| = %.4f exceeds gamma', max(abs(W.W2*KS)));
assert(max(abs(w3.*T)) <= gamma*(1 + 1e-6), 'max |W3 T| = %.4f exceeds gamma', max(abs(w3.*T)));

%% The design at eta = [0 0] matches the reference controller
% Reference from GNU Octave 8.4 with control 4.0.1. MATLAB's mixsyn should
% return the same central controller for gamTry = 0.8.
[Gsp, ~] = shortperiod_model(V, h, 0, 0);
[K, ~, gamma] = hinf_design(Gsp);
assert(abs(gamma/0.7799884426 - 1) < 1e-3, 'gamma = %.10g', gamma);
reference = [-1.559252836 + 29.31139214i, -0.5594443533 + 2.85139996i, ...
             -1.031504502 - 0.3178335843i, -0.5123122959 + 0.8867457372i];
response = squeeze(freqresp(K, [0.1 1 10 100])).';
assert(max(abs(response - reference)./abs(reference)) < 1e-3, 'K(jw) = %s', mat2str(response, 8));

%% The dataset is deterministic and has the documented layout
d1 = hinf_dataset([0 1], [0 0.5 1], V, h);
d2 = hinf_dataset([0 1], [0 0.5 1], V, h);
assert(numel(d1) == 6 && isequal([d1.eta1], [0 1 0 1 0 1]) && isequal([d1.eta2], [0 0 0.5 0.5 1 1]), ...
       'dataset order: eta1 varies fastest');
assert(isequal([d1.gamma], [d2.gamma]) && isequal(vertcat(d1.Knum), vertcat(d2.Knum)) && ...
       isequal(vertcat(d1.Kden), vertcat(d2.Kden)), 'two identical runs gave different datasets');
fields = {'eta1', 'eta2', 'V', 'h', 'alpha', 'throttle', 'elevator', 'Zalpha', 'Zdelta', ...
          'Malpha', 'Mdelta', 'gamma', 'K', 'Knum', 'Kden'};
assert(all(isfield(d1, fields)), 'dataset fields');
w = [0.1 1 10 100];
for k = 1:numel(d1)
    d = d1(k);
    assert(isequal(size(d.Knum), [1 5]) && isequal(size(d.Kden), [1 5]) && d.Kden(1) == 1, ...
           'Knum and Kden must be 1x5 with Kden monic');
    assert(all(isfinite([d.alpha d.throttle d.elevator d.Zalpha d.Zdelta d.Malpha d.Mdelta d.gamma])), ...
           'non-finite dataset entry');
    rK  = squeeze(freqresp(d.K, w));
    rtf = squeeze(freqresp(tf(d.Knum, d.Kden), w));
    assert(max(abs(rtf - rK)./abs(rK)) < 1e-6, 'Knum/Kden do not describe K');
end

%% Nonlinear closed loop follows a 1 deg AoA step
% eta = [1 0] is the configuration with the largest error in quickstart.m.
global SPEC
[Gsp, op] = shortperiod_model(V, h, 1, 0);
K = hinf_design(Gsp);
dalpha = deg2rad(1);
[t, y] = nonlinear_aoa_step(op, K, dalpha, 3);
assert(size(y, 2) == 6 && size(y, 1) == numel(t) && all(isfinite(y(:))), 'simulation output');
assert(abs(y(1, 1) - V) < 1e-12 && abs(y(1, 2) - op.alpha) < 1e-12 && abs(y(1, 5) - h) < 1e-12, 'initial trim');
late = t >= 1;
err = max(abs(y(late, 2) - op.alpha - dalpha))/dalpha;
assert(err < 0.05, 'AoA error from 1 to 3 s is %.1f%% of the step', 100*err);
assert(all(y(:, 6) >= SPEC.dele_ll & y(:, 6) <= SPEC.dele_ul), 'elevator command outside its limits');
