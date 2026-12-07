% Level-flight trim, linearization, and the LQR design built on them, at the
% design condition (20 m/s, 300 m).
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

%% Trim is an equilibrium inside the control limits at every table node
global SPEC
for eta1 = [0 0.5 1]
    for eta2 = [0 0.5 1]
        eta = [eta1; eta2];
        [x_trim, u_trim, alp_trim] = trim_calc(zeros(3, 1), V, h, eta);
        assert(isequal(size(x_trim), [13 1]) && isequal(size(u_trim), [4 1]), 'trim output sizes');
        dx = state_eq(x_trim, u_trim, eta);
        % 2e-3 m/s^2 and rad/s^2: MATLAB's fmincon stops at 1e-5 to 6e-4 here (see the
        % trims archived in matlab.mat), Octave's SQP around 1e-8
        assert(norm(dx(1:6)) < 2e-3, 'trim residual %.2e at eta = [%g %g]', norm(dx(1:6)), eta);
        assert(abs(alp_trim) < deg2rad(10) && u_trim(1) > 0 && u_trim(1) < 1 && ...
               u_trim(3) > SPEC.dele_ll && u_trim(3) < SPEC.dele_ul, 'trim on a bound at eta = [%g %g]', eta);
    end
end

%% Trim and linearization are deterministic
[G1, a1, t1, e1] = lti_model(V, h, 0.25, 0.75);
[G2, a2, t2, e2] = lti_model(V, h, 0.25, 0.75);
assert(isequal([a1 t1 e1], [a2 t2 e2]) && isequal(G1.A, G2.A) && isequal(G1.B, G2.B), ...
       'two identical runs gave different results');
assert(isa(G1.A, 'double') && isreal(G1.A) && isequal(size(G1.A), [4 4]) && isequal(size(G1.B), [4 2]), ...
       'longitudinal model must be a real 4-state, 2-input system');

%% Trims reproduce the archived MATLAB results in matlab.mat
% matlab.mat is the MATLAB workspace from 2018. It was computed with the drag
% table from before the fuselage-drag fix, so that table is swapped in here.
global CD_grd
archived = load(fullfile(repo_root(), 'matlab.mat'), 'CD_grd', 'alp_trim', 'delt_trim', 'dele_trim');
current_CD = CD_grd;
CD_grd = archived.CD_grd;
trims = zeros(3, 3, 3);
try
    for m = 1:3
        for n = 1:3
            [~, u, alp] = trim_calc(zeros(3, 1), V, h, [(m - 1)/2; (n - 1)/2]);
            trims(m, n, :) = [alp, u(1), u(3)];
        end
    end
catch err
    CD_grd = current_CD;
    rethrow(err)
end
CD_grd = current_CD;
reference = cat(3, archived.alp_trim, archived.delt_trim, archived.dele_trim);
assert(max(abs(trims(:) - reference(:))) < 3e-5, 'AoA, throttle or elevator differ from matlab.mat by %.2e', ...
       max(abs(trims(:) - reference(:))));

%% Short-period derivatives reproduce the archived MATLAB values
% main.m left Zalpha, Zdelta, Malpha, Mdelta of its last grid point,
% eta = [1 1], in matlab.mat.
global CD_grd
archived = load(fullfile(repo_root(), 'matlab.mat'), 'CD_grd', 'Zalpha', 'Zdelta', 'Malpha', 'Mdelta');
current_CD = CD_grd;
CD_grd = archived.CD_grd;
try
    [~, op] = shortperiod_model(V, h, 1, 1);
catch err
    CD_grd = current_CD;
    rethrow(err)
end
CD_grd = current_CD;
ratio = [op.Zalpha/archived.Zalpha, op.Zdelta/archived.Zdelta, op.Malpha/archived.Malpha, op.Mdelta/archived.Mdelta];
assert(max(abs(ratio - 1)) < 1e-5, 'short-period derivatives differ from matlab.mat by %.2e (relative)', ...
       max(abs(ratio - 1)));

%% Linearization matches an independent Jacobian of the S-function
global g
[~, op] = shortperiod_model(V, h, 0.5, 0.5);
A = op.Glon.A;  B = op.Glon.B;            % states VT alpha q theta, inputs throttle elevator
x0 = [V; op.alpha; 0; op.alpha; h];       % model_lon states VT alpha q theta h
u0 = [0.5; 0.5; op.elevator; op.throttle];  % model_lon inputs eta1 eta2 elevator throttle
J = zeros(5, 5);
for n = 1:5
    d = zeros(5, 1);  d(n) = 1e-6*max(1, abs(x0(n)));
    J(:, n) = (model_lon(0, x0 + d, u0, 1) - model_lon(0, x0 - d, u0, 1))/(2*d(n));
end
Ju = zeros(5, 2);
for n = 1:2
    d = zeros(4, 1);  d(5 - n) = 1e-6;      % throttle is input 4, elevator input 3
    Ju(:, n) = (model_lon(0, x0, u0 + d, 1) - model_lon(0, x0, u0 - d, 1))/2e-6;
end
assert(norm(A - J(1:4, 1:4))/norm(A) < 1e-6, 'state Jacobian disagrees with central differences');
assert(norm(B - Ju(1:4, :))/norm(B) < 1e-6, 'input Jacobian disagrees with central differences');
assert(norm(model_lon(0, x0, u0, 1)) < 2e-3, 'S-function is not at equilibrium at the 6-DOF trim');
assert(abs(A(1, 4) + g) < 1e-6 && max(abs(A(4, :) - [0 0 1 0])) < 1e-9, 'kinematic rows of A');

%% LQR gains are those of the linearized model in [VT alpha q gamma]
eta = [0.5; 0.5];
[~, u, alp] = trim_calc(zeros(3, 1), V, h, eta);
param = lqr_design(h, V, eta, alp, u(1), u(3));
assert(isequal(size(param.Klon), [2 6]), 'LQR gain size');
[A, B] = lin_mod([V; alp; 0; 0; 0; 0; 0; alp; 0; 0; 0; -h], [u(1); u(3); 0; 0], eta);
T = eye(4);  T(4, 2) = -1;                % gamma = theta - alpha
Ag = T*A/T;  Bg = T*B;
assert(max(abs(sort(abs(eig(Ag))) - sort(abs(eig(A))))) < 1e-9, 'change of coordinates moved the poles');
Aaug = [Ag, zeros(4, 2); [1 0 0 0; 0 0 0 1], zeros(2)];
Baug = [Bg; zeros(2)];
K = lqr(Aaug, Baug, diag([1 100 10 100 1 100]), diag([1 100]));
assert(norm(param.Klon - K)/norm(K) < 1e-6, 'lqr_design gains differ from the LQR gains of the linear model');
assert(max(real(eig(Aaug - Baug*param.Klon))) < 0, 'LQR closed loop is unstable');
