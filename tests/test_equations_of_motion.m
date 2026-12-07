% The three forms of the equations of motion describe the same aircraft:
%   state_eq      body axes, quaternion attitude (used for trim)
%   state_eq_lin  wind axes, Euler angles (used for linearization)
%   model_lon     longitudinal S-function of the Simulink models
%
% Script-based tests: each "%%" section is one test. From the repository
% root run  runtests("tests")  in MATLAB, or  addpath tests; run_tests  in
% GNU Octave.

addpath(repo_root())   % the tests do not rely on the current folder
setup_paths
spec_data
aero_data

%% Body-axis and wind-axis forms give the same motion
rng(4)
for k = 1:25
    eta = rand(2, 1);
    VT = 15 + 10*rand;  alp = deg2rad(-5 + 15*rand);  bet = deg2rad(-5 + 10*rand);
    w = 0.3*randn(3, 1);                                    % P Q R
    ang = [0.3*randn; 0.3*randn; pi*(2*rand - 1)];          % phi theta psi
    pos = [100*randn; 100*randn; -(200 + 200*rand)];        % N E D
    u = [rand; deg2rad(-5 + 10*rand); deg2rad(-8 + 16*rand); deg2rad(-5 + 10*rand)];  % thr ail ele rud
    v = VT*[cos(alp)*cos(bet); sin(bet); sin(alp)*cos(bet)];
    q = angle2quat(ang(3), ang(2), ang(1)).';

    fb = state_eq([v; w; q; pos], u, eta);
    fw = state_eq_lin([VT; alp; bet; w; ang; pos], u([1 3 2 4]), eta);   % its input order: thr ele ail rud
    assert(isequal(size(fb), [13 1]) && isequal(size(fw), [12 1]), 'derivative sizes');
    assert(abs(q.'*fb(7:10)) < 1e-12, 'the quaternion rate must keep |q| = 1');

    dv = fb(1:3);
    dVT  = v.'*dv/VT;
    dalp = (v(1)*dv(3) - v(3)*dv(1))/(v(1)^2 + v(3)^2);
    dbet = (VT*dv(2) - v(2)*dVT)/(VT^2*cos(bet));
    hq = 1e-7;                                              % Euler rates implied by dq/dt
    [r1, r2, r3] = quat2angle(q.');
    [s1, s2, s3] = quat2angle((q + hq*fb(7:10)).');
    deul = ([s3; s2; s1] - [r3; r2; r1])/hq;

    from_body = [dVT; dalp; dbet; fb(4:6); deul; fb(11:13)];
    err = max(abs(from_body - fw)./max(1, abs(fw)));
    assert(err < 1e-6, 'state_eq and state_eq_lin disagree by %.2e (relative)', err);
end

%% Longitudinal S-function matches the 6-DOF model
% model_lon divides the pitching moment by J_yy alone; the 6-DOF model
% inverts the full inertia tensor, whose small products of inertia change
% dq/dt by about 1e-8 (relative). Hence the 1e-6 tolerance.
rng(5)
for k = 1:25
    eta = rand(2, 1);
    V = 15 + 10*rand;  alp = deg2rad(-5 + 15*rand);  q = 0.5*randn;  th = alp + 0.2*randn;  h = 200 + 200*rand;
    dele = deg2rad(-8 + 16*rand);  delt = rand;
    f6 = state_eq_lin([V; alp; 0; 0; q; 0; 0; th; 0; 0; 0; -h], [delt; dele; 0; 0], eta);
    fl = model_lon(0, [V; alp; q; th; h], [eta; dele; delt], 1);
    assert(isequal(size(fl), [5 1]), 'model_lon derivative size');
    expected = [f6(1); f6(2); f6(5); f6(8); -f6(12)];       % VT alpha q theta h
    err = max(abs(fl - expected)./max(1, abs(expected)));
    assert(err < 1e-6, 'model_lon and state_eq_lin disagree by %.2e (relative)', err);
end
