% Conventions of the toolbox functions the aircraft model relies on. In
% MATLAB these tests exercise the Aerospace and Robust Control Toolbox
% functions; in GNU Octave they exercise the stand-ins in compat/octave, so
% both platforms are held to the same conventions.
%
% Script-based tests: each "%%" section is one test. From the repository
% root run  runtests("tests")  in MATLAB, or  addpath tests; run_tests  in
% GNU Octave.

addpath(repo_root())   % the tests do not rely on the current folder
setup_paths

%% ISA atmosphere matches the standard table
[T, a, P, rho] = atmosisa(0);
assert(abs(T - 288.15) < 1e-9 && abs(P - 101325) < 1e-6, 'sea-level temperature or pressure');
assert(abs(rho - 1.225) < 1e-4 && abs(a - 340.294) < 1e-3, 'sea-level density or speed of sound');
[T, ~, P, rho] = atmosisa(11000);
assert(abs(T - 216.65) < 1e-9, 'tropopause temperature %.4f K', T);
assert(abs(P/22632.06 - 1) < 1e-4 && abs(rho/0.363918 - 1) < 1e-4, 'tropopause pressure or density');
[~, ~, ~, rho] = atmosisa(300);   % the design altitude
assert(abs(rho/1.19011 - 1) < 1e-4, 'density at 300 m is %.6f kg/m^3', rho);

%% Quaternions follow the aerospace ZYX, scalar-first, NED-to-body convention
rng(42)
for k = 1:20
    psi = pi*(2*rand - 1);  theta = 0.49*pi*(2*rand - 1);  phi = pi*(2*rand - 1);
    Rx = [1 0 0; 0 cos(phi) sin(phi); 0 -sin(phi) cos(phi)];
    Ry = [cos(theta) 0 -sin(theta); 0 1 0; sin(theta) 0 cos(theta)];
    Rz = [cos(psi) sin(psi) 0; -sin(psi) cos(psi) 0; 0 0 1];
    q = angle2quat(psi, theta, phi);
    assert(isequal(size(q), [1 4]) && abs(norm(q) - 1) < 1e-12, 'angle2quat must return a unit 1x4 quaternion');
    assert(max(max(abs(quat2dcm(q) - Rx*Ry*Rz))) < 1e-12, 'quat2dcm(angle2quat(...)) is not the NED-to-body matrix');
    [r1, r2, r3] = quat2angle(q);
    assert(max(abs([r1 r2 r3] - [psi theta phi])) < 1e-9, 'quat2angle does not invert angle2quat');
    assert(max(abs(quatnormalize(3*q) - q)) < 1e-12, 'quatnormalize');
end

%% Shaping weights have the requested DC, crossover and high-frequency gains
W1 = makeweight(1000, [4 1], 0.5);    % the weights of hinf_design
W3 = makeweight(0.5, [20 1], 10);
g1 = abs(squeeze(freqresp(W1, [0 4 1e9])));
g3 = abs(squeeze(freqresp(W3, [0 20 1e9])));
assert(max(abs(g1(:).'./[1000 1 0.5] - 1)) < 1e-6, 'W1 gains %s', mat2str(g1(:).', 6));
assert(max(abs(g3(:).'./[0.5 1 10] - 1)) < 1e-6, 'W3 gains %s', mat2str(g3(:).', 6));
assert(isstable(W1) && isstable(W3), 'weights must be stable');
