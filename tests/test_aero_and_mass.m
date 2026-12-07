% Aerodynamic tables and mass properties of the span-sweep morphing UAV.
%
% Script-based tests: each "%%" section is one test. From the repository
% root run  runtests("tests")  in MATLAB, or  addpath tests; run_tests  in
% GNU Octave.

addpath(repo_root())   % the tests do not rely on the current folder
setup_paths
spec_data   % globals: g, SPEC
aero_data   % globals: alp_grd, dele_grd, eta1_grd, eta2_grd, CD_grd, CL_grd, Cm_grd

%% Tables have the documented grids, shapes and types
global alp_grd dele_grd eta1_grd eta2_grd CD_grd CL_grd Cm_grd SPEC
assert(isequal(size(alp_grd), [1 61]), 'AoA grid size');
assert(max(abs(rad2deg(alp_grd) - (-10:0.5:20))) < 1e-12, 'AoA grid is -10:0.5:20 deg');
assert(isequal(dele_grd, [SPEC.dele_ll 0 SPEC.dele_ul]), 'elevator grid');
assert(isequal(eta1_grd, [0 0.5 1]) && isequal(eta2_grd, [0 0.5 1]), 'span and sweep grids');
tables = {CD_grd, CL_grd, Cm_grd};
for k = 1:3
    t = tables{k};
    assert(isa(t, 'double') && isreal(t), 'table %d is not real double', k);
    assert(isequal(size(t), [61 3 3 3]), 'table %d has size %s', k, mat2str(size(t)));
    assert(all(isfinite(t(:))), 'table %d has non-finite entries', k);
end
assert(all(CD_grd(:) > 0), 'drag coefficients must be positive');

%% Interpolation reproduces the tables at their nodes and clamps outside
global alp_grd dele_grd eta1_grd eta2_grd CD_grd CL_grd Cm_grd
rng(1)
for k = 1:25
    i = randi(61);  j = randi(3);  m = randi(3);  n = randi(3);
    [~, ~, ~, ~, Cm, ~, CD, CL] = aero_model(alp_grd(i), 0, 20, 300, [eta1_grd(m); eta2_grd(n)], ...
                                             0, 0, 0, 0, dele_grd(j), 0);
    expected = [CD_grd(i,j,m,n), CL_grd(i,j,m,n), Cm_grd(i,j,m,n)];
    assert(max(abs([CD CL Cm] - expected)) < 1e-12, 'table node (%d,%d,%d,%d) not reproduced', i, j, m, n);
end
[~, ~, ~, ~, Cm1, ~, CD1, CL1] = aero_model(deg2rad(35), 0, 20, 300, [1.5; -0.5], 0, 0, 0, 0, deg2rad(25), 0);
[~, ~, ~, ~, Cm2, ~, CD2, CL2] = aero_model(alp_grd(end), 0, 20, 300, [1; 0], 0, 0, 0, 0, dele_grd(end), 0);
assert(isequal([CD1 CL1 Cm1], [CD2 CL2 Cm2]), 'inputs outside the tables must clamp to the table edge');

%% Wind-to-body rotation of the force coefficients
rng(2)
for k = 1:20
    alp = deg2rad(-10 + 30*rand);  bet = deg2rad(-10 + 20*rand);
    [CX, CY, CZ, ~, ~, ~, CD, CL] = aero_model(alp, bet, 20, 300, rand(2, 1), 0, 0, 0, 0, deg2rad(-10 + 20*rand), 0);
    assert(abs(norm([CX CY CZ]) - norm([CD CL])) < 1e-12, 'the rotation must preserve the magnitude');
    [CX, ~, CZ, ~, ~, ~, CD, CL] = aero_model(alp, 0, 20, 300, rand(2, 1), 0, 0, 0, 0, 0, 0);
    assert(abs(CX - (CL*sin(alp) - CD*cos(alp))) < 1e-12 && abs(CZ + CL*cos(alp) + CD*sin(alp)) < 1e-12, ...
           'body-axis coefficients at zero sideslip');
end

%% Lift and moment tables equal the archived ones; drag differs only by the fuselage fix
global CD_grd CL_grd Cm_grd
archived = load(fullfile(repo_root(), 'matlab.mat'), 'CD_grd', 'CL_grd', 'Cm_grd');   % MATLAB workspace from 2018
assert(isequal(CL_grd, archived.CL_grd) && isequal(Cm_grd, archived.Cm_grd), 'CL or Cm tables changed');
S_xflr = [0.840 0.820 0.810; 0.984 0.962 0.949; 1.129 1.104 1.087];   % XFLR5 reference areas
fuselage = 0.4*0.084/0.84;   % CD_f*S_f/S: fuselage drag on the nominal wing area
for m = 1:3
    for n = 1:3
        % the archived table scaled the fuselage term by S_xflr(m,n)/S_xflr(1,1)
        expected = archived.CD_grd(:,:,m,n) + fuselage*(1 - S_xflr(m,n)/S_xflr(1,1));
        assert(max(max(abs(CD_grd(:,:,m,n) - expected))) < 1e-14, 'drag table at node (%d,%d)', m, n);
    end
end

%% Mass properties are physical and follow the morphing data
global SPEC
rng(3)
for k = 1:20
    [J, p_cg] = mass_dist(rand(2, 1));
    assert(isequal(size(J), [3 3]) && isequal(size(p_cg), [3 1]), 'mass_dist output sizes');
    assert(isequal(J, J.'), 'inertia tensor must be symmetric');
    lambda = sort(eig(J));
    assert(lambda(1) > 0 && lambda(1) + lambda(2) >= lambda(3), ...
           'principal moments must be positive and satisfy the triangle inequality');
    assert(all(p_cg == 0), 'CG offsets are switched off in mass_dist (x_cg data times 0)');
end
J00 = mass_dist([0; 0]);  J10 = mass_dist([1; 0]);  J01 = mass_dist([0; 1]);
assert(abs(J00(2,2) - 96180388451.54/1e9/103.47649*SPEC.mass) < 1e-12, 'J_yy at eta = [0 0]');
assert(J10(2,2) == J00(2,2), 'extending the unswept span moves mass along y only (J_yy unchanged)');
assert(J01(2,2) > J00(2,2), 'sweeping the wing back must raise the pitch inertia');
