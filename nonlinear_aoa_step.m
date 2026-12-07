function [t, y] = nonlinear_aoa_step(op, K, dalpha, t_final)
%NONLINEAR_AOA_STEP  AoA step of an H-infinity loop on the nonlinear model.
%   [t, y] = NONLINEAR_AOA_STEP(op, K, dalpha, t_final) closes the loop
%   delta_e = elevator_trim + K*(alpha_ref - alpha) around the nonlinear
%   longitudinal equations of motion in model_lon.m and integrates them with
%   ode45 from the trim in op (from shortperiod_model) for t_final seconds, with
%   the throttle held at trim and alpha_ref = alpha_trim + dalpha [rad] from
%   t = 0. The elevator command is limited to the deflection range in
%   spec_data (SPEC.dele_ll, SPEC.dele_ul).
%
%   y has one row per output time t and the columns
%   [VT alpha q theta h delta_e]  (m/s, rad, rad/s, rad, m, rad).
%
%   model_lon.m is the S-function of the Simulink models in this repository;
%   its derivative and output branches are plain MATLAB, so no Simulink is
%   needed here. Run spec_data and aero_data first.
%
%   See also SHORTPERIOD_MODEL, HINF_DESIGN, MODEL_LON.

global SPEC

[Ak, Bk, Ck, Dk] = ssdata(K);
nk = size(Ak, 1);
lim = [SPEC.dele_ll, SPEC.dele_ul];
alpha_ref = op.alpha + dalpha;

x0 = [op.V; op.alpha; 0; op.alpha; op.h];   % VT alpha q theta h, level flight
rhs = @(t, z) closed_loop(t, z, Ak, Bk, Ck, Dk, op, alpha_ref, lim);
options = odeset('RelTol', 1e-6, 'AbsTol', 1e-8);
[t, z] = ode45(rhs, [0 t_final], [x0; zeros(nk, 1)], options);

y = zeros(numel(t), 6);
for k = 1:numel(t)
    y(k, :) = [z(k, 1:5), elevator(z(k, :).', Ck, Dk, op, alpha_ref, lim)];
end
end

function dz = closed_loop(t, z, Ak, Bk, Ck, Dk, op, alpha_ref, lim)
e = alpha_ref - z(2);
dele = elevator(z, Ck, Dk, op, alpha_ref, lim);
dx = model_lon(t, z(1:5), [op.eta(:); dele; op.throttle], 1);
dz = [dx; Ak*z(6:end) + Bk*e];
end

function dele = elevator(z, Ck, Dk, op, alpha_ref, lim)
e = alpha_ref - z(2);
dele = op.elevator + Ck*z(6:end) + Dk*e;
dele = min(max(dele, lim(1)), lim(2));
end
