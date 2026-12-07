function [Gsp, op] = shortperiod_model(V, h, eta1, eta2)
%SHORTPERIOD_MODEL  Short-period model of the morphing UAV at one condition.
%   [Gsp, op] = SHORTPERIOD_MODEL(V, h, eta1, eta2) trims straight and level
%   flight at airspeed V [m/s] and altitude h [m] for the morphing
%   configuration eta = [eta1 eta2] (span and sweep, each from 0 to 1),
%   linearizes the longitudinal dynamics with lti_model, and keeps the
%   short-period part the same way main.m does (without its actuator):
%
%       d/dt [alpha; q] = [Zalpha/V 1; Malpha 0]*[alpha; q] + [Zdelta/V; Mdelta]*delta_e
%       y = [alpha; q]                       (rad, rad/s; input delta_e in rad)
%
%   op is a struct with the condition (V, h, eta), the trim (alpha,
%   throttle, elevator; angles in rad), the stability derivatives Zalpha,
%   Zdelta [m/s^2/rad] and Malpha, Mdelta [1/s^2], and the full
%   longitudinal model Glon (states VT, alpha, q, theta; inputs throttle,
%   elevator).
%
%   Run spec_data and aero_data first; they load the model data as globals.
%
%   See also LTI_MODEL, HINF_DESIGN, HINF_DATASET.

[Glon, alp_trim, delt_trim, dele_trim] = lti_model(V, h, eta1, eta2);

Zalpha = Glon.A(2,2)*V;
Zdelta = Glon.B(2,2)*V;
Malpha = Glon.A(3,2);
Mdelta = Glon.B(3,2);

Gsp = ss([Zalpha/V 1; Malpha 0], [Zdelta/V; Mdelta], eye(2), zeros(2,1));

op = struct('V', V, 'h', h, 'eta', [eta1 eta2], ...
            'alpha', alp_trim, 'throttle', delt_trim, 'elevator', dele_trim, ...
            'Zalpha', Zalpha, 'Zdelta', Zdelta, 'Malpha', Malpha, 'Mdelta', Mdelta, ...
            'Glon', Glon);
end
