function [T, a, P, rho] = atmosisa(h)
%ATMOSISA  International Standard Atmosphere (GNU Octave stand-in).
%   [T, a, P, rho] = ATMOSISA(h) returns temperature [K], speed of sound
%   [m/s], pressure [Pa] and density [kg/m^3] at geopotential height h [m].
%
%   Octave-only replacement for the Aerospace Toolbox function of the same
%   name; setup_paths adds this folder to the path only under Octave. It
%   uses the same constants and layers as the MATLAB function: a troposphere
%   with a 6.5 K/km lapse rate up to 11 km and an isothermal layer up to
%   20 km. Heights outside [0, 20000] m are held at the limits.

g0    = 9.80665;   % gravitational acceleration [m/s^2]
R     = 287.0531;  % specific gas constant of air [J/(kg K)]
gam   = 1.4;       % ratio of specific heats
L     = 0.0065;    % troposphere lapse rate [K/m]
T0    = 288.15;    % sea-level temperature [K]
P0    = 101325;    % sea-level pressure [Pa]
h_tp  = 11000;     % tropopause [m]
h_max = 20000;     % top of the isothermal layer [m]

h = min(max(h, 0), h_max);

T_tp = T0 - L*h_tp;
P_tp = P0*(T_tp/T0)^(g0/(L*R));

T = T0 - L*min(h, h_tp);
P = P0*(T/T0).^(g0/(L*R));
upper = h > h_tp;
P(upper) = P_tp*exp(-g0*(h(upper) - h_tp)/(R*T_tp));

rho = P./(R*T);
a   = sqrt(gam*R*T);
end
