function [K, CL, gamma, W] = hinf_design(Gsp)
%HINF_DESIGN  Mixed-sensitivity H-infinity angle-of-attack controller.
%   [K, CL, gamma] = HINF_DESIGN(Gsp) designs a controller for the
%   elevator-to-AoA channel of a short-period model from shortperiod_model.
%   K acts on the tracking error, delta_e = K*(alpha_ref - alpha) (rad in,
%   rad out), and minimizes the H-infinity norm of
%
%       [ W1*S ; W2*K*S ; W3*T ],   S = 1/(1 + G*K),  T = 1 - S
%
%   (mixsyn), using the central controller for the target gamma = 0.8.
%   CL is that weighted closed loop and gamma its H-infinity norm (at most
%   0.8); gamma < 1 means every weighted specification below is met.
%
%   [K, CL, gamma, W] = HINF_DESIGN(...) also returns the weights in a
%   struct. They are the same at every flight and morphing condition, so the
%   controller changes only because the plant does:
%
%     W1 = makeweight(1000, [4 1], 0.5)   |S| < 1/|W1|: 0.1% steady-state
%                                         error, ~4 rad/s bandwidth, |S| <= 2
%     W2 = 0.1                            control effort; also keeps the
%                                         problem regular (D12 full rank)
%     W3 = makeweight(0.5, [20 1], 10)    |T| < 1/|W3|: roll-off above
%                                         ~20 rad/s, the actuator bandwidth
%                                         (omega_n = 20 rad/s in spec_data)
%
%   These weights are an illustrative design shipped with this repository,
%   not the controllers of the related publications.
%
%   See also SHORTPERIOD_MODEL, HINF_DATASET, MIXSYN.

W.W1 = makeweight(1000, [4 1], 0.5);
W.W2 = 0.1;
W.W3 = makeweight(0.5, [20 1], 10);
W.gamTry = 0.8;

G = Gsp(1, 1);   % elevator -> angle of attack

% Central controller for the fixed target gamTry rather than the optimum
% (about 0.68 here): near the optimal gamma the central controller gets a
% fast, poorly determined pole (hundreds to thousands of rad/s, changing
% erratically from one condition to the next), which is bad both for
% implementation and as a learning target. MATLAB and Octave spell the
% request differently.
if exist('OCTAVE_VERSION', 'builtin')
    [K, CL] = mixsyn(G, W.W1, W.W2, W.W3, 'method', 'sub', 'gmax', W.gamTry);
else
    [K, CL] = mixsyn(G, W.W1, W.W2, W.W3, W.gamTry);
end
gamma = norm(CL, inf);
end
