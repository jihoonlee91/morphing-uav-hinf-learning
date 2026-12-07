function data = hinf_dataset(eta1_grid, eta2_grid, V, h)
%HINF_DATASET  (condition, controller) pairs across the morphing envelope.
%   data = HINF_DATASET(eta1_grid, eta2_grid, V, h) trims and linearizes the
%   UAV at every point of the span-sweep grid (eta1 = span, eta2 = sweep,
%   each from 0 to 1) at airspeed V [m/s] and altitude h [m], designs one
%   mixed-sensitivity H-infinity AoA controller per point with hinf_design,
%   and returns a struct array with one element per condition (eta1 varies
%   fastest):
%
%     eta1, eta2, V, h                 condition
%     alpha, throttle, elevator        trim (angles in rad)
%     Zalpha, Zdelta, Malpha, Mdelta   short-period stability derivatives
%     gamma                            achieved H-infinity cost (< 1: specs met)
%     K                                controller, delta_e = K*(alpha_ref - alpha)
%     Knum, Kden                       transfer-function coefficients of K in
%                                      descending powers of s, Kden monic;
%                                      a coordinate-free, fixed-length
%                                      description for learning
%
%   data = HINF_DATASET(eta1_grid, eta2_grid) uses V = 20 m/s and h = 300 m,
%   the design condition used throughout this repository.
%
%   Nothing here is random: the same inputs give the same output.
%   Run spec_data and aero_data first; they load the model data as globals.
%
%   See also SHORTPERIOD_MODEL, HINF_DESIGN, QUICKSTART.

if nargin < 3, V = 20; end
if nargin < 4, h = 300; end

[E1, E2] = ndgrid(eta1_grid, eta2_grid);
n = numel(E1);
data = repmat(struct('eta1', [], 'eta2', [], 'V', [], 'h', [], ...
    'alpha', [], 'throttle', [], 'elevator', [], ...
    'Zalpha', [], 'Zdelta', [], 'Malpha', [], 'Mdelta', [], ...
    'gamma', [], 'K', [], 'Knum', [], 'Kden', []), n, 1);

for k = 1:n
    [Gsp, op] = shortperiod_model(V, h, E1(k), E2(k));
    [K, ~, gamma] = hinf_design(Gsp);

    [num, den] = tfdata(tf(K), 'vector');
    num = [zeros(1, numel(den) - numel(num)), num];   % same length as den

    data(k).eta1 = E1(k);
    data(k).eta2 = E2(k);
    data(k).V = V;
    data(k).h = h;
    data(k).alpha = op.alpha;
    data(k).throttle = op.throttle;
    data(k).elevator = op.elevator;
    data(k).Zalpha = op.Zalpha;
    data(k).Zdelta = op.Zdelta;
    data(k).Malpha = op.Malpha;
    data(k).Mdelta = op.Mdelta;
    data(k).gamma = gamma;
    data(k).K = K;
    data(k).Knum = num/den(1);
    data(k).Kden = den/den(1);
end
end
