function options = optimoptions(solver, varargin)
%OPTIMOPTIONS  Solver options (GNU Octave stand-in).
%   options = OPTIMOPTIONS(solver, Name, Value, ...) returns an optimset
%   structure with the given name/value pairs, which is what the fmincon of
%   the Octave optim package expects. The solver name is ignored.
%
%   The optim package maps 'Algorithm','sqp' to its 'lm_feasible' backend,
%   which stalls on this repository's trim problem at the initial guess.
%   'sqp' is therefore sent to the package's 'octave_sqp' backend, which
%   wraps Octave's own SQP solver.

options = optimset(varargin{:});
if strcmpi(optimget(options, 'Algorithm', ''), 'sqp')
    options = optimset(options, 'Algorithm', 'octave_sqp');
end
end
