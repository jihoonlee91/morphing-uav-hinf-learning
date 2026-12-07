function setup_paths()
%SETUP_PATHS  Put this repository on the MATLAB or GNU Octave path.
%   SETUP_PATHS adds the repository root to the path, wherever it is called
%   from. Then
%     - in MATLAB it adds the bundled LPVTools v1.0 the same way LPVTools'
%       own addlpv.m does (needed by main.m and morphing_eig.m);
%     - in GNU Octave it loads the control and optim packages and adds
%       compat/octave, which supplies the handful of MATLAB toolbox functions
%       the aircraft model calls (atmosisa, angle2quat, quat2dcm, quat2angle,
%       quatnormalize, makeweight, optimoptions). LPVTools needs MATLAB and
%       is not added.
%
%   The model data are loaded separately, as before:  spec_data; aero_data

root = fileparts(mfilename('fullpath'));

if exist('OCTAVE_VERSION', 'builtin')
    % Quiet the expected notices: example.m shadows Octave's example(), and
    % the statistics package (an optim dependency) shadows a few core functions.
    state = warning('off', 'Octave:shadowed-function');
    restore = onCleanup(@() warning(state));
    addpath(root);
    pkg('load', 'control');
    pkg('load', 'optim');
    addpath(fullfile(root, 'compat', 'octave'));
else
    addpath(root);
    lpv = fullfile(root, 'LPVToolsV1.0');
    addpath(lpv, fullfile(lpv, 'LPVutil'), fullfile(lpv, 'LPVutil', 'IQCfiles'), ...
            fullfile(lpv, 'Documentation'));
end
end
