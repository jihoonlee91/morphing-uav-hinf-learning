function root = repo_root()
%REPO_ROOT  Absolute path of this repository (the parent of tests/).
%   The test files call it so they do not depend on the current folder:
%   MATLAB's test runner does not keep the repository root as the current
%   folder while it runs the tests in tests/.

root = fileparts(fileparts(mfilename('fullpath')));
end
