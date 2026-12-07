function ok = run_tests(filter)
%RUN_TESTS  Run the script-based tests in this folder (GNU Octave or MATLAB).
%   RUN_TESTS runs every tests/test_*.m file the way MATLAB runs script-based
%   unit tests: the code before the first "%%" line is shared setup that runs
%   before each test, and each "%%" section is one test, run in a fresh
%   workspace. It prints one line per test and a summary, and raises an
%   error if any test fails, so "octave --eval run_tests" exits non-zero.
%
%   ok = RUN_TESTS returns true when every test passes instead of raising.
%   RUN_TESTS(filter) runs only the files whose name contains filter.
%
%   In MATLAB, runtests("tests") from the repository root runs the same test
%   files plus the MATLAB-only SmokeTest.m; CI uses that.

if nargin < 1, filter = ''; end

tests_dir = fileparts(mfilename('fullpath'));
root = fileparts(tests_dir);
previous = cd(root);              % the shared setup expects the repository root
restore = onCleanup(@() cd(previous));

files = dir(fullfile(tests_dir, 'test_*.m'));
if ~isempty(filter)
    files = files(~cellfun('isempty', strfind({files.name}, filter)));
end

passed = 0;
failed = {};
t_all = tic;
for f = 1:numel(files)
    [shared, names, bodies] = split_sections(fullfile(tests_dir, files(f).name));
    fprintf('%s\n', files(f).name);
    for k = 1:numel(names)
        t_test = tic;
        message = run_one(shared, bodies{k});
        if isempty(message)
            passed = passed + 1;
            fprintf('  PASS  %s (%.1f s)\n', names{k}, toc(t_test));
        else
            failed{end+1} = sprintf('%s > %s', files(f).name, names{k}); %#ok<AGROW>
            fprintf('  FAIL  %s (%.1f s)\n        %s\n', names{k}, toc(t_test), message);
        end
    end
end

fprintf('\n%d passed, %d failed in %.1f s\n', passed, numel(failed), toc(t_all));
for k = 1:numel(failed)
    fprintf('  failed: %s\n', failed{k});
end

if nargout > 0
    ok = isempty(failed);
elseif ~isempty(failed)
    error('run_tests:failed', '%d test(s) failed', numel(failed));
end
end

function message = run_one(shared__, body__)
% Evaluate the shared setup and one test section in this function's own
% workspace, so tests cannot see each other's variables.
message = '';
try
    eval(shared__);
    eval(body__);
catch err
    message = err.message;
    if ~isempty(err.stack)
        message = sprintf('%s (in %s, line %d)', message, err.stack(1).name, err.stack(1).line);
    end
end
end

function [shared, names, bodies] = split_sections(file)
% Split a script into the code before the first "%%" line and the sections.
lines = regexp(fileread(file), '\r?\n', 'split');
starts = find(~cellfun('isempty', regexp(lines, '^\s*%%(\s|$)', 'once')));
if isempty(starts)
    shared = strjoin(lines, sprintf('\n'));
    names = {};
    bodies = {};
    return
end
shared = strjoin(lines(1:starts(1)-1), sprintf('\n'));
ends = [starts(2:end) - 1, numel(lines)];
names = cell(1, numel(starts));
bodies = cell(1, numel(starts));
for k = 1:numel(starts)
    names{k} = strtrim(regexprep(lines{starts(k)}, '^\s*%%', ''));
    bodies{k} = strjoin(lines(starts(k)+1:ends(k)), sprintf('\n'));
end
end
