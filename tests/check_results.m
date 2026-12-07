function check_results(reference_csv, tol)
%CHECK_RESULTS  Compare the quickstart dataset with a reference copy.
%   CHECK_RESULTS(reference_csv) compares results/hinf_dataset.csv, as just
%   written by quickstart.m, with reference_csv column by column. Each
%   column's largest absolute difference is divided by the column's largest
%   magnitude; an error is raised if any of these exceeds tol (default 1e-3).
%
%   CI runs it after the quickstart against the committed
%   results/hinf_dataset.csv, so the results shown in the README must stay
%   reproducible from the code on MATLAB and on GNU Octave.

if nargin < 2, tol = 1e-3; end

new = read_csv(fullfile('results', 'hinf_dataset.csv'));
ref = read_csv(reference_csv);
assert(isequal(new.header, ref.header), 'check_results: the CSV columns differ');
assert(isequal(size(new.data), size(ref.data)), 'check_results: the CSV sizes differ');

scale = max(abs(ref.data), [], 1);
scale(scale == 0) = 1;
deviation = max(abs(new.data - ref.data), [], 1)./scale;

fprintf('%-14s %s\n', 'column', 'max |new - reference| / max |reference|');
for k = 1:numel(deviation)
    fprintf('%-14s %.2e\n', new.header{k}, deviation(k));
end
bad = find(deviation > tol);
if ~isempty(bad)
    error('check_results:mismatch', 'results differ from %s by more than %g in: %s', ...
          reference_csv, tol, strjoin(new.header(bad), ', '));
end
fprintf('All %d columns agree to %g.\n', numel(deviation), tol);
end

function t = read_csv(file)
fid = fopen(file, 'r');
assert(fid > 0, 'check_results: cannot open %s', file);
header = fgetl(fid);
fclose(fid);
t.header = strsplit(strtrim(header), ',');
t.data = dlmread(file, ',', 1, 0);
end
