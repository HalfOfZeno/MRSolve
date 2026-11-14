function results = run_all_tests(subset, outName)
%RUN_ALL_TESTS Run the suite's tests and write tests/results/<outName>.txt.
%   run_all_tests()                        every tests/ subfolder
%   run_all_tests('kinematics')            one subfolder
%   run_all_tests({'test_ranked', 'test_fixed'}, 'p5h')   test files by name (16 Oct 2026)
% Designed to be launched in a separate MATLAB process (see runTestsInBackground.m)
% so that a long suite never blocks the interactive session.
import matlab.unittest.TestSuite
here = fileparts(mfilename('fullpath'));
setup();
if nargin < 1 || isempty(subset), subset = {'car', 'kinematics', 'lapsim', 'track', 'tires', 'sweep', 'opt', 'cad', 'app', 'solveline', 'powertrain', 'road'}; end   % 'track' added 8 Nov 2026
if ischar(subset) || isstring(subset), subset = cellstr(subset); end
if nargin < 2 || isempty(outName), outName = 'last'; end
suite = [];
for k = 1:numel(subset)
    % a tests/ subfolder name, or a test file name ('test_ranked', 'opt/test_ranked.m') anywhere under tests/ (16 Oct 2026)
    if isfolder(fullfile(here, subset{k}))
        suite = [suite, TestSuite.fromFolder(fullfile(here, subset{k}))]; %#ok<AGROW>
        continue
    end
    name = subset{k}; if ~endsWith(name, '.m'), name = [name '.m']; end %#ok<AGROW>
    if isfile(fullfile(here, name)), f = fullfile(here, name);
    else
        d = dir(fullfile(here, '**', name));
        d = d(~contains({d.folder}, [filesep 'results']) & ~contains({d.folder}, [filesep 'dev']));
        if isempty(d), warning('run_all_tests:unknown', 'No tests folder or test file "%s" under %s - skipped.', subset{k}, here); continue, end
        f = fullfile(d(1).folder, d(1).name);
    end
    suite = [suite, TestSuite.fromFile(f)]; %#ok<AGROW>
end
if isempty(suite), error('run_all_tests:empty', 'No tests selected.'); end
t0 = tic;
results = run(suite);
dt = toc(t0);
tbl = table(results);
outFile = fullfile(here, 'results', [outName '.txt']);
fid = fopen(outFile, 'w');
fprintf(fid, 'FSAE_SimSuite tests  %s  (%.1f s)\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')), dt);
fprintf(fid, 'PASSED %d  FAILED %d  INCOMPLETE %d  of %d\n', nnz([results.Passed]), nnz([results.Failed]), nnz([results.Incomplete]), numel(results));
bad = results(~[results.Passed]);
for k = 1:numel(bad)
    fprintf(fid, '\n--- %s\n', bad(k).Name);
    d = bad(k).Details;
    if isfield(d, 'DiagnosticRecord')
        for j = 1:numel(d.DiagnosticRecord)
            fprintf(fid, '%s\n', d.DiagnosticRecord(j).Report);
        end
    end
end
fprintf(fid, '\nAll tests:\n');
for k = 1:height(tbl)
    fprintf(fid, '%-6s %7.2fs  %s\n', char(string(tbl.Passed(k))), tbl.Duration(k), tbl.Name{k});
end
fclose(fid);
fprintf('Wrote %s: %d passed, %d failed\n', outFile, nnz([results.Passed]), nnz([results.Failed]));
end
