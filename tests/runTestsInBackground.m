function logFile = runTestsInBackground(subset, outName)
%RUNTESTSINBACKGROUND run_all_tests in a separate MATLAB (the interactive
% session stays free). subset: '' (all), a subfolder, or a cellstr of
% subfolders / test file names, e.g. runTestsInBackground({'test_ranked', 'test_fixed'}, 'p5h').
% Output: tests/results/<outName>.log while running, <outName>.txt when done.
if nargin < 1, subset = ''; end
if nargin < 2 || isempty(outName), outName = 'last'; end
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
logFile = fullfile(here, 'results', [outName '.log']);
if exist(fullfile(here, 'results', [outName '.txt']), 'file'), delete(fullfile(here, 'results', [outName '.txt'])); end
if isempty(subset)
    call = sprintf('run_all_tests([], ''%s'');', outName);
elseif iscell(subset)
    % a list of subfolders and / or test file names (16 Oct 2026)
    call = sprintf('run_all_tests({%s}, ''%s'');', strjoin(cellfun(@(c) ['''' c ''''], subset, 'UniformOutput', false), ', '), outName);
else
    call = sprintf('run_all_tests(''%s'', ''%s'');', subset, outName);
end
% the call goes through a small script file: braces and commas inside the
% -batch string do not survive cmd.exe's quoting (16 Oct 2026)
callFile = fullfile(here, 'results', [outName '_call.m']);
fid = fopen(callFile, 'w'); fprintf(fid, '%s\n', call); fclose(fid);
exe = fullfile(matlabroot, 'bin', 'matlab.exe');
cmd = sprintf('start "" /B "%s" -batch "cd(''%s''); setup; run(''%s'');" > "%s" 2>&1', exe, root, strrep(callFile, '''', ''''''), logFile);
system(cmd);
end
