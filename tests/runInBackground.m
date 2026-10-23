function logFile = runInBackground(scriptFile, outName)
%RUNINBACKGROUND Run any suite script in a SEPARATE MATLAB process (like
% runTestsInBackground), so a long job - the whole-car optimizer, a
% sensitivity study - survives whatever happens to the interactive session
% (an MCP / tool reconnect interrupts the session's running script silently;
% two whole-car runs were lost that way on 5-6 Oct 2026).
%   logFile = runInBackground('tests/dev_opt_car2.m')
%   logFile = runInBackground('tests/dev_opt_car2.m', 'opt_car_bg')
% Returns immediately. The script's own result files appear as usual; the
% process's command-window output goes to tests/results/<outName>.log.
if nargin < 2 || isempty(outName), [~, outName] = fileparts(scriptFile); end
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
if ~isfile(scriptFile), scriptFile = fullfile(root, scriptFile); end
if ~isfile(scriptFile), error('runInBackground:noFile', 'Script not found: %s', scriptFile); end
logFile = fullfile(here, 'results', [outName '.log']);
exe = fullfile(matlabroot, 'bin', 'matlab.exe');
call = sprintf('cd(''%s''); setup; run(''%s'');', root, strrep(scriptFile, '''', ''''''));
cmd = sprintf('start "" /B "%s" -batch "%s" > "%s" 2>&1', exe, call, logFile);
system(cmd);
fprintf('Launched %s in a separate MATLAB; output in %s\n', scriptFile, logFile);
end
