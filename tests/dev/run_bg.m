% run_bg (4 Nov 2026): run a dev script inside this interactive session on a timer (no memory for another batch MATLAB
% while the corner solves run). Set env RUN_BG_SCRIPT (path under tests/dev) and RUN_BG_LOG (under tests/results) first.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
scr = fullfile(root, 'tests', 'dev', getenv('RUN_BG_SCRIPT')); lg = fullfile(root, 'tests', 'results', getenv('RUN_BG_LOG'));
if isfile(lg), delete(lg); end
tRun = timer('StartDelay', 2, 'ExecutionMode', 'singleShot', 'TimerFcn', @(~, ~) bgRun(scr, lg));
start(tRun);
function bgRun(scr, lg)
diary(lg);
try
    run(scr);
catch err
    fprintf(2, 'RUN FAILED: %s\n', getReport(err, 'extended', 'hyperlinks', 'off'));
end
diary('off');
end
