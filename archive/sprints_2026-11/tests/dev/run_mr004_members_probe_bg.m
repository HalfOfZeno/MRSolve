% run_mr004_members_probe_bg (4 Nov 2026): the members probe inside an interactive session on a timer (the PC has no
% memory for another batch MATLAB while the four MR004 corner solves run). Log: tests/results/mr004_members_probe2.log
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
setenv('MR004_FAMILY', 'imperial');
lg = fullfile(root, 'tests', 'results', 'mr004_members_probe2.log'); if isfile(lg), delete(lg); end
t = timer('StartDelay', 2, 'ExecutionMode', 'singleShot', 'TimerFcn', @(~, ~) bgRun(root, lg));
start(t);
function bgRun(root, lg)
diary(lg);
try
    run(fullfile(root, 'tests', 'dev', 'dev_mr004_members_probe.m'));
catch err
    fprintf(2, 'PROBE FAILED: %s\n', getReport(err, 'extended', 'hyperlinks', 'off'));
end
diary('off');
end
