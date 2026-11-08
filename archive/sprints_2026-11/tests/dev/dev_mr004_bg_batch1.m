% dev_mr004_bg_batch1 (4 Nov 2026): frame dry run (two-tier allowables, imperial) then the transient DOF check
setenv('MR004_FAMILY', 'imperial');
run(fullfile(fileparts(mfilename('fullpath')), 'dev_mr004_frame_dryrun.m'));
run(fullfile(fileparts(mfilename('fullpath')), 'dev_mr004_transient_check.m'));
