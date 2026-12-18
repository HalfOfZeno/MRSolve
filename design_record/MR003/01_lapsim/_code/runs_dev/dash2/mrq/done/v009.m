format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0,'runs','_dev','dash2'); C2 = fullfile(D2,'code'); addpath(C2); 
% ---- page notes name the solveline that really holds these stages
for f = {'pageStructure', 'pageCorners', 'pageExport'}
    p = fullfile(C2, [f{1} '.m']); s = fileread(p); n = count(s, '(evaluate solveline, stage'); s = strrep(s, '(evaluate solveline, stage', '(import solveline, stage');
    fid = fopen(p, 'w'); fwrite(fid, s); fclose(fid); fprintf('%s: %d note(s) changed\n', f{1}, n);
end
clear functions; rehash;
% ---- where is the CAD package (outside the checkout)?
pk = '';
for p = {'C:\Users\yoges\Desktop', 'C:\Users\yoges\Downloads', 'C:\Users\yoges\Documents\MidnightRacing', 'C:\Users\yoges\OneDrive', fullfile(R0, 'Claude outputs'), fullfile(R0, 'proposals')}
    if ~isfolder(p{1}), continue, end
    d = [dir(fullfile(p{1}, '**', '*CAD_package*')); dir(fullfile(p{1}, '**', '*r6p2_skeleton*.csv'))];
    for k = 1:min(numel(d), 10), fprintf('found: %s | %s\n', fullfile(d(k).folder, d(k).name), d(k).date); end
end
% ---- intake / exhaust inputs: rev G capsules (CAD pack) with the r6.2 frame record's engine cloud and stations
L = load(fullfile(R0,'runs','_dev','frame2','r6p2_final.mat')); q2 = load(fullfile(R0,'runs','_dev','cadpack','ie_aero','ie_revG.mat'));
ko5 = struct('ie', q2.ie, 'cloud', L.r62.I.cloud); I5 = struct('S', L.r62.I.S);
src = 'ko5.ie = runs/_dev/cadpack/ie_aero/ie_revG.mat (ie); ko5.cloud, I5.S = runs/_dev/frame2/r6p2_final.mat (r62.I.cloud, r62.I.S); assembled 20 Nov 2026, nothing edited'; %#ok<NASGU>
IEF = fullfile(D2, 'mr003a_ie_revG_inputs.mat'); save(IEF, 'ko5', 'I5', 'src');
SK = fullfile(R0,'runs','_dev','cadpack','frame','MR003_frame_r6p2_skeleton.csv');
so = struct('layoutMass', struct('layoutRun', '20261116T223158_9ca398'), 'aeroPackage', struct('skeletonFile', SK), ...
    'intakeExhaust', struct('skeletonFile', SK, 'clearFile', '', 'ieFile', IEF), ...
    'cadPackage', struct('packageDir', fullfile(R0,'runs','_dev','cadpack'), 'sourceDir', ''));
o = struct('registry', 'importStages', 'stageOpts', so);
try
    runJ = runSolveline(struct('id', 'MR003A'), 'import', o);
    fprintf('RUN %s status %s\n', runJ.runId, runJ.status); writelines(runJ.runId, fullfile(D2, 'mr003a_run_id_full.txt'));
    for k = 1:numel(runJ.stages), s = runJ.stages(k); fprintf('  %-14s %-10s %.1f s | %s\n', s.name, s.status, s.wall_s, s.gate.message); for w = 1:numel(s.warnings), fprintf('       warning: %s\n', s.warnings{w}); end, end
catch e
    disp(getReport(e, 'extended', 'hyperlinks', 'off'));
end
