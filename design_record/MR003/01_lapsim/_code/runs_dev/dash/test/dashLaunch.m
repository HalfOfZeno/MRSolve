function [app, run] = dashLaunch(visible)
%DASHLAUNCH Build a run record for the two shadow stages and open the dashboard on it (18 Nov 2026, SHADOW).
%
%   app = dashLaunch          visible window, pages 'Aero map' and 'Intake & exhaust' in the left list
%   app = dashLaunch(false)   hidden (snapshots, tests)
% Run from anywhere after `setup` at the suite root:  addpath(<suite>\runs\_dev\dash\test); app = dashLaunch;
% What it does, all under runs/_dev/dash:
%   1. writes test/MRSolveDash.m = app/MRSolve.m with the four-line merge patch (MERGE_NOTES.md) under a new class name;
%   2. runs the 'intent' solveline of dashStages on spec id MR003A with root = runs/_dev/dash/root (stage cache there);
%   3. writes each stage's view file beside its cached output - what runSolveline does itself once stageViews has
%      the two rows;
%   4. opens MRSolveDash on RunStore(root).
if nargin < 1, visible = true; end
here = fileparts(mfilename('fullpath')); dash = fileparts(here); root = fullfile(dash, 'root');
addpath(fullfile(dash, 'code')); addpath(here);
src = fileread(fullfile(suiteRoot(), 'app', 'MRSolve.m'));
rep = {'''Mass'', ''Aero'', ''Lap'', ''Structure''', '''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Structure'''
    '''Mass & layout'', ''Aero map'', ...', '''Mass & layout'', ''Aero map'', ''Intake & exhaust'', ...'
    '{''M1'', ''M2'', ''M3'', ''M6'', ''M5'', ''M6'', ''M1'',', '{''M1'', ''M2'', ''M3'', ''M6'', ''M5'', ''M6'', ''M6'', ''M1'','
    'IMPLEMENTED = {''Runs'', ''Mass'', ''Lap'', ''Robustness''}', 'IMPLEMENTED = {''Runs'', ''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Robustness''}'};
for k = 1:size(rep, 1)
    if ~contains(src, rep{k, 1}), error('dashLaunch:patch', 'app/MRSolve.m changed: patch line %d no longer applies.', k); end
    src = strrep(src, rep{k, 1}, rep{k, 2});
end
src = regexprep(src, '\<MRSolve\>', 'MRSolveDash');
fid = fopen(fullfile(here, 'MRSolveDash.m'), 'w'); fwrite(fid, src); fclose(fid); rehash;
if ~isfolder(root), mkdir(root); end
run = runSolveline(struct('id', 'MR003A'), 'intent', struct('root', root, 'registry', 'dashStages', 'quiet', true));
S = RunStore(root); R = S.run(run.runId);
views = struct('intakeExhaust', @viewIntakeExhaust, 'aeroPackage', @viewAeroPackage);
for k = 1:numel(R.stages)
    f = fullfile(root, R.stages(k).outputsPath); L = load(f, 'out');
    V = views.(R.stages(k).name)(L.out); %#ok<NASGU>
    [d, n] = fileparts(f); save(fullfile(d, [n '.view.mat']), 'V', '-v7');
end
app = MRSolveDash(S, run.runId, '', struct('visible', visible));
end
