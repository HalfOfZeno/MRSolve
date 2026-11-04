% dev_mr004_frame_dryrun (4 Nov 2026): the stage-3 frame chain on the MR004 car with the CURRENT geometry (before the MR004
% corner solves finish) - export -> frameMacroModel (rear damper bridge, diff into post nodes) -> member optimiser with the
% brace synthesis. Catches bugs before the real stage 3. Log: tests/results/mr004_frame_dryrun.log (timer, see run_bg).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR004'); o3 = fullfile(root, 'reports', 'MR003');
car4 = carMR004(struct('frame', false)); Ly = load(fullfile(o3, 'MR003_layout.mat'));
vf = fullfile(out, 'dryrun_variables.txt'); X = exportFrameVariables(car4, Ly.S, Ly.B, vf); disp(X.tabs);
FM = frameMacroModel(vf); fprintf('frame model: %d nodes, %d elements, %d members, snaps %d\n', size(FM.X, 1), size(FM.E, 1), height(FM.members), height(FM.snaps));
disp(FM.members(contains(FM.members.name, {'bridge', 'rocker', 'damper'}), {'name', 'role', 'length_mm'}));
fn = fieldnames(FM.loadNode); disp(fn');
fam = getenv('MR004_FAMILY'); if isempty(fam), fam = 'imperial'; end
t0 = tic; R = optimizeFrameMembers(FM, car4, struct('debug', true, 'family', fam)); fprintf('optimiser %.0f s\n', toc(t0));
fprintf('frame %.2f kg (MR003 sizes %.2f), K_FE %.0f (%.0f), car K %.0f, points %+.2f, stuck: %s\n', R.mass_kg, R.baseline.mass_kg, R.K_NmPerDeg, R.baseline.K_NmPerDeg, R.Kcar_NmPerDeg, R.pointsDelta, strjoin(R.stuck', ', '));
disp(R.skus); if ~isempty(R.braces), disp(R.braces(:, {'pair', 'loadPoint', 'host', 'toMember', 'length_mm', 'score'})); end
disp(R.mountFlags); disp(R.notes');
disp(sortrows(R.members(:, {'member', 'ruleClass', 'sku', 'mass_kg', 'stressRatio', 'bucklingRatio', 'governingCase'}), 'stressRatio', 'descend'));
save(fullfile(out, ['frame_dryrun_' fam '.mat']), 'R', 'FM', 'X');
fprintf('DRYRUN DONE %s\n', datestr(now));
