format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0,'runs','_dev','dash2'); C2 = fullfile(D2,'code'); SN = fullfile(D2, 'snapshots');
fprintf('slHashFiles: %s\nviewScore: %s\nstageScore: %s\nsolvelineStages (repo): %s\n', which('slHashFiles'), which('viewScore'), which('stageScore'), fullfile(R0, 'solveline', 'solvelineStages.m'));
hd = fileparts(which('slHashFiles'));
plan = {'pageStructure.m', fullfile(R0,'app','pages'); 'pageCorners.m', fullfile(R0,'app','pages'); 'pageExport.m', fullfile(R0,'app','pages'); ...
    'viewFrameStructure.m', fullfile(R0,'solveline','views'); 'viewCornersPack.m', fullfile(R0,'solveline','views'); 'viewCadPackage.m', fullfile(R0,'solveline','views'); ...
    'stageFrameStructure.m', fullfile(R0,'solveline','stages'); 'stageCornersPack.m', fullfile(R0,'solveline','stages'); 'stageCadPackage.m', fullfile(R0,'solveline','stages'); ...
    'stageImportLayoutMass.m', fullfile(R0,'solveline','stages'); 'stageImportScore.m', fullfile(R0,'solveline','stages'); ...
    'importStages.m', fullfile(R0,'solveline'); 'slSkeletonRead.m', hd; 'slMdRead.m', hd; ...
    'test_page_structure.m', fullfile(R0,'tests','app'); 'test_page_corners.m', fullfile(R0,'tests','app'); 'test_page_export.m', fullfile(R0,'tests','app'); ...
    'test_import_stages.m', fullfile(R0,'tests','app'); 'appPagesFixture.m', fullfile(R0,'tests','app')};
ex = cellfun(@(n, d) isfile(fullfile(d, n)), plan(:, 1), plan(:, 2));
assert(~any(ex), 'install target exists already: %s', strjoin(plan(ex, 1), ', '));
% ---- the two tracked edits, checked before anything is copied
pM = fullfile(R0, 'app', 'MRSolve.m'); sM = fileread(pM);
a = 'IMPLEMENTED = {''Runs'', ''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Robustness''}';
b = 'IMPLEMENTED = {''Runs'', ''Corners'', ''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Structure'', ''Robustness'', ''Export''}';
assert(count(sM, a) == 1, 'MRSolve.m: IMPLEMENTED line not found once');
pV = fullfile(R0, 'solveline', 'stageViews.m'); sV = fileread(pV); nl = newline; if contains(sV, [char(13) newline]), nl = [char(13) newline]; end
av = '''intakeExhaust'', {{@viewIntakeExhaust, 1}});       % 18 Nov 2026: capsules vs frame and rules (Intake & exhaust page)';
bv = ['''intakeExhaust'', {{@viewIntakeExhaust, 1}}, ...    % 18 Nov 2026: capsules vs frame and rules (Intake & exhaust page)' nl ...
    '    ''frameStructure'', {{@viewFrameStructure, 1}}, ...  % 20 Nov 2026: frame record import: elements, load cases, tabs, mounts (Structure page)' nl ...
    '    ''cornersPack'', {{@viewCornersPack, 1}}, ...        % 20 Nov 2026: corner record import: hardpoints, actuation, clearances (Corners page)' nl ...
    '    ''cadPackage'', {{@viewCadPackage, 1}});             % 20 Nov 2026: CAD package manifest and flag list (Export / CAD page)'];
assert(count(sV, av) == 1, 'stageViews.m: last registry row not found once');
copyfile(pM, fullfile(SN, 'MRSolve.m.before_install')); copyfile(pV, fullfile(SN, 'stageViews.m.before_install'));
for k = 1:size(plan, 1), copyfile(fullfile(C2, plan{k, 1}), fullfile(plan{k, 2}, plan{k, 1})); end
fid = fopen(pM, 'w'); fwrite(fid, strrep(sM, a, b)); fclose(fid);
fid = fopen(pV, 'w'); fwrite(fid, strrep(sV, av, bv)); fclose(fid);
rmpath(C2); clear functions; rehash;
fprintf('installed %d files; which MRSolve: %s | stageViews: %s | pageStructure: %s | importStages: %s | slMdRead: %s\n', size(plan, 1), which('MRSolve'), which('stageViews'), which('pageStructure'), which('importStages'), which('slMdRead'));
disp(MRSolve.IMPLEMENTED); disp(stageViews());
[st, tx] = system('git status --short -- app solveline tests docs'); disp(tx);
[st, tx] = system('git diff --stat'); disp(tx);
r = runtests(fullfile(R0, 'tests', 'app'));
fprintf('tests/app: passed %d failed %d incomplete %d of %d (%.0f s)\n', nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), numel(r), sum([r.Duration]));
for q = r(~[r.Passed]), fprintf('  NOT PASSED %s\n', q.Name); try, d = q.Details.DiagnosticRecord; for j = 1:numel(d), x = d(j).Report; fprintf('%s\n', x(1:min(end, 1200))); end, catch, end, end
T = table(r); G = groupsummary(table(extractBefore(string({r.Name}'), '/'), [r.Passed]', 'VariableNames', {'file', 'passed'}), 'file', 'sum', 'passed'); disp(G);
