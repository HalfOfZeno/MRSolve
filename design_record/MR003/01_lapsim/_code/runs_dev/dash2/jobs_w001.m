% w001: shadow copies of the three registry / shell files with the new rows, then the new tests on the shadow path
format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0,'runs','_dev','dash2'); C2 = fullfile(D2,'code');
logf = fullfile(D2, 'progress.log'); lg = @(s) writelines(string(datetime('now')) + "  " + string(s), logf, 'WriteMode', 'append'); lg('w001 start');
% ---- solvelineStages: three import rows in 'evaluate'
s = fileread(fullfile(R0, 'solveline', 'solvelineStages.m')); nl = newline; if contains(s, [char(13) newline]), nl = [char(13) newline]; end
a = '''intakeExhaust'', ''Intake + exhaust intent (capsules vs frame, rules)'', ''E'', ''stageIntakeExhaust'', 16}];';
b = ['''intakeExhaust'', ''Intake + exhaust intent (capsules vs frame, rules)'', ''E'', ''stageIntakeExhaust'', 16' nl ...
    '             ''frameStructure'', ''Frame structure record (import: members, load cases, tabs, mounts)'', ''E'', ''stageFrameStructure'', 16' nl ...
    '             ''cornersPack'',   ''Corners pack record (import: hardpoints, actuation, clearances)'', ''E'', ''stageCornersPack'', 16' nl ...
    '             ''cadPackage'',    ''CAD package manifest (import: files, flags)'', ''X'', ''stageCadPackage'', 16}];'];
assert(count(s, a) == 1, 'solvelineStages.m: patch context not found once'); s = strrep(s, a, b);
fid = fopen(fullfile(C2, 'solvelineStages.m'), 'w'); fwrite(fid, s); fclose(fid);
% ---- MRSolve: the three pages become implemented
s = fileread(fullfile(R0, 'app', 'MRSolve.m'));
a = 'IMPLEMENTED = {''Runs'', ''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Robustness''}';
b = 'IMPLEMENTED = {''Runs'', ''Corners'', ''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Structure'', ''Robustness'', ''Export''}';
assert(count(s, a) == 1, 'MRSolve.m: patch context not found once'); s = strrep(s, a, b);
fid = fopen(fullfile(C2, 'MRSolve.m'), 'w'); fwrite(fid, s); fclose(fid);
% ---- stageViews: the shadow copy must be the repo file plus exactly three rows
s0 = strrep(fileread(fullfile(R0, 'solveline', 'stageViews.m')), char(13), ''); s1 = strrep(fileread(fullfile(C2, 'stageViews.m')), char(13), '');
l0 = splitlines(string(s0)); l1 = splitlines(string(s1)); fprintf('stageViews: repo %d lines, shadow %d lines; repo lines missing from the shadow: %d\n', numel(l0), numel(l1), nnz(~ismember(strtrim(l0), strtrim(l1))));
disp(l0(~ismember(strtrim(l0), strtrim(l1))));
addpath(C2); rehash; clear MRSolve stageViews solvelineStages
fprintf('which MRSolve: %s\nwhich stageViews: %s\nwhich solvelineStages: %s\n', which('MRSolve'), which('stageViews'), which('solvelineStages'));
% ---- rule V on the shadow page / view files (the real test scans the repo folders after the install)
io = '(?<![\w.])(load|readtable|save|writetable|fopen|fileread|readlines|readmatrix|dir)\s*\(';
for f = {'pageStructure', 'pageCorners', 'pageExport', 'viewFrameStructure', 'viewCornersPack', 'viewCadPackage'}
    t = regexprep(fileread(fullfile(C2, [f{1} '.m'])), '%[^\n]*', '');
    h = regexp(t, io, 'tokens'); h2 = regexp(t, '(?<![\w.])(bfe\w*|frameFE|fsScoreCar|stage[A-Z]\w*|runSolveline|slSkeletonRead|slMdRead)\s*\(', 'tokens');
    fprintf('%-20s file / solver calls: %d\n', f{1}, numel(h) + numel(h2)); for q = [h, h2], fprintf('     %s\n', q{1}{1}); end
end
lg('w001 patched; tests start');
res = {};
for t = {'test_import_stages', 'test_page_export', 'test_page_corners', 'test_page_structure'}
    lg(['test ' t{1}]);
    r = runtests(fullfile(C2, [t{1} '.m']));
    fprintf('%s: passed %d failed %d incomplete %d (%.0f s)\n', t{1}, nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), sum([r.Duration]));
    for q = r(~[r.Passed])
        fprintf('  NOT PASSED %s\n', q.Name);
        try, d = q.Details.DiagnosticRecord; for j = 1:numel(d), x = d(j).Report; fprintf('%s\n', x(1:min(end, 1800))); end, catch, end
    end
    res{end + 1} = r; %#ok<SAGROW>
end
lg('w001 end');
