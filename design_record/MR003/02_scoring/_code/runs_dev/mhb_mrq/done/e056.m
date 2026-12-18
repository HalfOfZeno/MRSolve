% e056: (a) copy the corrected e055 tab CSV (OneDrive tabs_r6p3d_fix) over C:\MR003_CAD\MR003_tabs_r6p3d_fix.csv; (b) read-only probe of r6p3d_final.mat for the r6.3e build
s6 = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\tabs_r6p3d_fix\MR003_tabs_r6p3d_fix.csv'; d6 = 'C:\MR003_CAD\MR003_tabs_r6p3d_fix.csv';
[ok6, m6] = copyfile(s6, d6, 'f'); t6 = fileread(d6); fprintf('copy CSV: %d %s | withdrawn flag still present: %d | e055 text present: %d\n', ok6, m6, contains(t6, 'likely FAIL'), contains(t6, 'e055: ear forces'));
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); addpath(fullfile(R0, 'runs', '_dev', 'frame'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'frame2'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'mhb'), '-begin'); rehash path;
D = getfield(load(fullfile(R0, 'runs', '_dev', 'frame2', 'r6p3d_final.mat')), 'r63d');
fprintf('r63d fields: %s\n', strjoin(fieldnames(D)', ', '));
fprintf('Ms fields: %s\n', strjoin(fieldnames(D.Ms)', ', '));
mm = D.Ms.members; fprintf('members vars: %s | rows %d\n', strjoin(mm.Properties.VariableNames, ', '), height(mm));
fprintf('cls: %s\ntube: %s\n', strjoin(unique(mm.cls)', ', '), strjoin(unique(mm.tube)', ', '));
disp(head(mm, 3));
k = ismember(mm.cls, {'engine', 'plate', 'mount'}) | contains(mm.a, {'EA','EB','EC','ED','EL'}) | contains(mm.b, {'EA','EB','EC','ED','EL'}) | contains(mm.a, 'DL') | contains(mm.b, 'DL') | contains(mm.a, 'DH') | contains(mm.b, 'DH');
disp(mm(k, :));
nn = fieldnames(D.Ms.allNodes); fprintf('allNodes (%d): %s\n', numel(nn), strjoin(nn', ' '));
for q = {'DLa', 'DLb', 'DHa', 'DHb', 'EA', 'EB', 'EC', 'ED', 'ELa', 'ELb', 'PM', 'PB', 'CU', 'RS', 'RK', 'PU', 'BX'}, if isfield(D.Ms.allNodes, q{1}), fprintf('  %s %s\n', q{1}, mat2str(D.Ms.allNodes.(q{1}), 7)); end, end
if isfield(D.Ms, 'hosts'), disp(D.Ms.hosts); end
fprintf('rel: %s\n', class(D.rel)); try, disp(D.rel); catch, end
try, for j = 1:numel(D.rel), disp(D.rel(j)); end, catch, end
fprintf('aero: '); disp(D.aero);
fprintf('cases: %d\n', numel(D.cases)); try, disp(struct2table(rmfield(D.cases, intersect(fieldnames(D.cases), {'F'})), 'AsArray', true)); catch me, fprintf('%s\n', me.message); try, disp(D.cases(1)); catch, end, end
Q = D.o.Q; fprintf('Q fields: %s\nQ.R fields: %s\n', strjoin(fieldnames(Q)', ', '), strjoin(fieldnames(Q.R)', ', ')); fprintf('elForce size %s; cases %s; kinds %s\n', mat2str(size(Q.R.elForce)), strjoin(Q.cases, ' | '), strjoin(Q.kind, ' | '));
er = find(contains(Q.lab, {'EA', 'EB', 'EC', 'ED', 'EL', 'CP'}) | strcmp(Q.role, 'engine')); for j = er(:)', fprintf('  el %d %s role %s nodes %d-%d\n', j, Q.lab{j}, Q.role{j}, Q.E(j, 1), Q.E(j, 2)); end
fprintf('K %.2f Kn %.2f tubeKg %.3f hot %d\n', D.K, D.Kn, D.tubeKg, D.hot);
r62 = getfield(load(fullfile(R0, 'runs', '_dev', 'frame2', 'r6p2_final.mat')), 'r62'); fprintf('r62.I fields: %s\n', strjoin(fieldnames(r62.I)', ', ')); try, disp(r62.I.S.tubes); catch, end
which bfeBuild; which mhbRelease; which tabPickupLoads;
