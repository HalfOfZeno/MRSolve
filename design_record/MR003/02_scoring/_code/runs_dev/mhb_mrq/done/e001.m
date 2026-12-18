% e001: r6.3b set-up check for the four tasks: engine / mount elements, boss nodes, Q fields, timing
S1 = struct(); S1.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; S1.MH = fullfile(S1.R0, 'runs', '_dev', 'mhb'); S1.F2 = fullfile(S1.R0, 'runs', '_dev', 'frame2'); addpath(S1.MH, '-begin'); rehash;
S1.L = load(fullfile(S1.MH, 'mhb_r6p3b_light1.mat'), 'Mb', 'E0', 'ref'); Mb = S1.L.Mb; E0 = S1.L.E0;
fprintf('Q fields: %s\n', strjoin(fieldnames(E0.Q)', ' '));
if isfield(E0.Q, 'R'), fprintf('Q.R fields: %s | size elForce %s\n', strjoin(fieldnames(E0.Q.R)', ' '), mat2str(size(E0.Q.R(1).elForce))); end
fprintf('cases: %d; kind: %s\n', numel(E0.Q.cases), strjoin(unique(E0.Q.kind)', ' '));
mm = Mb.members; q = ismember(mm.cls, {'engine', 'plate', 'mount'}) | ismember(mm.tube, {'LNK', 'LNKB', 'ENG'});
for r = find(q)', fprintf('%s-%s %s %s %s | %s\n', mm.a{r}, mm.b{r}, mm.mirror{r}, mm.cls{r}, mm.tube{r}, mm.note{r}); end
fprintf('member vars: %s\nMb fields: %s\n', strjoin(mm.Properties.VariableNames, ' '), strjoin(fieldnames(Mb)', ' '));
F = bfeBuild(Mb); fprintf('F fields: %s\n', strjoin(fieldnames(F)', ' '));
en = {'EA', 'EB', 'EC', 'ED', 'ELa', 'ELb', 'ME', 'ME_', 'M8', 'M8_'}; for k = 1:numel(en), i = find(strcmp(F.names, en{k})); if ~isempty(i), fprintf('%s %s; ', en{k}, mat2str(F.X(i, :), 6)); end, end, fprintf('\n');
if isfield(Mb, 'release'), disp(Mb.release); end
fprintf('IN fields: %s | S fields: %s\n', strjoin(fieldnames(S1.L.Mb)', ' '), '');
L62 = load(fullfile(S1.F2, 'r6p2_final.mat')); r62 = L62.r62; fprintf('r62 fields: %s\nI fields: %s\nS fields: %s\n', strjoin(fieldnames(r62)', ' '), strjoin(fieldnames(r62.I)', ' '), strjoin(fieldnames(r62.I.S)', ' '));
if isfield(r62.I.S, 'engine'), disp(r62.I.S.engine); end
which bfeStrength; which r6Size2; which mhbStrength;
