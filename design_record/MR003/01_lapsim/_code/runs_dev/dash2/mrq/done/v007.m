format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0,'runs','_dev','dash2'); C2 = fullfile(D2,'code');
L = load(fullfile(R0,'runs','_dev','frame2','r6p2_final.mat')); r = L.r62;
q1 = load(fullfile(R0,'runs','_dev','frame2','r6_inputs.mat')); q2 = load(fullfile(R0,'runs','_dev','cadpack','ie_aero','ie_revG.mat'));
disp(fieldnames(q1)'); disp(fieldnames(q1.ko5)'); disp(fieldnames(q1.I5)');
c = r.I.ie; fprintf('r62.I.ie: %d items, fields %s\n', numel(c), strjoin(fieldnames(c), ' '));
cmp = @(a, b) numel(a) == numel(b) && all(arrayfun(@(k) strcmp(a(k).name, b(k).name) && isequal(size(a(k).P), size(b(k).P)) && max(abs(double(a(k).P(:)) - double(b(k).P(:)))) < 1e-9 && isequal(a(k).r, b(k).r) && isequal(a(k).clr, b(k).clr), 1:min(numel(a), numel(b))));
fprintf('r62.I.ie == ie_revG.ie: %d | r62.I.ie == r6_inputs ko5.ie: %d\n', cmp(c, q2.ie), cmp(c, q1.ko5.ie));
fprintf('fields equal revG: %d | cloud equal r6_inputs: %d | S equal r6_inputs I5.S: %d\n', isequal(fieldnames(c), fieldnames(q2.ie)), isequal(r.I.cloud, q1.ko5.cloud), isequal(r.I.S, q1.I5.S));
G = load(fullfile(R0,'runs','_dev','frame2','ie_revG_plenum.mat'), 'PG'); kp = find(contains({c.name}, 'plenum', 'IgnoreCase', true), 1); fprintf('plenum P of r62.I.ie equals PG: %d\n', isequal(size(c(kp).P), size(G.PG)) && max(abs(c(kp).P(:) - G.PG(:))) < 1e-9);
s = fileread(fullfile(R0,'solveline','stages','stageIntakeExhaust.m')); t = regexp(s, '(ko5|I5)\.\w+(\.\w+)?', 'match'); disp(unique(t));
for p = {fullfile(R0, 'Claude outputs'), 'C:\Users\yoges\Documents\MidnightRacing'}
    d = dir(fullfile(p{1}, '**', '*ndex*.md')); for k = 1:min(numel(d), 15), fprintf('%s | %s\n', fullfile(d(k).folder, d(k).name), d(k).date); end
    d = dir(fullfile(p{1}, '**', '*r6p2_skeleton*')); for k = 1:min(numel(d), 15), fprintf('%s | %s\n', fullfile(d(k).folder, d(k).name), d(k).date); end
end
d = dir(fullfile(R0, 'runs', '_dev', 'cadpack', '**', '*')); d = d(~[d.isdir]); fprintf('cadpack: %d files\n', numel(d)); for k = 1:numel(d), fprintf('  %s\n', strrep(fullfile(d(k).folder, d(k).name), fullfile(R0, 'runs', '_dev', 'cadpack'), '')); end
s = fileread(fullfile(C2, 'stageCornersPack.m')); t = regexp(s, 'opt\(sopts,[^\n]*', 'match'); fprintf('%s\n', t{:});
s = fileread(fullfile(C2, 'stageCadPackage.m')); t = regexp(s, 'function \[in, key\] = inputs.*?\nend', 'match', 'once'); disp(t);
