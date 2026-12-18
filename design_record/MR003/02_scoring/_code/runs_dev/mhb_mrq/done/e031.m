% e031: runs\_dev\frame2\r6p3b_final.mat (struct r63b, same fields as r62) for the dashboard; field-by-field from the issued r6.3b FE (pinned front bosses)
S31 = struct(); S31.F2 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2'; S31.MH = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb'; addpath(S31.MH, '-begin'); rehash path;
r62 = getfield(load(fullfile(S31.F2, 'r6p2_final.mat')), 'r62'); F6 = getfield(load(fullfile(S31.MH, 'final', 'r6p3b_final.mat')), 'F6');
f = fieldnames(r62); for k = 1:numel(f), v = r62.(f{k}); s = class(v); if isstruct(v), s = [s ' {' strjoin(fieldnames(v)', ' ') '}']; elseif isnumeric(v), s = [s ' ' mat2str(size(v)) ' ' mat2str(v(1:min(end, 3)), 5)]; end, fprintf('r62.%s: %s\n', f{k}, extractBefore(string(s) + " ", min(strlength(string(s)) + 1, 400))); end
fprintf('Ms members %d, Me members %d; Me classes %s\n', height(r62.Ms.members), height(r62.Me.members), strjoin(unique(r62.Me.members.cls)', ' '));
r63b = r62; M = F6.M; r63b.name = 'r6.3b (issued 20 Nov 2026)'; r63b.Ms = M;
dm = setdiff(r62.Ms.members.cls, r62.Me.members.cls); Me = M; Me.members = Me.members(~ismember(Me.members.cls, dm), :); r63b.Me = Me; fprintf('Me = Ms without classes: %s (%d members)\n', strjoin(dm', ' '), height(Me.members));
F = bfeBuild(M); rel = F6.P.Q; rv = struct('lab', {}, 'end', {}, 'type', {}, 'axis', {});
for lb = {'M8_-EA', 'ME_-EA', 'M8-EB', 'ME-EB'}, e = find(strcmp(F.lab, lb{1})); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :); rv(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'ball', 'axis', []); rv(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'hinge', 'axis', ax / norm(ax)); end %#ok<SAGROW>
e = find(strcmp(F.lab, 'RS-RS_')); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :); rv = [rv struct('lab', {'RS-RS_', 'RS-RS_', 'RS-RS_'}, 'end', {1, 2, 1}, 'type', {'ball', 'ball', 'hinge'}, 'axis', {[], [], ax / norm(ax)})];
T1 = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, rv)})); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); T2 = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, rv(end - 2:end))}));
fprintf('torsion: K %.1f / %.1f; T1 fields %s; r62.R fields %s\n', T1.K, T2.K, strjoin(fieldnames(T1)', ' '), strjoin(fieldnames(r62.R)', ' '));
r63b.R = T1; r63b.Rn = T2; r63b.hot = F6.P.hot; r63b.tubeKg = F6.P.tube;
if isstruct(r62.o) && isfield(r62.o, 'Q'), r63b.o.Q = F6.P.Q; else, r63b.o = struct('Q', F6.P.Q); end
if isfield(r63b.o, 'tube_kg'), r63b.o.tube_kg = F6.P.tube; end; if isfield(r63b.o, 'gusset_kg'), r63b.o.gusset_kg = F6.P.gus; end; if isfield(r63b.o, 'K'), r63b.o.K = T1.K; end
if isstruct(r62.gq) || istable(r62.gq), try, r63b.gq = F6.P.Q.gtable; catch, end, end
r63b.frontBosses = 'pinned (rigid-joint variant: K 970.2, 31.512 kg; see runs/_dev/mhb/final/r6p3b_final.mat F6.Rg)'; r63b.rel = rv; r63b.source = 'runs/_dev/mhb/mhbFinal63b.m (job e021) + e031';
save(fullfile(S31.F2, 'r6p3b_final.mat'), 'r63b'); fprintf('saved r6p3b_final.mat: tubeKg %.3f, hot %d, frame mass (tubeKg + 0.08 hot) %.3f kg vs r6.2 %.3f kg (%+.3f); K %.1f vs r6.2 %.1f\n', r63b.tubeKg, r63b.hot, r63b.tubeKg + 0.08 * r63b.hot, r62.tubeKg + 0.08 * r62.hot, r63b.tubeKg + 0.08 * r63b.hot - (r62.tubeKg + 0.08 * r62.hot), T1.K, r62.R.K);
