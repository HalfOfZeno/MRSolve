format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0);
L = load(fullfile(R0,'runs','_dev','frame2','r6p2_final.mat')); r = L.r62; c = r.I.ie;
q1 = load(fullfile(R0,'runs','_dev','frame2','r6_inputs.mat')); q2 = load(fullfile(R0,'runs','_dev','cadpack','ie_aero','ie_revG.mat')); G = load(fullfile(R0,'runs','_dev','frame2','ie_revG_plenum.mat'));
sets = {q2.ie, q1.ko5.ie}; nm = {'revG', 'r6_inputs'};
for s = 1:2
    b = sets{s};
    for k = 1:max(numel(c), numel(b))
        if k > numel(c) || k > numel(b), fprintf('%s item %d only in one set\n', nm{s}, k); continue, end
        d = NaN; if isequal(size(c(k).P), size(b(k).P)), d = max(abs(double(c(k).P(:)) - double(b(k).P(:)))); end
        same = strcmp(c(k).name, b(k).name) && d < 1e-9 && isequal(c(k).r, b(k).r) && isequal(c(k).clr, b(k).clr) && strcmp(c(k).status, b(k).status);
        if ~same, fprintf('%s vs r62.I.ie item %2d: "%s" %s r %s clr %s %s | "%s" %s r %s clr %s %s | dmax %.3f\n', nm{s}, k, c(k).name, mat2str(size(c(k).P)), mat2str(c(k).r), mat2str(c(k).clr), c(k).status, b(k).name, mat2str(size(b(k).P)), mat2str(b(k).r), mat2str(b(k).clr), b(k).status, d); end
    end
end
kp = find(contains({c.name}, 'plenum', 'IgnoreCase', true), 1); P = c(kp).P; fprintf('r62 plenum %s: min %s max %s | PG %s: min %s max %s\n', mat2str(size(P)), mat2str(round(min(P), 1)), mat2str(round(max(P), 1)), mat2str(size(G.PG)), mat2str(round(min(G.PG), 1)), mat2str(round(max(G.PG), 1)));
Pr = q2.ie(kp).P; fprintf('revG.mat plenum: min %s max %s\n', mat2str(round(min(Pr), 1)), mat2str(round(max(Pr), 1)));
a = r.I.S; b = q1.I5.S; fa = fieldnames(a); for k = 1:numel(fa), if ~isfield(b, fa{k}) || ~isequal(a.(fa{k}), b.(fa{k})), fprintf('S.%s differs\n', fa{k}); end, end
try, fprintf('mh.topSurf r62 %s | r6_inputs %s ; post x zTop r62 %g %g | r6_inputs %g %g\n', mat2str(a.mh.topSurf, 6), mat2str(b.mh.topSurf, 6), a.post.x, a.post.zTop, b.post.x, b.post.zTop); catch e, disp(e.message); end
if isfield(r.I, 'src'), disp(r.I.src); end
d = dir(fullfile(R0,'runs','_dev','frame2','r6p2_final.mat')); disp(d.date);
