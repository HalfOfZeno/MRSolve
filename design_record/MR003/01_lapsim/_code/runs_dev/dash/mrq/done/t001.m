format compact
D2 = fullfile(R0,'runs','_dev','dash2'); addpath(fullfile(D2,'code')); rehash;
which bfeBuild -all
rc0 = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', R0, 'warn', @(m) disp(m), 'log', @(m) disp(m));
spec0 = struct('kind', 'struct', 'id', 'MR003A', 'hash', 'x');
def = stageFrameStructure(); [in1, key1] = def.inputs(spec0, struct(), struct(), rc0);
tic; oF = stageFrameStructure(spec0, in1, rc0); toc
g = def.gate(oF); disp(g); disp(g.message); disp(def.summary(oF));
disp(struct2table(oF.crossCheck));
disp(struct2table(oF.mass.bySize)); disp(struct2table(oF.mass.byClass)); fprintf('sum el mass %.4f\n', sum(oF.el.mass_kg));
e = oF.el; ok = strcmp(e.status, 'ok'); [m1, i1] = max(e.utilG); [m2, i2] = max(e.util(ok)); io = find(ok);
fprintf('max utilG %.4f (%s, status %s); o.worst %.4f; max util among status ok %.4f (%s); n ok %d, n gusset %d, other %d\n', m1, e.label{i1}, e.status{i1}, oF.record.worstUtilG, m2, e.label{io(i2)}, nnz(ok), nnz(strcmp(e.status, 'gusset')), nnz(~ok & ~strcmp(e.status, 'gusset')));
T = table(e.label, e.tube, e.util, e.utilG, e.hotEnds, e.status, max(oF.caseUtil, [], 2), max(oF.caseTip, [], 2), e.utilEnd); T = sortrows(T, 3, 'descend'); disp(T(1:14, :));
fprintf('utilG == max caseTip for all: %d ; util == max caseUtil: %d\n', max(abs(e.utilG - max(oF.caseTip, [], 2))) < 1e-9, max(abs(e.util - max(oF.caseUtil, [], 2))) < 1e-9);
disp(struct2table(oF.skeleton.counts)); disp(numel(oF.docs)); for k = 1:numel(oF.docs), fprintf('%s | %s | %s | %d x %d\n', oF.docs(k).doc, oF.docs(k).section, oF.docs(k).sub, size(oF.docs(k).rows)); end
disp(oF.console'); disp(size(oF.tabs)); disp(size(oF.pickupLoads)); disp(size(oF.mounts)); disp(oF.tabs.Properties.VariableNames(1:8));
w = whos('oF'); fprintf('out bytes %d\n', w.bytes);
disp(isequal(unique(oF.pickupLoads.case, 'stable')', {oF.cases.name}));
% IE capsules: r6_inputs ko5.ie against rev G
q1 = load(fullfile(R0,'runs','_dev','frame2','r6_inputs.mat'), 'ko5'); q2 = load(fullfile(R0,'runs','_dev','cadpack','ie_aero','ie_revG.mat'));
a = q1.ko5.ie; b = q2.ie; same = numel(a) == numel(b); dmax = 0; for k = 1:min(numel(a), numel(b)), if ~strcmp(a(k).name, b(k).name) || ~isequal(size(a(k).P), size(b(k).P)), same = false; fprintf('differs: %s | %s\n', a(k).name, b(k).name); else, dmax = max(dmax, max(abs(a(k).P(:) - b(k).P(:)))); end, end
fprintf('ko5.ie vs ie_revG: same names/sizes %d, max |dP| %.4g\n', same, dmax);
a = r62.I.ie; same = numel(a) == numel(b); dmax = 0; for k = 1:min(numel(a), numel(b)), if ~strcmp(a(k).name, b(k).name) || ~isequal(size(a(k).P), size(b(k).P)), same = false; fprintf('r62.I differs: %s | %s\n', a(k).name, b(k).name); else, dmax = max(dmax, max(abs(a(k).P(:) - b(k).P(:)))); end, end
fprintf('r62.I.ie vs ie_revG: same names/sizes %d, max |dP| %.4g\n', same, dmax);
