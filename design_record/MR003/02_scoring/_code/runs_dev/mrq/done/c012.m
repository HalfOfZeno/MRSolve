c = Q.CANDN(3); disp(fieldnames(c.r)'); disp(fieldnames(c.M0)'); disp(fieldnames(c.so)');
f = fieldnames(c.r); for j = 1:numel(f), v = c.r.(f{j}); if isnumeric(v) && isscalar(v), fprintf('  r.%s = %.5g\n', f{j}, v); else, fprintf('  r.%s <%s %s>\n', f{j}, class(v), mat2str(size(v))); end, end
% independent re-check of candidate (a) with the suite's own sizer and solver, from its starting model
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; F2 = fullfile(R0, 'runs', '_dev', 'frame2'); load(fullfile(F2, 'r6_inputs.mat')); G_ = load(fullfile(F2, 'ie_revG_plenum.mat'));
if isfield(c.r, 'Ms'), Mc = c.r.Ms; elseif isfield(c.r, 'M'), Mc = c.r.M; else, Mc = c.M0; end
[Mv, ov] = r6Size2(I5, car5, Mc, LC5, struct('chain', true, 'Sy', 305, 'aero', aeroO)); Rv = bfeR3Solve(Mv, I5.S, struct('clear', false));
Fa = bfeBuild(Mc); Fb2 = bfeBuild(Mv); fprintf('suite re-check of (a): fail %d, tube %.3f kg, hot ends %d, K %.1f, views %s, sizer changed %d tubes, worst %.3f\n', ov.fail, ov.tube_kg, sum(ov.Q.gtable.hotEnds), Rv.K, jsonencode(Rv.views), nnz(~strcmp(Fa.tube(:), Fb2.tube(:))), ov.worst);
ko = ko5; ko.ie(19).P = G_.PG; Rc = bfeR3Solve(Mv, I5.S, ko); cl = Rc.clear; tu = ~ismember(cl.cls, {'plate', 'engine'}); c2 = cl(tu, :);
fprintf('clearance: engine shortfalls %s | min IE %+.1f | min rear %+.1f\n', strjoin(arrayfun(@(i) sprintf('%s %+.1f', c2.member{i}, c2.engineMargin_mm(i)), find(c2.engineMargin_mm < 0)', 'UniformOutput', false), ', '), min(c2.ieMargin_mm), min(c2.rearMargin_mm));
save(fullfile(F2, 'r6p1_candidate_a.mat'), 'Mv', 'ov', 'Rv', 'Rc');
