% mass breakdown of the sized baseline + profile of one strength pass
F = bfeBuild(Ms); rho = 7.85e-6;
A = pi/4*(F.D.^2-(F.D-2*F.t).^2); m = rho*A(:).*F.L(:);
isP = ismember(F.cls(:), {'plate','engine'});
fprintf('fields of F: %s\n', strjoin(fieldnames(F)', ' '));
[uc,~,ic] = unique(F.cls(:)); for k=1:numel(uc), j = ic==k; fprintf('cls %-16s n %3d  L %8.1f mm  mass %7.3f kg\n', uc{k}, nnz(j), sum(F.L(j)), sum(m(j))); end
[ut,~,it] = unique(F.tube(:)); for k=1:numel(ut), j = it==k & ~isP; fprintf('tube %-4s (non plate/engine) n %3d  L %8.1f mm  mass %7.3f kg\n', ut{k}, nnz(j), sum(F.L(j)), sum(m(j))); end
fprintf('total tubes %.4f kg\n', sum(m(~isP)));
gt = o.Q.gtable; [~,loc] = ismember(gt.member, F.lab(:));
cls = repmat({'-'}, height(gt), 1); cls(loc>0) = F.cls(loc(loc>0)); gt.cls = cls;
mm = nan(height(gt),1); mm(loc>0) = m(loc(loc>0)); gt.kg = mm;
disp(sortrows(gt, 'member'));
disp(o.Q.table(1:25,:));
disp(o.Q.cases); disp(o.Q.kind);
disp(struct2table(arrayfun(@(c) struct('name', c.name, 'kind', c.kind), LC5)));
disp(fieldnames(LC5)');
disp(opt); disp(aeroO);
profile clear; profile on;
Q1 = bfeStrength(Ms, I5.S, car5, struct('cases', LC5, 'chain', true, 'Sy', 305, 'aero', aeroO));
profile off; p = profile('info');
[~, ix] = sort([p.FunctionTable.TotalTime], 'descend');
for k = ix(1:25), fprintf('%8.2f s  self %8.2f  calls %6d  %s\n', p.FunctionTable(k).TotalTime, p.FunctionTable(k).TotalTime - sum([p.FunctionTable(k).Children.TotalTime]), p.FunctionTable(k).NumCalls, p.FunctionTable(k).FunctionName); end
