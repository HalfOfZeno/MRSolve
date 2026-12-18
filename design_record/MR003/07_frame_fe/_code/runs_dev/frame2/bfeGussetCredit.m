function Q = bfeGussetCredit(Q, opts)
%BFEGUSSETCREDIT Gusset credit on a frame2/bfeStrength result (17 Nov 2026, MR003 strength pass; SHADOW).
% The freeze plan puts a gusset at every hot member end (skeleton CSV GUSSET rows; weld spec section 5: 1.6 mm sheet, leg
% <= 80 mm, EN 1993-1-9 Table 8.4 detail 1). A gusseted end is checked at the gusset TIP instead of the node: the bending
% moment there is the linear run between the two end moments (frameFE end forces), the axial and torsion stresses are
% unchanged. Members shorter than two legs are checked at mid-length. Two gussets per hot end (two bending planes) are
% counted for mass: 0.5 * leg^2 * t * rho each.
%   Q.utilEnd(e, end, case)  stress utilisation at each end;  Q.utilTip(e, case)  with gussets at both ends
%   Q.gtable: member, tube, L, util (no gussets), utilG (gusseted), hotEnds, status (ok | gusset | FAIL)
if nargin < 2, opts = struct(); end
g = gf(opts, 'leg', 80); tg = gf(opts, 't', 1.6); rho = 7.85e-6; R = Q.R; nE = size(R.elForce, 1); nC = size(R.elForce, 3);
al = Q.allow; isD = strcmp(Q.kind, 'design'); allow = al.Sy ./ (al.SFr + (al.SFd - al.SFr) * isD);
D = R.D; Ar = R.A; I = pi / 64 * (D.^4 - (D - 2 * R.t).^4); Lel = R.L;
utilEnd = zeros(nE, 2, nC); utilTip = zeros(nE, nC);
for c = 1:nC
    f = R.elForce(:, :, c); m1 = [-f(:, 5), -f(:, 6)]; m2 = [f(:, 11), f(:, 12)];
    sa = abs(f(:, 7)) ./ Ar; tq = abs(f(:, 10)) .* (D / 2) ./ (2 * I);
    vm = @(M) sqrt((sa + M .* (D / 2) ./ I).^2 + 3 * tq.^2) / allow(c);
    utilEnd(:, 1, c) = vm(vecnorm(m1, 2, 2)); utilEnd(:, 2, c) = vm(vecnorm(m2, 2, 2));
    x = min(g, Lel / 2) ./ Lel; ma = m1 + (m2 - m1) .* x; mb = m1 + (m2 - m1) .* (1 - x);
    utilTip(:, c) = vm(max(vecnorm(ma, 2, 2), vecnorm(mb, 2, 2)));
end
eng = strcmp(Q.role, 'engine'); utilEnd(eng, :, :) = 0; utilTip(eng, :) = 0;
u0 = max(max(utilEnd, [], 3), [], 2); uG = max(utilTip, [], 2); hot = sum(max(utilEnd, [], 3) > 1, 2);
st = repmat({'ok'}, nE, 1); st(u0 > 1 & uG <= 1) = {'gusset'}; st(uG > 1) = {'FAIL'};
tb = Q.table.tube; [~, ia] = ismember(Q.lab, Q.table.member); tube = tb(ia);
Q.utilEnd = utilEnd; Q.utilTip = utilTip;
Q.gtable = table(Q.lab, tube, round(Lel), u0, uG, hot, st, 'VariableNames', {'member', 'tube', 'L', 'util', 'utilG', 'hotEnds', 'status'});
Q.nGusset = 2 * sum(hot(~eng)); Q.gussetMass = Q.nGusset * 0.5 * g^2 * tg * rho;
Q.nFail = nnz(uG > 1); Q.nGussetMembers = nnz(u0 > 1 & uG <= 1);
end
function v = gf(s, f, d), if isfield(s, f), v = s.(f); else, v = d; end, end
