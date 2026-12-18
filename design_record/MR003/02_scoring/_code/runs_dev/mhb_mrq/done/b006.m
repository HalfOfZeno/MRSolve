% b006: lap belt node FL1 is a mid-span point of the lower SIS rail. Candidate supports (new members, no node moves), case H1 (13 kN per lap belt at FL1, T 4.5.3); H2 (19.5 kN) scales by 1.5
M0 = R63{2}.M; n = M0.allNodes; rw = Ms.members(end, :); rw.mirror = {'y'}; rw.cls = {'strength'}; rw.tube = {'B'}; rw.note = {'lap belt node support (candidate)'};
% (a) FL1-M8 crosses F8-M1 in the side plane: node XN at the crossing
p1 = n.F8; d1 = n.M1 - n.F8; p2 = n.FL1; d2 = n.M8 - n.FL1; A = [d1(:), -d2(:)]; st = A \ (p2 - p1)'; XN = p1 + st(1) * d1; fprintf('crossing of F8-M1 and FL1-M8: %s, miss distance %.2f mm\n', mat2str(round(XN, 2)), norm(p1 + st(1) * d1 - p2 - st(2) * d2));
Ma = bfeSplit(M0, 'F8', 'M1', 'XN', XN); r = rw; r.a = {'FL1'}; r.b = {'XN'}; Ma.members = [Ma.members; r]; r.a = {'XN'}; r.b = {'M8'}; Ma.members = [Ma.members; r];
Mb = M0; r = rw; r.a = {'FL1'}; r.b = {'F8'}; Mb.members = [Mb.members; r];
Mc = Ma; r = rw; r.a = {'FL1'}; r.b = {'F8'}; Mc.members = [Mc.members; r];
VX = {'r6.3 as drafted', M0; '(a) + FL1-M8 (31.75 x 1.245), node at the crossing with F8-M1', Ma; '(b) + FL1-F8 (31.75 x 1.245)', Mb; '(c) both', Mc};
hip = [721.1788 0 211.3666]; dLap = hip - [800 0 82.7]; dLap = dLap / norm(dLap); Em = 200e3; Gm = Em / 2.6;
for v = 1:size(VX, 1)
    M = VX{v, 2}; F = bfeBuild(M); nN = size(F.X, 1); nE = size(F.E, 1); K = zeros(6 * nN); kl = cell(nE, 1); Tr = kl;
    for e = 1:nE, [kg, kl{e}, Tr{e}] = bfeElement(F.X(F.E(e, 1), :), F.X(F.E(e, 2), :), F.A(e), F.I(e), F.J(e), Em, Gm); d = [6 * F.E(e, 1) - 5:6 * F.E(e, 1), 6 * F.E(e, 2) - 5:6 * F.E(e, 2)]; K(d, d) = K(d, d) + kg; end
    K = (K + K') / 2; fixN = {'BB', 'BB_', 'BT', 'BT_'}; fix = []; for k = 1:4, fix = [fix, 6 * F.id.(fixN{k}) - [5 4 3]]; end, free = setdiff(1:6 * nN, fix); %#ok<AGROW>
    f = zeros(6 * nN, 1); f(6 * F.id.FL1 - 5:6 * F.id.FL1 - 3) = 13000 * dLap; f(6 * F.id.FL1_ - 5:6 * F.id.FL1_ - 3) = 13000 * dLap; u = zeros(6 * nN, 1); u(free) = K(free, free) \ f(free);
    N = zeros(nE, 1); Mbd = N; Tq = N; for e = 1:nE, fl = kl{e} * (Tr{e} * u([6 * F.E(e, 1) - 5:6 * F.E(e, 1), 6 * F.E(e, 2) - 5:6 * F.E(e, 2)])); N(e) = fl(7); Mbd(e) = max(hypot(fl(5), fl(6)), hypot(fl(11), fl(12))); Tq(e) = abs(fl(10)); end
    c2 = F.D / 2; vm = sqrt((abs(N) ./ F.A + Mbd .* c2 ./ F.I).^2 + 3 * (Tq .* c2 ./ F.J).^2); isP = ismember(F.tube, {'LNK', 'LNKB', 'ENG'}); vm(isP) = 0; Pcr = pi^2 * Em * F.I ./ (0.8 * F.L).^2; bu = max(-N, 0) ./ Pcr; bu(isP) = 0;
    T = mhbTorsion(F); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Tn = mhbTorsion(bfeBuild(Mn)); dm = sum(7.85e-6 * F.A(~isP) .* F.L(~isP));
    if v == 1, dm0 = dm; end
    fprintf('\n%s: added tube %.3f kg | K %.1f, engine out %.1f | H1: FL1 moves %.2f mm, worst element buckling %.2f (%s), warnings %d\n', VX{v, 1}, dm - dm0, T.K, Tn.K, norm(u(6 * F.id.FL1 - 5:6 * F.id.FL1 - 3)), max(bu), F.lab{find(bu == max(bu), 1)}, numel(F.warn));
    [~, o] = sort(vm, 'descend'); for j = o(1:7)', fprintf('   %-10s %-3s vm %6.0f MPa  vm/305 %5.2f  (x1.5 for 19.5 kN: %5.2f)  N %7.0f N  M %7.1f N m\n', F.lab{j}, F.tube{j}, vm(j), vm(j) / 305, 1.5 * vm(j) / 305, N(j), Mbd(j) / 1e3); end
    q = find(ismember(F.lab, {'FL1-XN', 'XN-M8', 'FL1-F8', 'FL1-FL1_'})); for j = q', fprintf('   [%-9s %-3s vm %6.0f MPa  N %7.0f N  M %7.1f N m  N/(A 180) %.2f]\n', F.lab{j}, F.tube{j}, vm(j), N(j), Mbd(j) / 1e3, abs(N(j)) / F.A(j) / 180); end
end
