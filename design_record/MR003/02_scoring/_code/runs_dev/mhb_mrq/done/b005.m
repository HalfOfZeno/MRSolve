% b005: extra cases on r6.3 (model B): driver restraint loads (FS T 4.5.3 / T 4.5.4) and the head restraint load (FS T 5.7.3)
% linear beam FE (bfeBuild + bfeElement), frame held at the four front bulkhead corners (translations) - ASSUMPTION: frontal-impact load path
Mh = R63{2}.M; isB = @(M, a, b) strcmp(M.members.a, a) & strcmp(M.members.b, b);
addN = {'AS', [800 50 82.7], false, 'FL1', 'FL1_'; 'SH', [1218.0856 102.5 664.5852], false, 'M3', 'M3_'; 'HRC', [1218.0856 0 916], true, 'HR', 'HR_'};
for k = 1:3
    r = find(isB(Mh, addN{k, 4}, addN{k, 5})); r1 = Mh.members(r, :); r1.b = addN(k, 1); r1.mirror = {'y'}; rows = r1;
    if ~addN{k, 3}, r2 = Mh.members(r, :); r2.a = addN(k, 1); r2.b = {[addN{k, 1} '_']}; rows = [r1; r2]; end
    Mh.members = [Mh.members(1:r - 1, :); rows; Mh.members(r + 1:end, :)];
    nd = Mh.nodes(1, :); nd.name = addN(k, 1); nd.x = addN{k, 2}(1); nd.y = addN{k, 2}(2); nd.z = addN{k, 2}(3); nd.centre = addN{k, 3}; if ~isempty(Mh.nodes.Properties.RowNames), nd.Properties.RowNames = addN(k, 1); end
    Mh.nodes = [Mh.nodes; nd]; Mh.allNodes.(addN{k, 1}) = addN{k, 2};
end
F = bfeBuild(Mh); nN = size(F.X, 1); nE = size(F.E, 1); Em = 200e3; Gm = Em / 2.6; K = zeros(6 * nN); kl = cell(nE, 1); Tr = kl; fprintf('extra-case model: %d nodes, %d elements, warnings %d\n', nN, nE, numel(F.warn));
for e = 1:nE, [kg, kl{e}, Tr{e}] = bfeElement(F.X(F.E(e, 1), :), F.X(F.E(e, 2), :), F.A(e), F.I(e), F.J(e), Em, Gm); d = [6 * F.E(e, 1) - 5:6 * F.E(e, 1), 6 * F.E(e, 2) - 5:6 * F.E(e, 2)]; K(d, d) = K(d, d) + kg; end
K = (K + K') / 2; fixN = {'BB', 'BB_', 'BT', 'BT_'}; fix = []; for k = 1:4, fix = [fix, 6 * F.id.(fixN{k}) - [5 4 3]]; end, free = setdiff(1:6 * nN, fix); %#ok<AGROW>
hip = [721.1788 0 211.3666]; shd = [958.7788 0 639.8666]; dLap = hip - [800 0 82.7]; dLap = dLap / norm(dLap); dSh = shd - [1218.0856 0 664.5852]; dSh = dSh / norm(dSh);
fprintf('lap belt direction %s (%.1f deg above horizontal, forward); shoulder belt direction %s (%.1f deg below horizontal seen from the bar)\n', mat2str(round(dLap, 4)), atand(dLap(3) / -dLap(1)), mat2str(round(dSh, 4)), atand(-dSh(3) / -dSh(1)));
XC = struct('name', {}, 'loads', {});
XC(end + 1) = struct('name', 'H1 lap belts 13 kN each at FL1 / FL1_ (T 4.5.3)', 'loads', {{'FL1', [13000 * dLap 0 0 0]; 'FL1_', [13000 * dLap 0 0 0]}});
XC(end + 1) = struct('name', 'H2 lap + anti-submarine at one point 19.5 kN each at FL1 / FL1_ (T 4.5.4)', 'loads', {{'FL1', [19500 * dLap 0 0 0]; 'FL1_', [19500 * dLap 0 0 0]}});
XC(end + 1) = struct('name', 'H3 anti-submarine 6.5 kN each at y +-50 on FL1-FL1_, vertical (T 4.5.3, T 5.6.1 first set-up)', 'loads', {{'AS', [0 0 6500 0 0 0]; 'AS_', [0 0 6500 0 0 0]}});
XC(end + 1) = struct('name', 'H4 shoulder belts 13 kN each at y +-102.5 on M3-M3_ (T 4.5.3)', 'loads', {{'SH', [13000 * dSh 0 0 0]; 'SH_', [13000 * dSh 0 0 0]}});
XC(end + 1) = struct('name', 'H5 head restraint 890 N rearward at the tube centre (T 5.7.3)', 'loads', {{'HRC', [890 0 0 0 0 0]}});
XC(end + 1) = struct('name', 'H6 head restraint 890 N rearward 75 mm above the tube centre (pad edge; T 5.7.3)', 'loads', {{'HRC', [890 0 0 0 890 * 75 0]}});
XC(end + 1) = struct('name', 'H7 head restraint 890 N rearward at y +75, z +75 (pad corner; T 5.7.3)', 'loads', {{'HRC', [890 0 0 0 890 * 75 -890 * 75]}});
isP = ismember(F.tube, {'LNK', 'LNKB', 'ENG'}); c2 = F.D / 2; resX = cell(numel(XC), 1);
for c = 1:numel(XC)
    f = zeros(6 * nN, 1); L = XC(c).loads; for k = 1:size(L, 1), dd = 6 * F.id.(L{k, 1}) - 5:6 * F.id.(L{k, 1}); f(dd) = f(dd) + L{k, 2}(:); end
    u = zeros(6 * nN, 1); u(free) = K(free, free) \ f(free); Rr = K * u - f; N = zeros(nE, 1); Mb = N; Tq = N;
    for e = 1:nE, fl = kl{e} * (Tr{e} * u([6 * F.E(e, 1) - 5:6 * F.E(e, 1), 6 * F.E(e, 2) - 5:6 * F.E(e, 2)])); N(e) = fl(7); Mb(e) = max(hypot(fl(5), fl(6)), hypot(fl(11), fl(12))); Tq(e) = abs(fl(10)); end
    sa = abs(N) ./ F.A; sb = Mb .* c2 ./ F.I; tq = Tq .* c2 ./ F.J; vm = sqrt((sa + sb).^2 + 3 * tq.^2); vm(isP) = 0; Pcr = pi^2 * Em * F.I ./ (0.8 * F.L).^2; bu = max(-N, 0) ./ Pcr; bu(isP) = 0;
    dl = 0; for k = 1:size(L, 1), dd = 6 * F.id.(L{k, 1}) - 5:6 * F.id.(L{k, 1}) - 3; dl = max(dl, norm(u(dd))); end
    fprintf('\n%s\n   displacement at the load point %.2f mm; reactions sum %s N; worst element buckling (element length, K 0.8, SF 1) %.3f (%s)\n', XC(c).name, dl, mat2str(round(sum(reshape(Rr(fix), 3, []), 2))'), max(bu), F.lab{find(bu == max(bu), 1)});
    [~, o] = sort(vm, 'descend'); fprintf('   %-12s %-4s %8s %8s %8s %9s %9s %8s\n', 'member', 'tube', 'vm_MPa', 'vm/305', 'vm/365', 'N_N', 'M_Nm', 'T_Nm');
    for j = o(1:8)', fprintf('   %-12s %-4s %8.0f %8.2f %8.2f %9.0f %9.1f %8.1f\n', F.lab{j}, F.tube{j}, vm(j), vm(j) / 305, vm(j) / 365, N(j), Mb(j) / 1e3, Tq(j) / 1e3); end
    resX{c} = struct('name', XC(c).name, 'vm', vm, 'N', N, 'M', Mb, 'T', Tq, 'u', u);
end
% plastic section capacities for the report (Zp = (D^3 - d^3) / 6)
tn = {'H', 'B', 'C'}; for k = 1:3, p = Mh.tubes.(tn{k}); Zp = (p(1)^3 - (p(1) - 2 * p(2))^3) / 6; I = pi / 64 * (p(1)^4 - (p(1) - 2 * p(2))^4); fprintf('%s %g x %g: A %.1f mm2, I %.0f mm4, Z %.0f mm3, Zp %.0f mm3, Mp(305) %.0f N m, Mp(365) %.0f N m\n', tn{k}, p, pi / 4 * (p(1)^2 - (p(1) - 2 * p(2))^2), I, I / (p(1) / 2), Zp, Zp * 305 / 1e3, Zp * 365 / 1e3); end
save(fullfile(MH, 'mhb_r6p3_extra_cases.mat'), 'resX', 'XC');
