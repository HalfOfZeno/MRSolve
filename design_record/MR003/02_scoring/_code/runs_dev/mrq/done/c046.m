% r6.2 final: variant 3 of c045 with the carrier posts floored at tube B (plate tabs weld onto them); + inputs for the export
W = load(fullfile(F2, 'r6p2_work.mat')); carN = W.carN; IN = W.IN; M3 = V{3, 2};
try
    E = load(fullfile(R0, 'runs', '_dev', 'cadpack', 'engine_diff', 'ed_design.mat')); ED = E.ED; fb = ED.fb; Vr = max([fb.Vr]); Vd = max(arrayfun(@(s) gv(s, 'Vd'), fb));
    for tb = {'N', [19.05 0.889]; 'C', [25.4 1.245]; 'B', [31.75 1.245]}', D = tb{2}(1); t = tb{2}(2); Iz = pi / 64 * (D^4 - (D - 2 * t)^4); Z = Iz / (D / 2);
        fprintf('post tube %s: plate-tab force %.0f N recurring at 22 mm -> %.0f MPa (allow %.0f); rare %.0f N -> %.0f MPa (allow %.0f)\n', tb{1}, Vr, Vr * 22 / Z, 305 / 1.5, Vd, Vd * 22 / Z, 305 / 1.15); end
catch e, fprintf('ED check: %s\n', e.message); end
q = isPair(M3, 'DLa', 'DHa') | isPair(M3, 'DLb', 'DHb'); M4 = M3; M4.members.tube(q) = {'B'};
[Ms, o] = r6Size2(IN, carN, M4, LC5, so); R = bfeR3Solve(Ms, IN.S, struct('clear', false)); Mn = Ms; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Rn = bfeR3Solve(Mn, IN.S, struct('clear', false));
gt = o.Q.gtable; isL = ismember(gt.member, lnk); gq = gt.hotEnds > 0 & ~isL & strcmp(gt.status, 'gusset'); hot = sum(gt.hotEnds(gq));
% export model: stubs are real B tubes, boss struts real C tubes (engine_diff_mounts.md), plates and the engine tie out
Me = Ms; Me.members.tube(isPair(Me, 'M8', 'EB') | isPair(Me, 'M8_', 'EA')) = {'B'}; qs = isPair(Me, 'ME', 'EB') | isPair(Me, 'ME_', 'EA'); Me.members.tube(qs) = {'C'}; Me.members.cls(qs) = {'mount'};
Me.members = Me.members(~ismember(Me.members.cls, {'plate', 'engine'}), :); Fe = bfeBuild(Me); mk = 7.85e-6 * Fe.A(:) .* Fe.L(:); tubeKg = sum(mk);
fprintf('\nr6.2 FINAL: fail %d, sizer tube %.3f kg, export tubes (with boss struts) %.3f kg, %.2f m, gusset ends %d (%.2f kg), total %.3f kg, K %.1f (engine out %.1f), worst %.3f, passes %d\n', o.fail, o.tube_kg, tubeKg, sum(Fe.L) / 1000, hot, 0.08 * hot, tubeKg + 0.08 * hot, R.K, Rn.K, o.worst, o.passes);
tb = unique(Fe.tube); for k = 1:numel(tb), qq = strcmp(Fe.tube(:), tb{k}); fprintf('  %s: %2d elements %6.2f m %6.3f kg\n', tb{k}, nnz(qq), sum(Fe.L(qq)) / 1000, sum(mk(qq))); end
Fa = bfeBuild(r61.Ms); Fb = bfeBuild(Ms); [tf, loc] = ismember(Fb.lab(:), Fa.lab(:)); fprintf('  tube changes against r6.1: '); for j = find(tf)', if ~strcmp(Fb.tube{j}, Fa.tube{loc(j)}), fprintf('%s %s->%s (%s)  ', Fb.lab{j}, Fa.tube{loc(j)}, Fb.tube{j}, Fb.cls{j}); end, end, fprintf('\n');
g1 = gt(gq, :); fprintf('  gusset pairs: '); for r = 1:height(g1), fprintf('%s(%d) ', g1.member{r}, g1.hotEnds(r)); end, fprintf('\n');
cb = msClear(r61.Ms, r61.I, ko5, []); c4 = msClear(Ms, IN, ko5, cb); fprintf('  clearance: min engine %.1f, IE %.1f, rear %.1f; not worse than r6.1: %d %s\n', c4.minEng, c4.minIe, c4.minRear, c4.ok, c4.bad);
try, pt = R.pickupTest; disp(pt); catch, try, disp(fieldnames(R)'); catch, end, end
r62 = struct('name', 'r6.2', 'Ms', Ms, 'Me', Me, 'o', o, 'R', R, 'Rn', Rn, 'I', IN, 'car', carN, 'hot', hot, 'tubeKg', tubeKg, 'gq', gq); save(fullfile(F2, 'r6p2_final.mat'), 'r62');
% ---- inputs for the tab export
G = load(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'tab_geom.mat')); disp(G.AX); TLs = load(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'tab_loads.mat')); TL = TLs.TL; disp(class(TL)); try, disp(TL(1:min(4, end), :)); catch, disp(TL); end
ts = readlines(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'bfeExportSkeletonTabs.m')); for j = 1:numel(ts), if contains(ts(j), {'lugs', 'tabAxis', 'LOAD_N', 'tabNode'}) && j > 20, s2 = ts(j); if strlength(s2) > 250, s2 = extractBefore(s2, 250) + ' ...'; end, fprintf('X%3d: %s\n', j, s2); end, end
addpath(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs')); ts = readlines(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'tabPickupLoads.m')); for j = 1:13, fprintf('P%2d: %s\n', j, ts(j)); end
ts = readlines(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'tabCheck.m')); for j = 1:16, s2 = ts(j); if strlength(s2) > 250, s2 = extractBefore(s2, 250) + ' ...'; end, fprintf('C%2d: %s\n', j, s2); end
function v = gv(s, f), if isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = NaN; end, end
