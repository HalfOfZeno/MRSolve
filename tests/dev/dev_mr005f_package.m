% dev_mr005f_package (4 Nov 2026, MR005-F): R2 CAD package from a sized frame (dev_mr005f_frame output): FS points of the
% car with its frame (+ the gusset allowance of the FAT 71 basis), the tube schedule / order / SES table, the mounting points
% (suspension, actuation, engine, diff, aero), EVERY tab length against the 17.1-23 mm window (actuation, rack and aero
% included - cad/exportFrameVariables skips those), the FEA hotspots, the mount tubes, the CAD variables with SKU / BRACE
% rows, and a JSON summary. env MR005F_TAG (frame_<tag>.mat), MR005F_REL (output folder, default R2).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o5 = fullfile(root, 'reports', 'MR005'); out = fullfile(root, 'reports', 'MR005F');
tag = getenv('MR005F_TAG'); if isempty(tag), tag = 'final'; end
rel = getenv('MR005F_REL'); if isempty(rel), rel = 'R2'; end
od = fullfile(out, rel); if ~isfolder(od), mkdir(od); end
fprintf('MR005-F package %s from frame_%s, %s\n', rel, tag, datestr(now));
D = load(fullfile(out, sprintf('frame_%s.mat', tag))); R = D.R; Ly = load(mr005fLayout());
tabWin = [17.1 23];                                                        % MM-5 window narrowed by ISO 13920 class B +-2 mm
% ---- the car with its frame: tubes + 1.0 kg gusset allowance (FAT 71 basis: ~40 gusseted nodes x 25 g) ----
carF = D.carF; gus = 1.0; i0 = find(contains({carF.mass.components.name}, 'Chassis frame'), 1);
carF.mass.components(i0).mass_kg = carF.mass.components(i0).mass_kg + gus; carF = carRederiveTotals(carF);
if isfield(carF, 'derived'), carF = rmfield(carF, 'derived'); end
[pF, TF, AF, perF] = mr005fScore(carF);
P5 = massProperties(carF);
fprintf('MR005-F with its frame: %.1f kg (tubes %.2f + gussets %.1f), K %.0f N m/deg -> %.2f FS points %s, times %s, bars %s\n', ...
    P5.total_kg, R.mass_kg, gus, carF.chassis.torsionalStiffness_NmPerDeg, pF, mat2str(perF, 4), mat2str(TF, 5), mat2str(round(AF)));
% ---- tables ----
writetable(R.members, fullfile(od, 'MR005F_tube_schedule.csv')); writetable(R.skus, fullfile(od, 'MR005F_tube_order.csv'));
if ~isempty(R.braces), writetable(R.braces(:, {'pair', 'loadPoint', 'host', 'toMember', 'length_mm'}), fullfile(od, 'MR005F_mount_tubes.csv')); end
writetable(R.mountFlags, fullfile(od, 'MR005F_mount_flags.csv')); writetable(P5.table, fullfile(od, 'MR005F_mass_table.csv'));
ER = R.elementRatios; rm = max([ER.static, ER.buckling, ER.fatigue], [], 2); [~, o] = sort(rm, 'descend'); o = o(1:min(20, numel(o)));
Xn = R.FM.X; En = R.FM.E; elName = R.FM.members.name(R.FM.elMember);
kind = repmat({'static'}, numel(o), 1); kind(ER.buckling(o) >= max(ER.static(o), ER.fatigue(o))) = {'buckling'}; kind(ER.fatigue(o) >= max(ER.static(o), ER.buckling(o))) = {'fatigue'};
HS = table(elName(o), round(Xn(En(o, 1), :)), round(Xn(En(o, 2), :)), round(ER.static(o), 2), round(ER.buckling(o), 2), round(ER.fatigue(o), 2), kind, ...
    'VariableNames', {'member', 'nodeA_mm', 'nodeB_mm', 'staticRatio', 'bucklingRatio', 'fatigueRatio', 'governs'});
writetable(HS, fullfile(od, 'MR005F_FEA_hotspots.csv'));
Mm = R.members(~R.members.removed & ismember(R.members.ruleClass, {'A', 'B', 'C'}), :);
mins = containers.Map({'A', 'B', 'C'}, {[2.0 173 11320], [1.2 119 8509], [1.2 91 6695]}); ses = cell(height(Mm), 10);
for k = 1:height(Mm)
    m = mins(Mm.ruleClass{k}); Dd = Mm.od_mm(k); t = Mm.wall_mm(k); Aa = pi / 4 * (Dd^2 - (Dd - 2 * t)^2); I = pi / 64 * (Dd^4 - (Dd - 2 * t)^4);
    ses(k, :) = {Mm.member{k}, Mm.ruleClass{k}, Mm.sku{k}, Dd, t, Aa, I, m(2), m(3), t >= m(1) - 1e-9 && Aa >= m(2) && I >= m(3)};
end
SES = cell2table(ses, 'VariableNames', {'member', 'class', 'sku', 'od_mm', 'wall_mm', 'A_mm2', 'I_mm4', 'Amin_mm2', 'Imin_mm4', 'pass'});
writetable(SES, fullfile(od, 'MR005F_SES_tubes.csv')); fprintf('FS T 3.2.1: %d of %d rule-class members pass\n', nnz(SES.pass), height(SES));
% ---- every tab: hardpoint to its host tube SURFACE (host = the member through the load node, its real OD) ----
% 5 Nov 2026: the tab is welded to the NEAREST tube surface at the joint (hole centre to surface along the tab), and the
% rod-end head must clear every other tube surface there by the same 17.1 mm - tab = min over the built members through
% the load node of (centreline distance - OD / 2); host = that member. (Was: arm to the node minus the mountFlags host
% radius, which read FURAI 13.9 mm against a Front Hoop whose surface is 18.1 mm away.)
MF = R.mountFlags; tabs = nan(height(MF), 1); hostOD = nan(height(MF), 1); hostNm = MF.member;
FMr = R.FM; segD2 = @(p, a, b) norm(p - (a + max(0, min(1, ((p - a) * (b - a)') / max((b - a) * (b - a)', eps))) * (b - a)));
for k = 1:height(MF)
    lp = MF.loadPoint{k}; if ~isfield(FMr.loadNode, lp), continue, end
    n = FMr.loadNode.(lp); p = FMr.loadPoint.(lp); es = find(any(FMr.E == n, 2));
    best = inf;
    for e = es'
        nm = FMr.members.name{FMr.elMember(e)}; j = find(strcmp(R.members.member, nm), 1);
        if isempty(j) || R.members.removed(j) || strcmp(R.members.role{j}, 'engine') || ~(R.members.od_mm(j) > 0), continue, end
        c = segD2(p, FMr.X(FMr.E(e, 1), :), FMr.X(FMr.E(e, 2), :)) - R.members.od_mm(j) / 2;
        if c < best, best = c; hostOD(k) = R.members.od_mm(j); hostNm{k} = nm; end
    end
    if isfinite(best), tabs(k) = best; end
end
TB = table(MF.loadPoint, hostNm, hostOD, round(MF.tabArm_mm, 1), round(tabs, 1), tabs >= tabWin(1) - 0.05 & tabs <= tabWin(2) + 0.05, round(MF.toJunction_mm, 1), round(MF.Fmax_N), ...
    'VariableNames', {'loadPoint', 'hostMember', 'hostOD_mm', 'holeToCentreline_mm', 'tab_mm', 'inWindow_17p1_23', 'toJunction_mm', 'Fmax_N'});
writetable(TB, fullfile(od, 'MR005F_tab_lengths.csv'));
bad = TB(~TB.inWindow_17p1_23 & ~startsWith(TB.loadPoint, {'ENG_', 'DIFF'}), :);
fprintf('tabs: %d of %d in the 17.1-23 mm window (engine / diff use plates)\n', height(TB) - height(bad) - nnz(startsWith(TB.loadPoint, {'ENG_', 'DIFF'})), height(TB) - nnz(startsWith(TB.loadPoint, {'ENG_', 'DIFF'})));
if ~isempty(bad), disp(bad); end
% ---- mounting points (every load point, with its hardpoint) ----
lpn = fieldnames(R.FM.loadPoint); MP = cell(numel(lpn), 4);
for k = 1:numel(lpn), MP(k, :) = {lpn{k}, R.FM.loadPoint.(lpn{k})(1), R.FM.loadPoint.(lpn{k})(2), R.FM.loadPoint.(lpn{k})(3)}; end
MPt = cell2table(MP, 'VariableNames', {'point', 'X', 'Y', 'Z'}); writetable(MPt, fullfile(od, 'MR005F_mounting_points.csv'));
% ---- CAD variables: the export + SKU / BRACE rows ----
vfo = fullfile(od, 'MR005F_variables.txt'); copyfile(D.vf, vfo); appendCadVariables(vfo, R);
RRu = checkFrameRules(Ly.S, struct()); writetable(RRu.table, fullfile(od, 'MR005F_frame_rules.csv'));
fprintf('frame rules: %d of %d rows fail\n', RRu.nFailed, height(RRu.table));
% ---- corner metrics ----
km = cell(0, 3);
for ax = {'front', 'rear'}
    rp = rankedParams(carF, ax{1}); hp = carF.geometry.(['hp' upper(ax{1}(1)) ax{1}(2:end)]);
    c = hpToCorner(hp, rp, ax{1}); [d, g] = evaluateCornerR(c, rp); [da, ga] = evaluateActuationR(c, rp);
    fn = fieldnames(d); for q = 1:numel(fn), if isnumeric(d.(fn{q})) && isscalar(d.(fn{q})), km(end + 1, :) = {ax{1}, fn{q}, d.(fn{q})}; end, end %#ok<SAGROW>
    fa = fieldnames(da); for q = 1:numel(fa), if isnumeric(da.(fa{q})) && isscalar(da.(fa{q})), km(end + 1, :) = {ax{1}, ['actuation.' fa{q}], da.(fa{q})}; end, end %#ok<SAGROW>
    fprintf('%s corner gMax %.3g, actuation gMax %.3g\n', ax{1}, max(g), max(ga));
end
writetable(cell2table(km, 'VariableNames', {'corner', 'metric', 'value'}), fullfile(od, 'MR005F_corner_metrics.csv'));
% ---- summary ----
dv = carDerive(carF).derived;
J5 = struct('points', pF, 'perEvent', perF, 'times', TF, 'bars', AF, 'mass_kg', P5.total_kg, 'frontFrac', P5.frontFraction, 'cgH_mm', 1000 * P5.cgHeight_m, ...
    'wheelbase_mm', 1000 * carF.geometry.wheelbase_m, 'K_NmPerDeg', carF.chassis.torsionalStiffness_NmPerDeg, 'KphiF', dv.KphiFront_NmPerDeg, 'KphiR', dv.KphiRear_NmPerDeg, ...
    'tube_kg', R.mass_kg, 'gusset_kg', gus, 'nSku', height(R.skus), 'skus', {R.skus.sku'}, 'family', R.family, 'stuck', {R.stuck'}, 'nMountTubes', height(R.braces), ...
    'LLTD', dv.LLTD_front, 'rideFreq', [dv.rideFreqFront_Hz dv.rideFreqRear_Hz], 'rcHeight_mm', 1000 * [dv.rcHeightFront_m dv.rcHeightRear_m], ...
    'rulesFailed', RRu.nFailed, 'tabsOutOfWindow', height(bad), 'front', D.fF, 'rear', D.fR, 'basis', D.FS.detail);
fid = fopen(fullfile(od, 'MR005F_summary.json'), 'w'); fprintf(fid, '%s', jsonencode(J5, 'PrettyPrint', true)); fclose(fid);
save(fullfile(od, 'package.mat'), 'pF', 'TF', 'AF', 'perF', 'carF', 'R', 'TB', 'HS', 'SES', 'J5');
fprintf('PACKAGE DONE %s\n', datestr(now));

function appendCadVariables(vf, R)
% = dev_mr005_stage3c's: SKU<n>_OD / _WALL (light -> heavy), SKU_<MEMBER> = n (0 = removed), BRACE<k>_* (mount tubes)
Mt = R.members(~R.members.removed & ~strcmp(R.members.sku, 'engine'), :);
[u, ~, iu] = unique(Mt.sku, 'stable'); odu = accumarray(iu, Mt.od_mm, [], @max); wu = accumarray(iu, Mt.wall_mm, [], @max);
[~, o] = sort(odu .^ 2 - (odu - 2 * wu) .^ 2); rank = zeros(numel(u), 1); rank(o) = 1:numel(u);
fid = fopen(vf, 'a'); fprintf(fid, '\n"N_SKU" = %d\n', numel(u));
for k = 1:numel(u), fprintf(fid, '"SKU%d_OD" = %.4f\n"SKU%d_WALL" = %.4f\n', rank(k), odu(k), rank(k), wu(k)); end
key = @(s) upper(regexprep(regexprep(s, '_[LR]$', ''), '\W+', '_')); done = {};
for k = 1:height(Mt)
    kk = key(Mt.member{k}); if any(strcmp(done, kk)), continue, end
    done{end + 1} = kk; fprintf(fid, '"SKU_%s" = %d\n', kk, rank(iu(k))); %#ok<AGROW>
end
Rm = R.members(R.members.removed & ~R.members.brace, :);
for k = 1:height(Rm), kk = key(Rm.member{k}); if ~any(strcmp(done, kk)), done{end + 1} = kk; fprintf(fid, '"SKU_%s" = 0\n', kk); end, end %#ok<AGROW>
B = R.braces; nb = 0;
for k = 1:height(B)
    nb = nb + 1; a = B.from(k, :); b = B.to(k, :); s = Mt.sku(strcmp(regexprep(Mt.member, '_[LR]$', ''), B.pair{k}));
    si = 0; if ~isempty(s), si = rank(find(strcmp(u, s{1}), 1)); end
    fprintf(fid, '"BRACE%d_AX" = %.4f\n"BRACE%d_AY" = %.4f\n"BRACE%d_AZ" = %.4f\n"BRACE%d_BX" = %.4f\n"BRACE%d_BY" = %.4f\n"BRACE%d_BZ" = %.4f\n"BRACE%d_SKU" = %d\n', ...
        nb, a(1), nb, a(2), nb, a(3), nb, b(1), nb, b(2), nb, b(3), nb, si);
end
fprintf(fid, '"N_BRACE" = %d\n', nb); fclose(fid);
end
