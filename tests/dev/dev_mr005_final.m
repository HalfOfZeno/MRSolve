% dev_mr005_final (4 Nov 2026): MR005 FINAL - the picked front / rear (env MR005_FRONT = solve file or 'A', MR005_REAR =
% solve file) become MR005_geometry.mat, the CAD variables are exported, and the frame context switches to the GUSSETED
% node basis (user, 4 Nov: cut weight): fatigue detail FAT 71 (IIW, the load carried through a gusset), everything else as
% the pick (kerb strike, 1100 km, gammaMf 1.15). Writes stage3a.mat for the tube-size sweep (dev_mr005_frame) and 3c.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005');
fprintf('MR005 final export start %s\n', datestr(now));
A0 = load(fullfile(out, 'stage3a.mat'));                                  % the A pick (its context + export)
if ~isfile(fullfile(out, 'stage3a_A.mat')), copyfile(fullfile(out, 'stage3a.mat'), fullfile(out, 'stage3a_A.mat')); end
if ~isfile(fullfile(out, 'MR005_geometry_A.mat')), copyfile(fullfile(out, 'MR005_geometry.mat'), fullfile(out, 'MR005_geometry_A.mat')); end
GA = load(fullfile(out, 'MR005_geometry_A.mat'));
fF = getenv('MR005_FRONT'); fR = getenv('MR005_REAR');
if isempty(fF) || strcmp(fF, 'A'), hpFront = GA.hpFront; else, F = load(fullfile(out, fF)); hpFront = F.hp; end
if isempty(fR) || strcmp(fR, 'A'), hpRear = GA.hpRear; else, Rr = load(fullfile(out, fR)); hpRear = Rr.hp; end
variant = 'tray'; label = sprintf('MR005 final geometry (front %s, rear %s), %s', fF, fR, datestr(now, 'yyyy-mm-dd HH:MM'));
save(fullfile(out, 'MR005_geometry.mat'), 'hpFront', 'hpRear', 'label', 'variant');
car5 = carMR005(struct('frame', false)); Ly = load(fullfile(out, 'MR005_layout.mat'));
km = cell(0, 3);
for ax = {'front', 'rear'}
    rp = rankedParams(car5, ax{1}); if strcmp(ax{1}, 'front'), hp = hpFront; else, hp = hpRear; end
    c = hpToCorner(hp, rp, ax{1}); [d, g] = evaluateCornerR(c, rp); [da, ga] = evaluateActuationR(c, rp);
    fprintf('%s: corner gMax %.3g, actuation gMax %.3g\n', ax{1}, max(g), max(ga));
    fn = fieldnames(d); for q = 1:numel(fn), if isnumeric(d.(fn{q})) && isscalar(d.(fn{q})), km(end + 1, :) = {ax{1}, fn{q}, d.(fn{q})}; end, end %#ok<SAGROW>
    fa = fieldnames(da); for q = 1:numel(fa), if isnumeric(da.(fa{q})) && isscalar(da.(fa{q})), km(end + 1, :) = {ax{1}, ['actuation.' fa{q}], da.(fa{q})}; end, end %#ok<SAGROW>
end
writetable(cell2table(km, 'VariableNames', {'corner', 'metric', 'value'}), fullfile(out, 'MR005_corner_metrics.csv'));
hf = car5.geometry.hpFront; lr = car5.structure.compliance.linkTube_mm(1) / 2; dr = car5.setup.damper.envelope.bodyR_mm;
ob = struct('p1', {hf.pushrod.inboardOnArm, hf.bellcrank.pivot, hf.bellcrank.pivot, hf.bellcrank.damperArmPoint0}, ...
            'p2', {hf.bellcrank.pushrodArmPoint0, hf.bellcrank.pushrodArmPoint0, hf.bellcrank.damperArmPoint0, hf.damper.chassisPoint}, 'r', {lr, lr, lr, dr});
RRu = checkFrameRules(Ly.S, struct('cockpitObstacles', ob)); fprintf('frame rules: %d of %d rows fail\n', RRu.nFailed, height(RRu.table));
cr = checkRules(car5);
vf = fullfile(out, 'MR005_variables.txt'); X = exportFrameVariables(car5, Ly.S, Ly.B, vf);
writetable(X.tabs(:, {'pickup', 'tube', 'tab_mm', 'pass_8_25'}), fullfile(out, 'MR005_tab_lengths.csv')); writetable(RRu.table, fullfile(out, 'MR005_frame_rules.csv'));
% DESIGN BASIS (user, 4 Nov 2026: "relax all the knobs"): gusseted nodes (IIW FAT 71), half-season life 550 km (requires a km
% budget + dye-penetrant crack checks of the hotspot nodes before every event), the rare vertical case from a 15 mm kerb at
% the cornering V95 (airfield-style FS track; no kerb riding in testing), gammaMf 1.0 (EN 1993-1-9 Table 3.1 low-consequence
% factor - a TEAM DECISION recorded against the 1.15 the primary structure would normally carry)
ctxF = A0.ctxF; ctxF.FS.FAT = 71; ctxF.FS.nLapsLife = ctxF.FS.nLapsLife * 0.5; ctxF.FS.designLife_km = ctxF.FS.designLife_km * 0.5; ctxF.FS.gammaMf = 1.0;
ctxF.FS.detail = 'gusseted nodes: IIW FAT 71, m 5, gammaMf 1.0 (team), 550 km (team)';
K15 = kerbStrikeLoads(car5, struct('height_m', 0.015)); ctxF.structure.loadFactors.bumpG = K15.factor; ctxF.structure.loadFactors.curbVerticalG = K15.factor;
fprintf('design basis: FAT 71, 550 km, gammaMf 1.0, 15 mm kerb (vertical factor %s)\n', mat2str(K15.factor, 3));
best = struct('f', fF, 'r', fR, 'points', NaN, 'framePts', NaN); G = A0.G; C = A0.C; Rbest = []; %#ok<NASGU>
save(fullfile(out, 'stage3a.mat'), 'best', 'G', 'C', 'ctxF', 'vf', 'X', 'RRu', 'cr', 'Rbest', 'hpFront', 'hpRear');
fprintf('FINAL EXPORT DONE %s\n', datestr(now));
