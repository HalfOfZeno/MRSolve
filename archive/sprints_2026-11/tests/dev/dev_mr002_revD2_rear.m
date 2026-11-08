% dev_mr002_revD2_rear (2 Nov 2026) - rev D re-solve #2: the first rev D solve put the tie-rod inner pickup at X 1241 (short toe lever -> rear compliance steer x32, lap time +7.6 %).
% This variant limits the tie inner X band and can seed from rev C. Env: MR002_TAG, MR002_SEED (car|revC), MR002_TIEX0/1.
% (orig) dev_mr002_revD_rear (2 Nov 2026): rev D = rev C tabs + MAIN HOOP LEANED rearward (Percy v2: 8.5 deg, base X 1238.9) so the rear front-leg pickups sit on the leaned legs.
% (was dev_mr002_tab_rear) MR002 REAR re-solved with a chassis tab allowance.
% The rear structure (main-hoop legs, brace post, rails) sits at |Y| = YR (engine-side clearance),
% each arm pickup is on a flat tab that leaves the tube OUTBOARD (+Y) with the hole centre
% tab = 8..25 mm from the tube SURFACE, i.e. Y_pickup in [YR + 12.7 + 8, YR + 12.7 + 25].
% Seeds from reports/MR002/MR002_geometry.mat; writes ONLY to reports/MR002_revD/.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR002_revD'); if ~isfolder(out), mkdir(out); end
tag = getenv('MR002_TAG'); if isempty(tag), tag = 'x'; end
seedMode = getenv('MR002_SEED'); if isempty(seedMode), seedMode = 'car'; end
tx0 = str2double(getenv('MR002_TIEX0')); if isnan(tx0), tx0 = 1450; end
tx1 = str2double(getenv('MR002_TIEX1')); if isnan(tx1), tx1 = 1550; end
YR = str2double(getenv('MR002_YR')); if isnan(YR), YR = 255; end
TLO = str2double(getenv('MR002_TLO')); if isnan(TLO), TLO = 8; end
THI = 25; R = 12.7;
band = [YR + R + TLO, YR + R + THI];
MHXB = 1238.9; MHLEAN = 8.5; mhx = @(z) MHXB + (z - 82.7) * tand(MHLEAN);   % main-hoop centreline X at height z (leaned plane)
car = carMR002(); car.chassis.rearPostX_mm = 1720; car.chassis.mainHoopHalfWidth_mm = YR;
xp = 1720; sis = car.chassis.sisBand_mm; base = car.chassis.hoopBaseBand_mm; zs = car.chassis.halfShaftZ_mm;
rpR0 = rankedParams(car, 'rear'); hgt = [rpR0.sisFloorHeight, rpR0.sisFloorHeight + rpR0.sisHeight]; wcx = car.geometry.hpRear.wheel.center0(1);
car.chassis.cornerBoxRear_mm = struct( ...
    'upper_mf', [mhx(sis(1)) band(1) sis(1); mhx(sis(2)) band(2) sis(2)], ...
    'lower_mf', [mhx(base(1)) band(1) base(1); mhx(base(2)) band(2) base(2)], ...
    'upper_mr', [xp band(1) zs + 60; xp band(2) 420], ...
    'lower_mr', [xp band(1) 83; xp band(2) zs - 60], ...
    'tie_inner', [tx0 band(1) hgt(1); tx1 band(2) hgt(2)]);
fprintf('MR002 tab REAR %s: YR %.1f, pickup Y band %.1f..%.1f, post X %d\n', datestr(now, 'yyyy-mm-dd HH:MM'), YR, band(1), band(2), xp);
prog = @(m) fprintf('  %s\n', m);
rp = rankedParams(car, 'rear');
hpR0 = car.geometry.hpRear; c0 = hpToCorner(hpR0, rp, 'rear'); [d0, g0] = evaluateCornerR(c0, rp);
if strcmp(seedMode, 'revC'), Cc = load(fullfile(root, 'reports', 'MR002_tab', 'MR002_tab_rear.mat')); car.geometry.hpRear = Cc.hpRear; fprintf('seed = rev C solution\n'); end
fprintf('tag %s seed %s tie inner X band %g..%g\n', tag, seedMode, tx0, tx1);
t0 = tic;
[hpR, RR] = optimizeCornerRanked(car, 'rear', struct('seed', 'car', 'nStarts', 12, 'stages', 'both', 'progress', prog));
fprintf('REAR done in %.0f s: feasible %d gMax %.3f\n', toc(t0), RR.feasible, RR.gMax); disp(RR.cornerStages); if isfield(RR, 'actuationStages'), disp(RR.actuationStages); end
c1 = hpToCorner(hpR, rp, 'rear'); [d1, g1] = evaluateCornerR(c1, rp);
fn = fieldnames(d0);
fprintf('\nmetric                 before        after       delta\n');
for k = 1:numel(fn)
    if isnumeric(d0.(fn{k})) && isscalar(d0.(fn{k})), fprintf('%-18s %11.4f %11.4f %11.4f\n', fn{k}, d0.(fn{k}), d1.(fn{k}), d1.(fn{k}) - d0.(fn{k})); end
end
fprintf('\nPickups (X Y Z):\n'); nm = {'upper.mf','upper.mr','lower.mf','lower.mr','tie.inner'};
pts0 = {c0.upper.mf, c0.upper.mr, c0.lower.mf, c0.lower.mr, c0.tie.inner}; pts1 = {c1.upper.mf, c1.upper.mr, c1.lower.mf, c1.lower.mr, c1.tie.inner};
for k = 1:5, fprintf('%-10s before %s  after %s  dY %+.2f\n', nm{k}, mat2str(pts0{k}, 6), mat2str(pts1{k}, 6), pts1{k}(2) - pts0{k}(2)); end
hpRear = hpR; hpFront = car.geometry.hpFront; label = sprintf('MR002 rev D rear re-solved, leaned MH %.1f deg, tabs (YR %.0f)', MHLEAN, YR);
% compliance check of the result (the optimiser does not see it)
cc = car; cc.chassis.rearPostX_mm = 1720; cc.geometry.hpRear = hpRear; cc.geometry.wheelbaseBallJoint_mm = hpRear.lower.ballJoint0(1) - cc.geometry.hpFront.lower.ballJoint0(1);
cc = carDerive(cc, 'full'); CR = cc.derived.complianceRear; disp(CR);
fprintf('COMPLIANCE toePerFy %.5f camberPerFy %.5f toePerFx %.5f camberPerFx %.5f (original -0.00092 / 0.00021 / -0.00026 / -0.00008)\n', CR.toePerFy, CR.camberPerFy, CR.toePerFx, CR.camberPerFx);
fn2 = fullfile(out, ['MR002_revD_rear_' tag '.mat']);
save(fn2, 'hpRear', 'hpFront', 'RR', 'd0', 'd1', 'g1', 'label', 'band', 'YR', 'CR');
fprintf('SAVED %s\nTAB REAR DONE\n', fn2);
