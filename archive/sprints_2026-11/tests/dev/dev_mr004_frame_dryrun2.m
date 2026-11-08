% dev_mr004_frame_dryrun2 (4 Nov 2026): the reviewed frame pipeline end to end on the current MR004 geometry - fresh CAD
% export (ENG_CG, OPT_POST_TO_UPPER), CAD-foot check, chain statics, kerb strike, lap fatigue spectrum, member optimiser
% (imperial), plus the IIW FAT 71 sensitivity. Prints only; writes reports/MR004/frame_dryrun2.mat.
warning('off', 'all'); warning('on', 'frameFE:residual');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR004'); o3 = fullfile(root, 'reports', 'MR003');
car4 = carMR004(struct('frame', false)); vr = car4.meta.variant; lay = 'MR003_layout.mat'; if strcmp(vr, 'tray'), lay = 'MR004tray_layout.mat'; end
Ly = load(fullfile(o3, lay)); vf = fullfile(tempdir, 'mr004_dryrun2_vars.txt');
exportFrameVariables(car4, Ly.S, Ly.B, vf); FM = frameMacroModel(vf);
fprintf('variant ''%s'': %d nodes, %d elements, %d members\n', vr, size(FM.X, 1), size(FM.E, 1), height(FM.members));
disp(FM.footCheck(FM.footCheck.cadFootToTube_mm > 1 | FM.footCheck.cadFootToProjection_mm > 1, :));
% chain statics: the unit chain case's net load must be (0, rR, 0)
[LCu, ~, ui] = frameLoadCasesFE(car4, FM, struct('unit', true)); Fc = LCu(end).F; r = FM.X / 1000;
fprintf('unit chain: net force %s N, net moment %s N m (expect 0 and [0 rR 0] with rR = %.4f m)\n', mat2str(sum(Fc(:, 1:3)), 3), ...
    mat2str(sum(cross(r, Fc(:, 1:3), 2), 1) + sum(Fc(:, 4:6), 1) / 1000, 3), 15.875 / (2 * sind(180 / 52)) / 1000);
t0 = tic; KS = kerbStrikeLoads(car4);
fprintf('kerb: V %.1f m/s, factor F %.2f R %.2f, peak FzLink %s, min tyre Fz %s, curb lateral cap %s g (%.0f s)\n', KS.V_mps, KS.factor, ...
    mat2str(round(KS.peakFzLink_N)), mat2str(round(KS.minTyreFz_N)), mat2str(KS.curbLateralCap_g, 3), toc(t0));
st = structureDefaults(); st.loadFactors.bumpG = KS.factorMax; st.loadFactors.curbVerticalG = KS.factorMax;
st.loadFactors.curbLateralG = min([2, KS.curbLateralCap_g(isfinite(KS.curbLateralCap_g))]); car4.structure = st;
t0 = tic; FS = frameFatigueSpectrum(car4, FM); fprintf('spectrum: %d samples, %.0f laps life, %.0f s\n', size(FS.C, 1), FS.nLapsLife, toc(t0));
fprintf('peak |input| per unit: %s\n', mat2str(round(FS.meta.peakAbs_N)));
secU = repmat([25.4 1.2446], height(FM.members), 1); kFE0 = frameFE(FM, secU, struct('name', {}, 'F', {}, 'kind', {})).K_NmPerDeg;
fprintf('free-free K at 1.000 x 0.049 everywhere: %.0f N m/deg\n', kFE0);
car4.chassis.torsionalStiffness_NmPerDeg = kFE0;
o = struct('family', 'imperial', 'fatigue', FS, 'Kscale', 1, 'pointsPerKg', 1.3, 'pointsPerNmPerDeg', 0.4 / 500, 'debug', true);
t0 = tic; R = optimizeFrameMembers(FM, car4, o);
fprintf('\nEN 1993-1-9 design: %.2f kg tubes (MR003 sizes %.2f), K %.0f, stuck: %s (%.0f s)\n', R.mass_kg, R.baseline.mass_kg, R.K_NmPerDeg, strjoin(R.stuck', ', '), toc(t0));
disp(R.skus); disp(R.notes');
M = R.members(~R.members.removed, :); [~, ix] = sort(M.stressRatio, 'descend');
disp(M(ix(1:min(20, end)), {'member', 'ruleClass', 'sku', 'mass_kg', 'stressRatio', 'bucklingRatio', 'governingCase'}));
gk = M.governingCase; fprintf('governing: fatigue %d, design (kerb / curb) %d, ggv %d\n', nnz(contains(gk, 'Fatigue')), nnz(contains(gk, {'Bump', 'Curb'})), nnz(~contains(gk, {'Fatigue', 'Bump', 'Curb'}) & ~cellfun(@isempty, gk)));
% sensitivity: the IIW nominal-stress format (FAT 71, m 3, D 0.5, no partial factor)
FSi = FS; FSi.FAT = 71; FSi.m = 3; FSi.Dallow = 0.5; FSi.gammaMf = 1; FSi.wallRatio = false; o.fatigue = FSi; o.debug = false;
t0 = tic; Ri = optimizeFrameMembers(FM, car4, o);
fprintf('IIW FAT 71 sensitivity: %.2f kg tubes, stuck: %s (%.0f s)\n', Ri.mass_kg, strjoin(Ri.stuck', ', '), toc(t0));
save(fullfile(out, 'frame_dryrun2.mat'), 'R', 'Ri', 'KS', 'FS', 'kFE0', '-v7.3');
fprintf('DRYRUN2 DONE %s\n', datestr(now));
