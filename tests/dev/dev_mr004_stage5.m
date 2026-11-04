% dev_mr004_stage5 (4 Nov 2026, copy of dev_mr003_stage5): MR004 driveline + Endurance strategy on the FS 2027 objective WITH Efficiency (D 9.4).
% Fuel: scoring/fuelModelSI.m (the suite's restricted-engine model: isfc / AFR / fmep / pumping, DFCO on overrun).
% EFmin (the field's best Efficiency Factor) - no combustion-class FS efficiency data in hand: set to the Endurance Tmin
% time squared x MR002E's simulated fuel, i.e. the most efficient rival runs at the Endurance-winning pace on MR002E-level
% fuel use. Only the RATIO EF/EFmin is scored, so this sets the level, not the direction of a trade; replace it with real
% CV-class results (EF of the event winner) when available.
% Variables: chain final drive (rear sprocket, 13T front held - its chain wrap / OD rows are validated in the frame layer),
% and an Endurance-only rev limit (a fuel-saving map: FS lets the engine map change between disciplines).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR004'); o3 = fullfile(root, 'reports', 'MR003');
fprintf('MR004 stage 5 start %s\n', datestr(now));
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin'); Tmin = J.Tmin;
rig = @rigLim;
ref = rig(carMR002Eref()); car3 = rig(carMR004());
% --- bench fuel / EFmin from MR002E (same model, same courses) ---
[~, TE, ~, XE] = mr003FsDirectEff(ref, ctx, Vc, Tmin, struct('EFmin', 1));
EFmin = (Tmin(4) * XE.laps)^2 * XE.fuel_kg; EFref = struct('EFmin', EFmin);
[PE, ~, perE] = mr003FsDirectEff(ref, ctx, Vc, Tmin, EFref, struct('arb', XE.arb, 'k', XE.k));
fprintf('MR002E: fuel %.3f kg (%.2f L) over %d laps, EF %.4g -> FS points %.2f %s\n', XE.fuel_kg, XE.fuel_L, XE.laps, XE.EF, PE, mat2str(perE, 4));
% --- MR003 baseline ---
[P0, T0, per0, X0] = mr003FsDirectEff(car3, ctx, Vc, Tmin, EFref);
o = struct('arb', X0.arb, 'k', X0.k);
fprintf('MR004 baseline (13/%d, final %.3f): fuel %.3f kg, FS %.2f %s\n', round(car3.powertrain.driveline.final_drive * 13), car3.powertrain.driveline.final_drive, X0.fuel_kg, P0, mat2str(per0, 4));
% --- final drive: rear sprocket scan, 13T front ---
zr = 44:2:58; Pz = nan(size(zr)); Tz = nan(numel(zr), 4); Ez = Pz;
for i = 1:numel(zr)
    c = car3; c.powertrain.driveline.final_drive = zr(i) / 13; if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
    [Pz(i), Tz(i, :), pz, Xz] = mr003FsDirectEff(c, ctx, Vc, Tmin, EFref, o); Ez(i) = Xz.fuel_kg;
    fprintf('  13/%d (%.3f): FS %.2f %s fuel %.3f kg\n', zr(i), zr(i) / 13, Pz(i), mat2str(pz, 4), Ez(i));
end
[~, ib] = max(Pz); zb = zr(ib);
for zz = [zb - 1, zb + 1]
    c = car3; c.powertrain.driveline.final_drive = zz / 13; if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
    [pzz, ~, pz] = mr003FsDirectEff(c, ctx, Vc, Tmin, EFref, o); fprintf('  13/%d (%.3f): FS %.2f %s\n', zz, zz / 13, pzz, mat2str(pz, 4));
    if pzz > Pz(ib), zb = zz; Pz(ib) = pzz; end
end
car5 = car3; car5.powertrain.driveline.final_drive = zb / 13; if isfield(car5, 'derived'), car5 = rmfield(car5, 'derived'); end
% packaging of the chosen rear sprocket against the frame layer (sprocket OD clear, diff sprocket above the lower lateral)
Ly = load(fullfile(o3, 'MR003_layout.mat')); Bc = Ly.B; Bc.chain.zR = zb; Sc = frameStations(Bc, Ly.R.v); Rc = checkFrameRules(Sc);
ch = Rc.table(contains(Rc.table.check, {'Chain', 'Sprocket', 'Diff sprocket'}), {'check', 'value', 'limit', 'margin', 'pass'}); disp(ch);
if ~all(ch.pass), warning('13/%d fails a chain / sprocket packaging row - keep the next-best ratio that passes', zb); end
% --- Endurance-only rev limit (fuel map) at the chosen gearing ---
rlim = [10500 11500 12500 13500 14400]; Pr = nan(size(rlim));
for i = 1:numel(rlim)
    oo = o; oo.endRedline = rlim(i);
    [Pr(i), ~, pr, Xr] = mr003FsDirectEff(car5, ctx, Vc, Tmin, EFref, oo);
    fprintf('  Endurance limit %d rpm: FS %.2f %s fuel %.3f kg, end total %.1f s\n', rlim(i), Pr(i), mat2str(pr, 4), Xr.fuel_kg, Xr.Tend_total_s);
end
[Pbest, ir] = max(Pr);
fprintf('\nBEST: 13/%d (final %.3f), Endurance rev limit %d rpm -> FS %.2f (MR004 baseline %.2f, MR002E %.2f)\n', zb, zb / 13, rlim(ir), Pbest, P0, PE);
T5 = table(zr', Pz', Ez', 'VariableNames', {'rearSprocket', 'FSpoints', 'fuel_kg'}); writetable(T5, fullfile(out, 'MR004_gearing_scan.csv'));
T6 = table(rlim', Pr', 'VariableNames', {'enduranceRevLimit_rpm', 'FSpoints'}); writetable(T6, fullfile(out, 'MR004_endurance_map_scan.csv'));
save(fullfile(out, 'stage5.mat'), 'zr', 'Pz', 'Ez', 'zb', 'rlim', 'Pr', 'Pbest', 'P0', 'PE', 'perE', 'per0', 'XE', 'X0', 'EFmin');
fprintf('STAGE5 DONE %s\n', datestr(now));

function c = rigLim(c)
c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400;
if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
end
