function [R, carF, P, info] = mr005Frame(car, vf, opts)
%MR005FRAME (4 Nov 2026) One car's frame members sized by the MR005 method, so every car in the MR005 benchmark is
% sized alike (like-for-like):
%   - FS 2027 rule classes (structure/tubeCatalogue + frameMacroModel defaults, FS T 3.2.1 Table 2)
%   - the car's OWN rare cases: kerb-strike factors from its 36-state transient (structure/kerbStrikeLoads: 25 mm x 1 m
%     kerb at the cornering V95), curb lateral = its GGV peak ay capped by its weakest link
%   - recurring cases as lap-spectrum fatigue (structure/frameFatigueSpectrum: rainflow + Miner, EN 1993-1-9 Table 8.7
%     CHS joints, m 5, gammaMf 1.15, 1100 km = one season, team decision 4 Nov 2026), static peak at 180 / 1.15
%   - car K = the free-free FE stiffness of the optimised frame (Kscale 1)
%   - exchange rates (points per kg, per N m/deg) by finite difference on the direct scorer AT THIS CAR, unless given
%   [R, carF, P, info] = mr005Frame(car, vf, opts)
%   vf    CAD variables file (cad/exportFrameVariables) of this car's frame
%   opts.score  @(car) FS points (required);  opts.maxSkus (6), opts.family ('imperial'), opts.ppk / opts.ppK,
%   opts.structure (reuse the kerb factors), opts.FS (reuse the spectrum's C, re-basis on this frame's unit cases),
%   opts.noScore (true: skip the final direct score, P = NaN - R.pointsDelta is the optimiser's own points vs baseline)
%   R     optimizeFrameMembers result;  carF  the car with the frame mass change and K;  P  its FS points
if nargin < 3, opts = struct(); end
fsP = opts.score;
FM = frameMacroModel(vf);
if isfield(opts, 'structure'), car.structure = opts.structure; else, car = withKerbFactors(car); end
secU = repmat([25.4 1.2446], height(FM.members), 1);
kFE0 = frameFE(FM, secU, struct('name', {}, 'F', {}, 'kind', {})).K_NmPerDeg;
car.chassis.torsionalStiffness_NmPerDeg = kFE0;
if isfield(opts, 'FS'), FS = opts.FS; FS.LCunit = frameLoadCasesFE(car, FM, struct('unit', true));
else, FS = frameFatigueSpectrum(car, FM, struct('designLife_km', 1100)); end
i0 = find(contains({car.mass.components.name}, 'Chassis frame'), 1);
if isfield(opts, 'ppk'), ppk = opts.ppk; ppK = opts.ppK; p0 = NaN;
else
    p0 = fsP(car);
    cM = car; cM.mass.components(i0).mass_kg = cM.mass.components(i0).mass_kg + 5; cM = carRederiveTotals(cM);
    cK = car; cK.chassis.torsionalStiffness_NmPerDeg = cK.chassis.torsionalStiffness_NmPerDeg + 1000;
    ppk = (p0 - fsP(cM)) / 5; ppK = (fsP(cK) - p0) / 1000;
end
ro = struct('pointsPerKg', max(ppk, 0), 'pointsPerNmPerDeg', max(ppK, 0), 'fatigue', FS, 'Kscale', 1, ...
    'family', getfield_or(opts, 'family', 'imperial'), 'maxSkus', getfield_or(opts, 'maxSkus', 6));
for pf = {'braceOpts', 'topologyLoaded', 'viewCheck', 'maxTier', 'debug', 'odMax'}, if isfield(opts, pf{1}), ro.(pf{1}) = opts.(pf{1}); end, end
t0 = tic; R = optimizeFrameMembers(FM, car, ro); tOpt = toc(t0);
carF = car; carF.mass.components(i0).mass_kg = carF.mass.components(i0).mass_kg + R.mass_kg - R.baseline.mass_kg;
carF.chassis.torsionalStiffness_NmPerDeg = R.Kcar_NmPerDeg; carF = carRederiveTotals(carF);
if isfield(carF, 'derived'), carF = rmfield(carF, 'derived'); end
if getfield_or(opts, 'noScore', false), P = NaN; else, P = fsP(carF); end
info = struct('kFE0', kFE0, 'ppk', ppk, 'ppK', ppK, 'p0', p0, 'FS', FS, 'structure', car.structure, 'FM', FM, 'ro', ro, 't_s', tOpt);
fprintf('  frame (%s, <= %d SKUs): %.2f kg tubes (MR003 sizes %.2f), K %.0f N m/deg, %d SKUs, stuck %d %s -> %.2f FS points (%.0f s)\n', ...
    R.family, ro.maxSkus, R.mass_kg, R.baseline.mass_kg, R.Kcar_NmPerDeg, height(R.skus), numel(R.stuck), strjoin(R.stuck', ', '), P, tOpt);
end

function car = withKerbFactors(car)
% the rare design cases from the car's own transient (= dev_mr004_stage3's)
t0 = tic; KS = kerbStrikeLoads(car);
st = getfield_or(car, 'structure', structureDefaults()); d0 = structureDefaults();
if ~isfield(st, 'loadFactors'), st.loadFactors = d0.loadFactors; end
lc = min([KS.ayMax_g, KS.curbLateralCap_g(isfinite(KS.curbLateralCap_g))]);
st.loadFactors.bumpG = KS.factor; st.loadFactors.curbVerticalG = KS.factor; st.loadFactors.curbLateralG = lc;
car.structure = st;
fprintf('  kerb strike %.0f mm x %.1f m at %.1f m/s: vertical factor F %.2f / R %.2f, curb lateral %.2f g (%.0f s)\n', ...
    1000 * KS.height_m, KS.length_m, KS.V_mps, KS.factor, lc, toc(t0));
end
