function [ClA, CdA, cop] = aeroMap(ap, hF_mm, hR_mm)
%AEROMAP Lift-area, drag-area and centre of pressure at the given front /
% rear ride heights (14 Oct 2026): bilinear interpolation of the ride-
% height map ap.map (grids hF_mm / hR_mm, matrices ClA / CdA / CoP indexed
% (front, rear), clamped at the edges), plus the rear-wing angle deltas
% ap.rearWing (dClA / dCdA / dCoP per degree from ref_deg). Without a map
% (or map.enabled false) the constants CL*A, CD*A, CoP_front_frac are
% returned, so the lap sim is unchanged until the team supplies a map.
%
%   [ClA, CdA, cop] = aeroMap(ap, hF_mm, hR_mm)    hF/hR any common size
%   The default map (aero_params_default) is FLAT - the constants at every
%   ride height - because ground-effect sensitivity is car-specific (sign
%   and size depend on the undertray); aeroMapExample(ap) builds a typical
%   one to see what the machinery does. Replace with CFD / wind-tunnel data.
ClA0 = ap.CL * ap.A; CdA0 = ap.CD * ap.A; cop0 = ap.CoP_front_frac;
% 15 Nov 2026 (deviation ledger L-S5-flatMap): a map labelled flat (map.source 'flat ...') IS the constants, as this
% header says - the default flat map was frozen at the 2.2 / 1.0 / 0.45 placeholders while the car's CL / CD / CoP
% moved on (MR002F: ClA 5.447), so every non-scoring analysis ran on the placeholders. A flat map now returns the
% constants. (Scoring always ran on the constants: aeroConfig switches the map off.)
isFlat = isfield(ap, 'map') && isstruct(ap.map) && isfield(ap.map, 'source') && startsWith(lower(char(ap.map.source)), 'flat');
sz = size(hF_mm + hR_mm);   %#ok<ELARLOG> common (broadcast) size of the two ride-height inputs
if ~isFlat && isfield(ap, 'map') && isstruct(ap.map) && getfield_or(ap.map, 'enabled', true) && numel(ap.map.hF_mm) > 1 && numel(ap.map.hR_mm) > 1
    mp = ap.map;
    hF = min(max(hF_mm, min(mp.hF_mm)), max(mp.hF_mm)); hR = min(max(hR_mm, min(mp.hR_mm)), max(mp.hR_mm));
    hF = hF .* ones(sz); hR = hR .* ones(sz);
    [HR, HF] = meshgrid(mp.hR_mm, mp.hF_mm);
    ClA = interp2(HR, HF, mp.ClA, hR, hF, 'linear');
    CdA = interp2(HR, HF, mp.CdA, hR, hF, 'linear');
    cop = interp2(HR, HF, mp.CoP, hR, hF, 'linear');
    usedMap = true;
    % 16 Nov 2026 (aero interface P2.1): an ITEMISED map carries the axle split (ClA_F) and the drag line height
    % (zDrag_m) instead of folding the drag pitching moment into CoP. It is turned into the exact equivalent CoP here,
    % with the CFD-to-track factor on the LIFT only (drag raw):
    %   front axle aero load / q = cfd * ClA_F - CdA * z_drag / WB,   total / q = cfd * ClA
    % so four_corner_loads / heave_travel / camber_to_ground need no change. Exact wherever the map has downforce; at
    % ClA ~ 0 a pure pitch couple cannot be a CoP, and there the parts' share alone is kept (cop = ClA_F / ClA).
    itemised = strcmpi(char(getfield_or(mp, 'convention', 'cop')), 'itemised') && ~isempty(getfield_or(mp, 'ClA_F', [])) ...
        && ~isempty(getfield_or(mp, 'zDrag_m', []));
    if itemised
        WB = getfield_or(mp, 'wheelbase_m', getfield_or(ap, 'wheelbase_m', NaN));
        if ~isfinite(WB), error('aeroMap:wheelbase', 'An itemised map needs map.wheelbase_m (aeroConfig sets it).'); end
        ClAF = interp2(HR, HF, mp.ClA_F, hR, hF, 'linear'); zD = interp2(HR, HF, mp.zDrag_m, hR, hF, 'linear');
    end
else
    usedMap = false; itemised = false;
    ClA = ClA0 * ones(sz); CdA = CdA0 * ones(sz); cop = cop0 * ones(sz);
end
if isfield(ap, 'rearWing') && isstruct(ap.rearWing)
    rw = ap.rearWing; da = getfield_or(rw, 'angle_deg', 0) - getfield_or(rw, 'ref_deg', 0);
    ClA = ClA + getfield_or(rw, 'dClA_per_deg', 0) * da;
    CdA = CdA + getfield_or(rw, 'dCdA_per_deg', 0) * da;
    cop = cop + getfield_or(rw, 'dCoP_per_deg', 0) * da;
end
% 15 Nov 2026 (L-S5-cfdFactor): CFD-to-track correlation factor on the DOWNFORCE (ap.cfdFactor, default 1 = the raw
% CFD / map value). Published FS correlation is 9-35 % optimistic on downforce; no CdA correlation error is published,
% so drag is not scaled (Research/FS_aero_ranges_and_novel_concepts.md). The factor's distribution for robustness runs
% is ap.cfdFactorUncertainty.
cfd = getfield_or(ap, 'cfdFactor', 1);
if itemised
    ClAt = ClA * cfd; frontLoad = cfd * ClAF - CdA .* zD / WB;
    ok = abs(ClAt) > 1e-3;
    cop(ok) = frontLoad(ok) ./ ClAt(ok); cop(~ok) = ClAF(~ok) ./ max(ClA(~ok), 1e-9);
    if isfield(ap, 'rearWing') && isstruct(ap.rearWing)    % the wing-angle CoP delta on top, as on the CoP path
        cop = cop + getfield_or(ap.rearWing, 'dCoP_per_deg', 0) * (getfield_or(ap.rearWing, 'angle_deg', 0) - getfield_or(ap.rearWing, 'ref_deg', 0));
    end
    ClA = ClAt;
else
    ClA = ClA * cfd;
end
ClA = max(ClA, 0); CdA = max(CdA, 0);
% 16 Nov 2026 (aero interface P2.2): the 0.05-0.95 CoP clamp stays on the scalar placeholder only. A real map's front
% share may leave [0, 1] (a front wing ahead of the front axle unloads the rear: 'front' config share > 1).
if ~usedMap, cop = min(max(cop, 0.05), 0.95); end
end
