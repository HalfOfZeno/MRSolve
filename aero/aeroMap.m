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
else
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
ClA = ClA * getfield_or(ap, 'cfdFactor', 1);
ClA = max(ClA, 0); CdA = max(CdA, 0); cop = min(max(cop, 0.05), 0.95);
end
