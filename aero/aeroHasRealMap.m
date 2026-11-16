function tf = aeroHasRealMap(ap)
%AEROHASREALMAP True when ap.map is a real ride-height map: enabled, gridded in both ride heights, and its source does
% not start with "flat" (aeroMap treats a flat-labelled map as the constants, ledger L-S5-flatMap).
% A real map already carries pitch through hF / hR, so the scalar pitch sensitivities (aero_params_default
% pitch_sensitivity_CL_per_g / _CD_per_g) must not be applied on top: that would count pitch twice
% (Handoffs/MR003_aero_MRSolve_map_interface_r0.md P1.3, 16 Nov 2026).
%   tf = aeroHasRealMap(car.aero)
tf = isfield(ap, 'map') && isstruct(ap.map) && getfield_or(ap.map, 'enabled', true) ...
    && numel(getfield_or(ap.map, 'hF_mm', [])) > 1 && numel(getfield_or(ap.map, 'hR_mm', [])) > 1 ...
    && ~(isfield(ap.map, 'source') && startsWith(lower(char(ap.map.source)), 'flat'));
end
