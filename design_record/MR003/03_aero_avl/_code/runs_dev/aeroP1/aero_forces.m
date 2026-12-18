function [Fdown, Fdrag] = aero_forces(V, ap, ax, h)
% 14 Oct 2026: a 4th argument h = [hF hR] (mm, per element of V, or 1x2)
% evaluates the ride-height map (aero/aeroMap.m) instead of the constants;
% aero/aero_converged.m is the caller that finds the heights the car sits
% at. Without h: the constants (+ the rear-wing angle deltas), as before.
%AERO_FORCES Downforce and drag at speed V, optionally pitch-sensitive.
%   V  : speed [m/s], any size
%   ap : aero parameter struct, see aero_params_default.m
%   ax : OPTIONAL longitudinal acceleration [m/s^2], signed (default 0 =
%        no pitch effect, byte-identical to the pre-2026-09-23 formula).
%        Positive = accelerating (squat), negative = braking (dive).
%
%   Fdown = 0.5*rho*V^2*CL_eff*A   (positive = pressing car into ground)
%   Fdrag = 0.5*rho*V^2*CD_eff*A   (positive = opposing motion)
%
% PITCH SENSITIVITY (added 2026-09-23, gap 5 of the 5-item completeness
% menu): CL_eff/CD_eff scale linearly with ax/g via
% ap.pitch_sensitivity_CL_per_g / _CD_per_g (aero_params_default.m),
% both 0 by default so this is a pure no-op extension unless a team
% opts in with real ride-height-sensitivity data. See that file's
% comments for the full rationale (no ride-height/suspension-travel
% state exists in this codebase, so ax is used directly as the pitch
% -attitude proxy rather than fabricating an uncalibratable intermediate
% "ride height" variable).

if nargin < 3 || isempty(ax), ax = 0; end

g = 9.81;
if nargin > 3 && ~isempty(h)
    if numel(h) == 2, hF = h(1) * ones(size(V)); hR = h(2) * ones(size(V));          % one pair for every speed
    else, hF = reshape(h(:, 1), size(V)); hR = reshape(h(:, 2), size(V)); end       % a pair per element of V
    [ClA, CdA] = aeroMap(ap, hF, hR);
    CL_eff = ClA / ap.A; CD_eff = CdA / ap.A;
elseif isfield(ap, 'rearWing')
    [ClA, CdA] = aeroMap(setfield(ap, 'map', struct('enabled', false)), 0, 0);   % constants + the wing angle %#ok<SFLD>
    CL_eff = ClA / ap.A; CD_eff = CdA / ap.A;
else
    CL_eff = ap.CL * getfield_or(ap, 'cfdFactor', 1);   % 15 Nov 2026: CFD-to-track factor (aeroMap applies it on the other paths)
    CD_eff = ap.CD;
end
% 16 Nov 2026 (aero interface P1.3): the scalar pitch sensitivities scale the coefficient the branch above chose
% (they used to REPLACE it with the constant CL / CD, dropping the map and the wing-angle deltas), and they are not
% applied at all when a real ride-height map was evaluated: the map already carries pitch through hF / hR.
mapUsed = nargin > 3 && ~isempty(h) && aeroHasRealMap(ap);
if ~mapUsed && isfield(ap, 'pitch_sensitivity_CL_per_g') && ap.pitch_sensitivity_CL_per_g ~= 0
    CL_eff = CL_eff .* (1 + ap.pitch_sensitivity_CL_per_g .* ax ./ g);
end
if ~mapUsed && isfield(ap, 'pitch_sensitivity_CD_per_g') && ap.pitch_sensitivity_CD_per_g ~= 0
    CD_eff = CD_eff .* (1 + ap.pitch_sensitivity_CD_per_g .* ax ./ g);
end
CL_eff = max(CL_eff, 0); % physically, downforce shouldn't go negative from this linear proxy
CD_eff = max(CD_eff, 0);

q = 0.5 .* ap.rho_air .* V.^2;
Fdown = q .* CL_eff .* ap.A;
Fdrag = q .* CD_eff .* ap.A;

end
