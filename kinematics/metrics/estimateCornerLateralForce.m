function Fy = estimateCornerLateralForce(wheelLoadN, vp, axleDemandN, axleLoadN)
%ESTIMATECORNERLATERALFORCE Rough lateral tyre force (N) at one wheel, used
%   ONLY to drive the elastokinematic compliance correction
%   (core/complianceStub.m) with SOME force number - nothing else in this
%   project computes tyre forces at all (every existing metric is pure
%   geometry or vertical load, see metrics/computeLoadTransfer.m). No real
%   tyre data exists for this car - the FSAE Tire Test Consortium (TTC)
%   data is NDA'd/de-identified, the same constraint the separate FSAE_LTS
%   lap-time project already documents for its own tire model (see
%   claude/FSAE_LTS_status.md's "Key placeholders still needed" section) -
%   so this uses a single ASSUMED peak lateral friction coefficient
%   (vp.tireMuyAssumed, ASSUMED-TIRE-1) applied directly to the wheel's
%   vertical load - NOT a real load-sensitive Pacejka curve (real tyre mu
%   DROPS as load increases; this ignores that, so it systematically
%   OVERESTIMATES Fy at the heavily-loaded outer wheel and UNDERESTIMATES
%   the load-sensitivity-driven left/right imbalance a real tyre pair
%   shows - a documented simplification, not an oversight).
%
%   If/when real TTC-derived tyre coefficients exist (either sourced
%   directly, or via the separate FSAE_LTS project's own tire model, which
%   has the identical placeholder-data problem and the identical TODO),
%   replace this function's body with a real load-sensitive mu lookup -
%   call sites (main/runDesignAnalysis.m) do not need to change, only this
%   function's internals.
%
%   Inputs: wheelLoadN (scalar or array, N, vertical wheel load - e.g. from
%   metrics/computeLoadTransfer.m's outerFrontWheelN/innerFrontWheelN);
%   vp (optional, defaults to vehicleParams()).
%
%   Optional axleDemandN / axleLoadN (added 2026-09-24, review R2 nit):
%   the lateral force this axle must actually produce (m*ay*g*weight share,
%   by yaw-moment equilibrium) and its total vertical load. The wheel then
%   gets its load-proportional share of that demand, capped at mu*Fz --
%   without them the capacity mu*Fz is returned, which overstates the force
%   below the limit.
%
%   Returns Fy (N, same size as wheelLoadN, unsigned magnitude).
if nargin < 2 || isempty(vp)
    vp = vehicleParams();
end
Fy = vp.tireMuyAssumed .* wheelLoadN;
if nargin >= 4 && ~isempty(axleDemandN) && ~isempty(axleLoadN)
    Fy = min(Fy, abs(axleDemandN) .* wheelLoadN ./ max(axleLoadN, eps));
end
end
