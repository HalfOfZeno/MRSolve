function Fx_axle_max = differential_axle_force(Fx_L_max, Fx_R_max, diff_type, tbr)
%DIFFERENTIAL_AXLE_FORCE Total usable longitudinal force from a driven
%axle's two wheels, given each wheel's OWN peak traction capacity
%(already reflecting its individual vertical load, e.g. from
%four_corner_loads.m + tire_peak_forces.m) and the differential's torque-
%split behavior between them.
%
%   Fx_axle_max = differential_axle_force(Fx_L_max, Fx_R_max, diff_type, tbr)
%
%   Fx_L_max, Fx_R_max : peak longitudinal force [N] each wheel could
%                         individually produce at its current vertical
%                         load (NOT yet limited by the differential)
%   diff_type           : 'open' | 'locked' | 'lsd'
%   tbr                 : torque bias ratio (LSD only; ignored otherwise)
%
% WHY THIS MATTERS: a point-mass lap sim has no notion of two separate
% driven-wheel speeds, so without this function the natural assumption
% (used everywhere else that needs "how much can the driven axle push")
% is simply Fx_L_max + Fx_R_max -- implicitly an ideal, perfectly torque-
% vectored differential that always sends each wheel exactly as much
% torque as it can use. That is a fine approximation in a straight line
% (both wheels carry equal load, so it barely matters which diff a team
% runs) but it is WRONG at corner exit, where lateral load transfer means
% the inside driven wheel has much less grip than the outside one, and a
% REAL differential's ability to move torque away from the spinning
% (inside) wheel toward the gripping (outside) one is exactly what
% separates an open diff's notorious corner-exit wheelspin from a locked
% or limited-slip diff's much stronger exit. Modeling this explicitly
% turns "should we run an LSD, and how aggressive" from a guess into a
% simulated lap-time number.
%
% THEORY: an open differential is a torque-EQUALIZER by construction (the
% spider gears cannot support a torque difference between the two output
% shafts in steady state) -- so the moment the inside wheel's available
% traction is exceeded, it starts to spin, and the equalizing action caps
% BOTH wheels' torque at whatever the inside wheel can hold:
%     Fx_axle_open = 2 * min(Fx_L_max, Fx_R_max)
% A locked (spool) axle has no such equalizing constraint -- each wheel
% can be driven up to its own independent limit:
%     Fx_axle_locked = Fx_L_max + Fx_R_max
% A limited-slip differential sits in between: it can sustain a torque
% DIFFERENCE between the two output shafts, but only up to a bounded
% ratio (the torque bias ratio, TBR -- set by clutch-pack preload/ramp
% angles for a clutch-type LSD, or by the worm-gear friction geometry for
% a Torsen/helical type). The lower-grip wheel still caps at its own
% limit, but the higher-grip wheel can additionally take up to TBR times
% that amount:
%     Fx_lo = min(Fx_L_max, Fx_R_max);  Fx_hi = max(Fx_L_max, Fx_R_max);
%     Fx_axle_lsd = Fx_lo + min(Fx_hi, tbr * Fx_lo)
%     (TBR=1 reduces exactly to the open-diff case; TBR->Inf reduces to
%     the locked case -- so 'open' and 'locked' are really just the
%     tbr=1 and tbr=Inf special cases of the same LSD formula, kept as
%     separate named options because that is how teams actually talk
%     about diff choice.)
%
% SIMPLIFICATIONS: this is a static (instantaneous) torque-bias model,
% same fidelity as the diff-selection spreadsheets used across FSAE --
% it does not model preload breakaway, ramp-angle-dependent lockup under
% power vs. coast, or the extra tire scrub / understeer a locked or very
% aggressive LSD adds while actually turning (a real cost that trades off
% against the corner-exit traction gain modeled here; see
% docs/THEORY_AND_DESIGN_GUIDE.md).

switch lower(diff_type)
    case 'open'
        Fx_axle_max = 2 * min(Fx_L_max, Fx_R_max);
    case 'locked'
        Fx_axle_max = Fx_L_max + Fx_R_max;
    case 'lsd'
        if nargin < 4 || isempty(tbr), tbr = 3.0; end
        Fx_lo = min(Fx_L_max, Fx_R_max);
        Fx_hi = max(Fx_L_max, Fx_R_max);
        Fx_axle_max = Fx_lo + min(Fx_hi, tbr .* Fx_lo);
    otherwise
        error('differential_axle_force:unknownType', ...
            'Unknown diff_type ''%s'' -- expected ''open'', ''locked'', or ''lsd''.', diff_type);
end

end
