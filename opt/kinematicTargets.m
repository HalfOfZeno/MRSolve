function T = kinematicTargets(corner, vp)
%KINEMATICTARGETS Design target bands for one corner - the SINGLE source
% used by the optimizer objective (metrics/computeCornerDesignTargets.m)
% and by the app's kinematics dashboards (viz/app/vizKinematicsDashboard.m),
% so a band can never be drawn one way and optimized another.
%
%   T = kinematicTargets('front' | 'rear')
%   T = kinematicTargets('front', vp)   maxSteerOuterMin_deg computed from the
%       car's wheelbase / track / overall width (rules/hairpinSteerNeed.m)
%       instead of the v6 constant
%   Each field is [lo hi] (a band) or a scalar target with a .tol field.
%   Sources: roll share from the FSAE_LTS lap-time sweeps re-run for this
%   chassis (Round 9e); anti-dive/squat = team decision (Round 9d); the rest
%   are standard FSAE double-wishbone heuristics (docs/kinematics_THEORY_AND_CODE_GUIDE.md).
corner = validatestring(corner, {'front', 'rear'});
T = struct();
T.camberGain_degPerMm = -0.04;  T.camberGainTol_degPerMm = 0.02;   % top-in in bump, ~half the roll angle
if strcmp(corner, 'front'), T.rcHeight_mm = [25 50]; else, T.rcHeight_mm = [50 75]; end
T.rcMigrationMax_mm = 40;                       % over the +-25 deg demo sweep
T.motionRatioAbs = [0.9 1.3];                   % |d(damper)/d(wheel)| at ride
if strcmp(corner, 'front'), T.caster_deg = [3 6]; T.kpi_deg = [4 8]; T.scrub_mm = [0 20]; T.trail_mm = [10 20];
else, T.caster_deg = [2 8]; T.kpi_deg = [0 8]; T.scrub_mm = [0 30]; end
% 8 Oct 2026: the steering bands follow the rebuilt FSAE_Suspension_Sim's
% design targets (front KPI 4-8, scrub 0-20, caster 3-6, trail 10-20 mm,
% Ackermann 50-100 %; rear KPI 0-8, scrub 0-30). Scrub is signed per SAE
% (+ = kingpin ground point inboard of the contact patch).
T.rollShareFront_pct = [54 58];                 % LTS-derived for WB1535/1220/1180
if strcmp(corner, 'front'), T.anti_pct = [20 30]; T.antiName = 'anti-dive'; ...
else, T.anti_pct = [15 25]; T.antiName = 'anti-squat'; end
T.bumpSteerMax_degPerMm = 0.02;                 % |toe change| per mm of travel, typical FSAE aim (scored since Phase 3)
T.maxSteerOuterMin_deg = 21.5;                  % front: OUTER-wheel steer needed at full lock for the 9 m OD hairpin (D.11.1.1.d), v6: 20.5 + 1 deg slip margin
if nargin > 1 && ~isempty(vp) && all(isfield(vp, {'wheelbase', 'trackFront', 'overallWidthMm'}))
    T.maxSteerOuterMin_deg = hairpinSteerNeed(vp.wheelbase, vp.trackFront, vp.overallWidthMm);
end
T.ackermannPct_fullLock = [50 100];             % front: percent Ackermann at full lock (inner vs outer wheel); keeps the steer-authority term from buying outer angle with anti-Ackermann
T.usableTravelMin_mm = 50;                      % V.3.1.1
end
