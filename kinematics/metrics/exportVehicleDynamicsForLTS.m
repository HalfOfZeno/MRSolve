function pkg = exportVehicleDynamicsForLTS(hpF, hpR, vp, outCsvPath, sweepF, sweepR)
%EXPORTVEHICLEDYNAMICSFORLTS Package this project's real kinematics outputs
%   into the exact inputs the separate FSAE_LTS lap-time simulator's
%   sim/roll_stiffness_from_springs.m needs to compute a REAL LLTD_front
%   (front/rear roll-stiffness split), instead of that project's current
%   0.50 placeholder. See claude/FSAE_LTS_status.md's "Real Ohlins TTX25
%   MkII / Cane Creek suspension spring data" section (2026-09-22), which
%   explicitly names THIS project as the source of the real per-corner
%   motion-ratio/spring data that helper is waiting on -
%   "Suspension-kinematics camber-loss coupling" is LTS's own not-yet-
%   started roadmap item. This function is the connector, not a duplicate
%   lap simulator or tyre model: LTS already owns the tire model, GGV
%   envelope, differential model, and lap-time solving (confirmed by
%   reading claude/FSAE_LTS_status.md before building anything here, to
%   avoid duplicating work that already exists); this project owns the
%   real suspension geometry that feeds it.
%
%   Computes, at RIDE HEIGHT (thetaL=0) for both axles:
%     - motion ratio (front/rear) - direct input to LTS's
%       roll_stiffness_from_springs(springRateFront, springRateRear,
%       motionRatioFront, motionRatioRear, trackFront, trackRear, arbF, arbR)
%     - wheel rate, roll stiffness (Kphi), and the resulting front
%       roll-stiffness percentage - i.e. LLTD_front itself, computed by
%       THIS project's own already-validated pipeline
%       (metrics/computeWheelRate.m, metrics/computeRollStiffness.m), as a
%       direct cross-check against whatever LTS's own helper computes from
%       the exported motion ratios - the two should agree, since they are
%       the same textbook formula (Kphi = 0.5*track^2*wheelRate), computed
%       twice independently in two separate codebases.
%     - camber-vs-wheel-travel and toe(bump-steer)-vs-wheel-travel curves,
%       front and rear, across the same +-25 deg sweep used throughout
%       this project - not yet consumed by LTS (its tyre model has a STATIC
%       camber term only, no camber gain with travel/roll), exported so a
%       camber-gain coupling has real data ready when it is built.
%
%   UNITS (CORRECTED 2026-09-24, independent review R1-S5): this project
%   works in N/mm and N*m/deg; LTS's roll_stiffness_from_springs takes
%   spring rates in lb/in and ARB roll rates in N*m/rad, and its motion
%   ratio is spring travel / wheel travel (a MAGNITUDE; the sign here is
%   negative for a damper that compresses in bump). Fields ending in _lbin,
%   _Nm_per_rad and motionRatio*Abs are ready to pass straight in; the
%   old *Npm field names (which actually held N/mm) are gone. Sign
%   conventions: this project's ayG > 0 is a RIGHT-hand turn (left side
%   outer), FSAE_LTS's ay > 0 is a LEFT-hand turn; only magnitudes and
%   ratios cross this hand-off, so the difference does not matter here. The easiest
%   hand-off is FSAE_LTS vehicle/import_susp_sim_export.m, which reads the
%   summary CSV and returns build_vehicle overrides.
%
%   Inputs (all optional, default to this project's current hardpoints):
%     hpF, hpR   - frontHardpoints()/rearHardpoints() structs
%     vp         - vehicleParams() struct
%     sweepF, sweepR - optional precomputed runCornerSweep results (same
%                  hardpoints, -25..25 deg) to reuse instead of re-solving
%     outCsvPath - if provided (nonempty char), writes two CSV files:
%       [outCsvPath '_summary.csv'] (one row of scalars, ready to hand to
%       whoever next edits FSAE_LTS/vehicle/vehicle_params_default.m) and
%       [outCsvPath '_curves.csv'] (wheelTravelMmFront, camberDegFront,
%       toeDegFront, wheelTravelMmRear, camberDegRear, toeDegRear - one row
%       per swept step, for the not-yet-built camber-loss coupling).
%
%   IMPORTANT CAVEAT (do not silently trust this beyond what it is): every
%   number here is only as good as THIS project's own hardpoints, several
%   of which are still PLACEHOLDER (pushrod/bellcrank/wheel geometry - see
%   ASSUMPTIONS.md). Re-run and re-export once those are replaced with
%   real CAD data; this function computes cleanly either way, it does not
%   check which inputs are placeholders - that check belongs to whoever
%   reads pkg.sourceNote and this project's own README/ASSUMPTIONS.md
%   before trusting the exported numbers for a real LTS run.
if nargin < 1 || isempty(hpF), hpF = frontHardpoints(); end
if nargin < 2 || isempty(hpR), hpR = rearHardpoints(); end
if nargin < 3 || isempty(vp),  vp  = vehicleParams();  end
if nargin < 4, outCsvPath = ''; end

if nargin < 6 || isempty(sweepF) || isempty(sweepR)
    % (optional sweepF/sweepR: pass the caller's own -25..25 deg, 101-step
    % sweeps of the SAME hardpoints to avoid recomputing them)
    thetaVec = linspace(-25, 25, 101);
    sweepF = runCornerSweep(hpF, deriveCornerGeometry(hpF), thetaVec, 0);
    sweepR = runCornerSweep(hpR, deriveCornerGeometry(hpR), thetaVec, 0);
end
iRideF = findClosestIndex(sweepF.thetaL, 0);
iRideR = findClosestIndex(sweepR.thetaL, 0);

motionRatioFront = sweepF.motionRatio(iRideF);
motionRatioRear  = sweepR.motionRatio(iRideR);
installRatioFront = motionRatioFront^2;
installRatioRear  = motionRatioRear^2;
wheelRateFront = computeWheelRate(vp.springRateFront, installRatioFront);
wheelRateRear  = computeWheelRate(vp.springRateRear,  installRatioRear);
[KphiFront, KphiRear, pctFront] = computeRollStiffness(vp, wheelRateFront, wheelRateRear);

% Ride-height roll-centre heights (paired construction) - FSAE_LTS's
% tires/four_corner_loads.m takes these as roll_center_height_front_m /
% _rear_m and then uses LLTD_front ONLY for the elastic (spring/ARB) part
% of the transfer, which is exactly what pctFront below is. Exporting the
% stiffness split without the roll centres (the pre-2026-09-24 behaviour,
% finding S9) left LTS treating all transfer as elastic about ground-level
% roll centres.
rollF0 = runRollSweep(hpF, linspace(-2, 2, 9), 0);   % ride height +-2 deg: RC at ride, roll camber
rollR0 = runRollSweep(hpR, linspace(-2, 2, 9), 0);
iF0 = findClosestIndex(rollF0.theta, 0);  iR0 = findClosestIndex(rollR0.theta, 0);

pkg = struct();
pkg.motionRatioFront = motionRatioFront;
pkg.motionRatioRear  = motionRatioRear;
pkg.motionRatioFrontAbs = abs(motionRatioFront);   % LTS convention (spring/wheel travel magnitude)
pkg.motionRatioRearAbs  = abs(motionRatioRear);
NPMM_PER_LBIN = 0.1751268;                           % 1 lbf/in = 0.1751268 N/mm
pkg.springRateFrontNpmm = vp.springRateFront;
pkg.springRateRearNpmm  = vp.springRateRear;
pkg.springRateFront_lbin = vp.springRateFront / NPMM_PER_LBIN;   % LTS input units
pkg.springRateRear_lbin  = vp.springRateRear  / NPMM_PER_LBIN;
pkg.trackFrontMm = vp.trackFront;
pkg.trackRearMm  = vp.trackRear;
pkg.arbStiffnessFrontNmPerDeg = vp.arbStiffnessFront;
pkg.arbStiffnessRearNmPerDeg  = vp.arbStiffnessRear;
pkg.arbStiffnessFront_Nm_per_rad = vp.arbStiffnessFront * 180/pi;   % LTS input units
pkg.arbStiffnessRear_Nm_per_rad  = vp.arbStiffnessRear  * 180/pi;
pkg.wheelRateFrontNpmm = wheelRateFront;
pkg.wheelRateRearNpmm  = wheelRateRear;
pkg.KphiFrontNmPerDeg = KphiFront;
pkg.KphiRearNmPerDeg  = KphiRear;
pkg.pctRollStiffnessFront = pctFront;
pkg.LLTD_front = pctFront / 100;   % LTS's own field name/units (0-1 fraction) -
                                   % the ELASTIC (roll-stiffness) split; pair it with
                                   % the roll-centre heights below
pkg.rcHeightFrontMm = rollF0.rcHeight(iF0);
pkg.rcHeightRearMm  = rollR0.rcHeight(iR0);
% camber in roll (review R3-S2): outer-wheel camber-to-ground change per
% degree of body roll (1 = wheel rigid to the body), and the roll gradient
% of this project's spring/ARB model -- FSAE_LTS uses both for the
% per-wheel camber of its tyre model
pkg.roll_camber_coeff_front = rollF0.rollCamberCoeff;
pkg.roll_camber_coeff_rear  = rollR0.rollCamberCoeff;
pkg.roll_steer_front_deg_per_deg = rollF0.rollSteerDegPerDeg;
pkg.roll_steer_rear_deg_per_deg  = rollR0.rollSteerDegPerDeg;
lt1 = computeLoadTransfer(vp, pkg.rcHeightFrontMm, pkg.rcHeightRearMm, KphiFront, KphiRear, 1.0);
pkg.roll_gradient_deg_per_g = lt1.rollAngleDeg;
% validity (review R3-S6): a damper that EXTENDS in bump (motion ratio
% d(damper)/d(wheel) > 0) cannot support the car; the stiffness numbers
% built on it (LLTD_front, roll gradient) are then not meaningful
pkg.motionRatioValid = motionRatioFront < 0 && motionRatioRear < 0;
if ~pkg.motionRatioValid
    warning('exportVehicleDynamicsForLTS:damperDirection', ...
        ['Damper extends in bump (motion ratio front %+.3f, rear %+.3f) -- the exported LLTD_front and ', ...
         'roll_gradient_deg_per_g are NOT valid until the bellcrank/pushrod geometry is fixed (V.3.1.1 check fails).'], ...
        motionRatioFront, motionRatioRear);
end
pkg.roll_center_height_front_m = pkg.rcHeightFrontMm / 1000;   % LTS field names/units
pkg.roll_center_height_rear_m  = pkg.rcHeightRearMm  / 1000;
pkg.wheelbaseMm = vp.wheelbase;                                % derived from hardpoints
pkg.wheelbase_m = vp.wheelbase / 1000;
pkg.track_front_m = vp.trackFront / 1000;
pkg.track_rear_m  = vp.trackRear  / 1000;
% camberDeg*/toeDeg* below use the per-side sign convention of
% metrics/computeCamberToe.m (camber < 0 = top inboard, toe > 0 = toe-out)
pkg.wheelTravelMmFront = sweepF.wheelTravel;
pkg.camberDegFront = sweepF.camberDeg;
pkg.toeDegFront     = sweepF.toeDeg;
pkg.wheelTravelMmRear = sweepR.wheelTravel;
pkg.camberDegRear  = sweepR.camberDeg;
pkg.toeDegRear      = sweepR.toeDeg;
pkg.sourceNote = ['Generated by FSAE_Suspension_Sim/metrics/exportVehicleDynamicsForLTS.m - ' ...
    'see that function''s header for exactly what each field means and its caveats. ' ...
    'Several source hardpoints (pushrod/bellcrank/wheel) may still be PLACEHOLDER - see ASSUMPTIONS.md.'];

if ~isempty(outCsvPath)
    names = {'motionRatioFront','motionRatioRear','motionRatioFrontAbs','motionRatioRearAbs', ...
        'springRateFrontNpmm','springRateRearNpmm','springRateFront_lbin','springRateRear_lbin', ...
        'trackFrontMm','trackRearMm','arbStiffnessFrontNmPerDeg','arbStiffnessRearNmPerDeg', ...
        'arbStiffnessFront_Nm_per_rad','arbStiffnessRear_Nm_per_rad', ...
        'wheelRateFrontNpmm','wheelRateRearNpmm','KphiFrontNmPerDeg','KphiRearNmPerDeg', ...
        'pctRollStiffnessFront','LLTD_front','rcHeightFrontMm','rcHeightRearMm', ...
        'roll_center_height_front_m','roll_center_height_rear_m', ...
        'wheelbaseMm','wheelbase_m','track_front_m','track_rear_m', ...
        'roll_camber_coeff_front','roll_camber_coeff_rear', ...
        'roll_steer_front_deg_per_deg','roll_steer_rear_deg_per_deg', ...
        'roll_gradient_deg_per_g','motionRatioValid'};
    vals = cellfun(@(n) double(pkg.(n)), names);
    summaryTable = array2table(vals, 'VariableNames', names);
    writetable(summaryTable, [outCsvPath '_summary.csv']);

    curvesTable = table(pkg.wheelTravelMmFront(:), pkg.camberDegFront(:), pkg.toeDegFront(:), ...
        pkg.wheelTravelMmRear(:), pkg.camberDegRear(:), pkg.toeDegRear(:), ...
        'VariableNames', {'wheelTravelMmFront','camberDegFront','toeDegFront', ...
        'wheelTravelMmRear','camberDegRear','toeDegRear'});
    writetable(curvesTable, [outCsvPath '_curves.csv']);
    pkg.summaryCsvPath = [outCsvPath '_summary.csv'];
    pkg.curvesCsvPath  = [outCsvPath '_curves.csv'];
end
end
