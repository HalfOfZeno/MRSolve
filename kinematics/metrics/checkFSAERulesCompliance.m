function report = checkFSAERulesCompliance(vp, sweepF, sweepR, pkgF)
%CHECKFSAERULESCOMPLIANCE Cross-checks a handful of FSAE Rules (2027,
%   verified word-for-word against Formula SAE Rules 2027 V1.0, 1 Sept 2026
%   - see the project's Google Drive FSAE_Rules_2027_V1.pdf, FSAE > 01
%   Rules & Compliance) that this kinematics model can actually evaluate
%   numerically. This is NOT a full rules audit - most of the rulebook
%   concerns things this tool doesn't model at all (fasteners, driver
%   ergonomics, aerodynamic-device envelopes, the actual chassis
%   structure, etc.) - it only checks the small subset that follows
%   directly from suspension geometry and travel, so a "PASS" here means
%   "not disqualified on THIS basis", not "fully compliant with the
%   rules".
%
%   Rules checked (quoting the V1.0 rulebook section numbers):
%     V.1.2   Wheelbase >= 1525 mm
%     V.1.3.2 Smaller track >= 75% of the larger track
%     V.3.1.1 Usable minimum wheel travel of 50 mm (front AND rear), with
%             a driver seated - the wheel travel from ride height until the
%             damper runs out of stroke in bump and in droop
%             (metrics/computeShockStrokeUsage.m, using vp.shockStrokeMax
%             and the placeholder vp.shockRideHeightCompressionFrac)
%
%   Geometry: vp.wheelbase / vp.trackFront / vp.trackRear are DERIVED from
%   the hardpoints (config/deriveVehicleGeometry.m) since 2026-09-24, so
%   V.1.2 / V.1.3.2 are checked on the geometry this project actually
%   solves. FIX (2026-09-24, solver code review finding S5): V.1.2 used a
%   1535 mm placeholder the hardpoints never had (they give 1520 mm), and
%   V.3.1.1 used the whole +-25 deg demo-sweep range (~257 mm) as "usable
%   travel", so it could never fail.
%
%     V.3.1.1 "fully operational suspension with shock absorbers": each
%             damper must COMPRESS in bump (motion ratio < 0 at ride)
%     V.1.4.2 Lower Side Impact Structure <= 90 mm above ground (should be
%             <= 75 mm), on the chassis INPUT vp.chassisLowerSISHeightMm
%             (placeholder; this tool has no chassis structure model).
%
%   Note on V.1.4.2: an earlier version of this function reported the
%             suspension LINKAGE's lowest point against this rule number, but that
%             was wrong in both substance AND direction: V.1.4.2 requires
%             the side-impact structure to be LOW (a MAXIMUM distance to
%             ground), whereas that check tested pkgF.lowestZ >= threshold
%             - a MINIMUM ground clearance, which is the opposite physical
%             concern (a ground-strike/packaging risk for the suspension
%             hardware, not chassis side-impact compliance). It is still
%             reported below as useful engineering information, just no
%             longer mislabeled as a V.1.4.2 pass/fail.
report = struct('name', {}, 'rule', {}, 'value', {}, 'limit', {}, 'pass', {}, 'note', {});

report(end+1) = mkRow('Wheelbase', 'V.1.2', vp.wheelbase, 1525, vp.wheelbase >= 1525, 'mm, must be >=');

trackRatio = 100 * min(vp.trackFront, vp.trackRear) / max(vp.trackFront, vp.trackRear);
report(end+1) = mkRow('Track ratio (smaller/larger)', 'V.1.3.2', trackRatio, 75, trackRatio >= 75, '%, must be >=');

shockF = computeShockStrokeUsage(sweepF.damperLength, vp.shockStrokeMax, sweepF.wheelTravel, vp);
usableTravelF = shockF.usableTotalMm;
report(end+1) = mkRow('Front usable wheel travel (stroke-limited)', 'V.3.1.1', usableTravelF, 50, usableTravelF >= 50, 'mm, must be >=');

shockR = computeShockStrokeUsage(sweepR.damperLength, vp.shockStrokeMax, sweepR.wheelTravel, vp);
usableTravelR = shockR.usableTotalMm;
report(end+1) = mkRow('Rear usable wheel travel (stroke-limited)', 'V.3.1.1', usableTravelR, 50, usableTravelR >= 50, 'mm, must be >=');

% V.3.1.1 also requires a "fully operational suspension system with shock
% absorbers": a coil-over spring/damper is a COMPRESSION element, so it
% must shorten in bump to hold the car up. The motion ratio here is
% d(damper length)/d(wheel travel), so it must be NEGATIVE at ride height.
% Added 2026-09-24 (independent review R1-S2): the placeholder bellcranks
% extend the damper in bump and the code used to accept that silently
% (MR^2 made the wheel rate look normal).
[mrF, okF] = damperDirection(sweepF);
report(end+1) = mkRow('Front damper compresses in bump (dL_damper/dz_wheel at ride; engineering reading of "fully operational suspension")', 'V.3.1.1', mrF, 0, okF, 'must be <');
[mrR, okR] = damperDirection(sweepR);
report(end+1) = mkRow('Rear damper compresses in bump (dL_damper/dz_wheel at ride; engineering reading of "fully operational suspension")', 'V.3.1.1', mrR, 0, okR, 'must be <');

% V.1.4.2: the Lower Side Impact Structure's lowest point must be <= 90 mm
% above the ground (should be <= 75 mm). Checked on the chassis design
% input vp.chassisLowerSISHeightMm (a placeholder until chassis CAD exists).
if isfield(vp, 'chassisLowerSISHeightMm') && ~isempty(vp.chassisLowerSISHeightMm)
    report(end+1) = mkRow('Lower Side Impact Structure height above ground (chassis input)', 'V.1.4.2', ...
        vp.chassisLowerSISHeightMm, 90, vp.chassisLowerSISHeightMm <= 90, 'mm, must be <= (should be <= 75)');
end

report(end+1) = mkRow('Lowest suspension-linkage point (ground-strike/packaging check for the LINKAGE itself - NOT a V.1.4.2 compliance check, see header)', ...
    'N/A (informational only)', pkgF.lowestZ, 25, pkgF.lowestZ >= 25, 'mm above the (moving) ground, informal target >=');
end

function [mr, ok] = damperDirection(sweep)
% motion ratio d(damper length)/d(wheel travel) at the step nearest ride
% height (wheel travel 0); NaN (and not ok) if no damper data
if ~isfield(sweep, 'motionRatio') || all(isnan(sweep.motionRatio))
    mr = NaN; ok = false; return
end
wt = sweep.wheelTravel; wt(isnan(sweep.motionRatio)) = NaN;
[~, k] = min(abs(wt));
mr = sweep.motionRatio(k);
ok = mr < 0;
end

function row = mkRow(name, rule, value, limit, pass, note)
row.name = name; row.rule = rule; row.value = value; row.limit = limit;
row.pass = pass; row.note = note;
end
