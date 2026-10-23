function [hpFOut, hpROut, vpOut, label] = makeChassisCandidate(hpFBase, hpRBase, vpBase, deltas)
%MAKECHASSISCANDIDATE Build one candidate chassis-geometry variant from a
%   baseline (front-left/rear-left hardpoints + vehicleParams), for use
%   with main/compareChassisCandidates.m.
%
%   deltas is a struct, ALL fields optional (default 0 / unchanged):
%     .label              - string, for reporting (default 'candidate')
%     .wheelbaseDeltaMm    - shifts the REAR corner rigidly in +X (rearward,
%                            this project's convention) by this amount, and
%                            updates vp.wheelbase to match, so the two stay
%                            internally consistent (ASSUMED-CHASSIS-4)
%     .trackFrontDeltaMm   - shifts the front corner rigidly in +Y
%                            (outboard) by HALF this amount (mirrored to
%                            the right side automatically -> full track
%                            changes by the stated amount)
%     .trackRearDeltaMm    - same, rear corner
%     .cgHeightDeltaMm     - added directly to vp.cgHeight
%     .totalMassDeltaKg    - added directly to vp.totalMass
%
%   Everything else (the corner's own internal suspension linkage design -
%   motion ratios, bellcrank ratios, pushrod/tie-rod geometry RELATIVE to
%   its own ball joints) is carried over UNCHANGED from the baseline
%   corner, because core/translateHardpointsRigid.m's rigid translation is
%   kinematically EXACT for that (see its header) - the assumption being
%   made here (ASSUMED-CHASSIS-4) is a MODELLING one, not a numerical one:
%   "the same suspension hardware, simply relocated with the chassis, not
%   redesigned for the new position". That is a reasonable first-order way
%   to compare wheelbase/track/CG trade-offs early in a chassis design, but
%   it is NOT a substitute for re-deriving pickup points once a real
%   chassis rail position is actually chosen (a real chassis constrains
%   where inboard pivots CAN physically attach, which this does not model).
if nargin < 4 || isempty(deltas)
    deltas = struct();
end

label = getOr(deltas, 'label', 'candidate');
wbD   = getOr(deltas, 'wheelbaseDeltaMm', 0);
tfD   = getOr(deltas, 'trackFrontDeltaMm', 0);
trD   = getOr(deltas, 'trackRearDeltaMm', 0);
cgD   = getOr(deltas, 'cgHeightDeltaMm', 0);
massD = getOr(deltas, 'totalMassDeltaKg', 0);

hpFOut = translateHardpointsRigid(hpFBase, 0, tfD/2, 0);
hpROut = translateHardpointsRigid(hpRBase, wbD, trD/2, 0);
% The diff output (halfshaft inboard joint) sits on the car's centreline
% structure: it moves with the rear axle (wheelbase) but NOT outward with
% the rear track - keep its lateral position (fixed 2026-09-24, finding S12).
if isfield(hpROut, 'driveshaft') && isfield(hpRBase, 'driveshaft')
    hpROut.driveshaft.inboardPoint(2) = hpRBase.driveshaft.inboardPoint(2);
end

vpOut = vpBase;
vpOut.wheelbase  = vpBase.wheelbase + wbD;
vpOut.trackFront = vpBase.trackFront + tfD;
vpOut.trackRear  = vpBase.trackRear + trD;
vpOut.cgHeight   = vpBase.cgHeight + cgD;
vpOut.totalMass  = vpBase.totalMass + massD;
end

function v = getOr(s, field, default)
if isfield(s, field) && ~isempty(s.(field))
    v = s.(field);
else
    v = default;
end
end
