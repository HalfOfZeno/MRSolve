function hpOut = translateHardpointsRigid(hp, dX, dY, dZ)
%TRANSLATEHARDPOINTSRIGID Return a copy of hp with every POINT field shifted
%   by (dX,dY,dZ) mm - direction/axis fields (unit vectors, e.g. axisDir,
%   rackAxisDir) and scalar fields (radii, spreads, compliance coefficients,
%   etc.) are left untouched, since a rigid translation doesn't change them.
%
%   WHAT IS EXACT AND WHAT IS NOT: every CORNER-level metric (camber gain,
%   bump steer, caster/KPI, scrub, trail, motion ratio, ...) depends only
%   on the RELATIVE positions of the corner's own hardpoints, so it is
%   unchanged by a rigid translation. VEHICLE-level metrics that reference
%   the car's centreline are not: the roll centre is where the corner's
%   instant-centre line crosses the centreline (or the other side's line),
%   so a lateral (Y) shift changes it -- as it physically would, a wider
%   track with the same arms moves the roll centre (e.g. +20 mm Y: 37.8 ->
%   39.1 mm). Likewise wheelbase/track themselves, and anything built from
%   them. CORRECTED 2026-09-24 (independent review R1-S6): this used to
%   claim every metric, roll centre included, was unchanged. This is what lets
%   config/makeChassisCandidate.m relocate a whole corner's design to a new
%   wheelbase/track/CG combination while reusing the exact same internal
%   suspension linkage design (motion ratios, bellcrank ratios, etc.)
%   unchanged.
%
%   Used by config/makeChassisCandidate.m for chassis-design-candidate
%   comparison (see main/compareChassisCandidates.m). fieldPath convention
%   matches core/perturbHardpointField.m's dot-separated point naming.
hpOut = hp;
d = [dX, dY, dZ];

pointPaths = {'upper.ballJoint0', 'upper.axisPoint', 'lower.ballJoint0', 'lower.axisPoint', ...
    'tie.outer0', 'tie.inner0', 'wheel.center0', 'pushrod.inboardOnArm', ...
    'bellcrank.pivot', 'bellcrank.pushrodArmPoint0', 'bellcrank.damperArmPoint0', ...
    'damper.chassisPoint', 'driveshaft.inboardPoint', 'upper.legPoints', 'lower.legPoints'};

for k = 1:numel(pointPaths)
    parts = strsplit(pointPaths{k}, '.');
    if isfield(hpOut, parts{1}) && isfield(hpOut.(parts{1}), parts{2})
        hpOut.(parts{1}).(parts{2}) = hpOut.(parts{1}).(parts{2}) + d;   % row-wise for legPoints (2x3)
    end
end
end
