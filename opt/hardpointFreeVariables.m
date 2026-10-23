function [x0, lb, ub, fieldPaths] = hardpointFreeVariables(hp, boundMm)
%HARDPOINTFREEVARIABLES Pack every optimizable corner hardpoint (every 3-D
%   point on the linkage EXCEPT the wheel centre, per the team's own scope
%   decision for main/optimizeHardpoints.m) into one vector x, with a
%   symmetric box of +/-boundMm around each point's baseline value, and
%   return the dot-path field list needed to unpack a candidate vector
%   back into a hardpoint struct (core/applyFreeVariables.m does the
%   actual unpack).
%
%   Excluded deliberately: hp.wheel.* (explicitly out of scope - the wheel
%   centre is the fixed reference the corner articulates about, and it is
%   what vp.wheelbase/trackFront/trackRear are derived from - see
%   config/deriveVehicleGeometry.m - so excluding it keeps this a Level-2
%   corner-shape optimizer, never a Level-1 chassis-placement one), axis
%   DIRECTION fields (hp.upper.axisDir / hp.lower.axisDir / tie.rackAxisDir
%   - not points), hp.*.legSpread / legPoints (drawing/packaging-derived
%   quantities, not independent hardpoints - moving legSpread without
%   moving the axis it is derived from would be internally inconsistent),
%   hp.driveshaft.* (a driveline pickup fixed by the differential's
%   location, not a suspension corner point), and hp.compliance.* (not
%   geometry at all).
%
%   boundMm: scalar box half-width, mm (default 30 - a moderate FSAE-scale
%   range that lets the optimizer meaningfully reshape the corner without
%   wandering into a different car's geometry entirely).
if nargin < 2 || isempty(boundMm)
    boundMm = 30;
end
% boundMm may be a struct: .default for every point, .tie for the two tie-rod
% points (added 2026-09-29, Phase 3: curing bump steer needs the tie-rod
% inner point to move far more than the wishbone points - the v6 inner
% point sits ~100 mm above the wishbone plane)
tieBoundMm = boundMm;
if isstruct(boundMm)
    tieBoundMm = getfield_or(boundMm, 'tie', boundMm.default);
    boundMm = boundMm.default;
end

fieldPaths = {};
if isfield(hp, 'upper')
    fieldPaths{end+1} = 'upper.ballJoint0';
    fieldPaths{end+1} = 'upper.axisPoint';
end
if isfield(hp, 'lower')
    fieldPaths{end+1} = 'lower.ballJoint0';
    fieldPaths{end+1} = 'lower.axisPoint';
end
if isfield(hp, 'tie')
    fieldPaths{end+1} = 'tie.outer0';
    fieldPaths{end+1} = 'tie.inner0';
end
if isfield(hp, 'pushrod')
    fieldPaths{end+1} = 'pushrod.inboardOnArm';
end
if isfield(hp, 'bellcrank')
    fieldPaths{end+1} = 'bellcrank.pivot';
    fieldPaths{end+1} = 'bellcrank.pushrodArmPoint0';
    fieldPaths{end+1} = 'bellcrank.damperArmPoint0';
end
if isfield(hp, 'damper')
    fieldPaths{end+1} = 'damper.chassisPoint';
end

x0 = []; bnd = [];
for k = 1:numel(fieldPaths)
    v = getNestedField(hp, fieldPaths{k});
    x0 = [x0, v]; %#ok<AGROW>
    if startsWith(fieldPaths{k}, 'tie.'), b = tieBoundMm; else, b = boundMm; end
    bnd = [bnd, b * ones(size(v))]; %#ok<AGROW>
end
lb = x0 - bnd;
ub = x0 + bnd;
end

function v = getNestedField(s, path)
parts = strsplit(path, '.');
v = s;
for i = 1:numel(parts)
    v = v.(parts{i});
end
end
