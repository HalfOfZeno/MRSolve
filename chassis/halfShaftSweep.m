function hs = halfShaftSweep(car, B, S, cv)
%HALFSHAFTSWEEP Rear half-shaft articulation and plunge over the wheel travel (15 Nov 2026, Step 6): the inboard joint
% at the diff output flange (frame stations S: S.diff.x / .z, flanges at +-B.diff.half), the outboard joint at the
% rear wheel centre (X = S.L, the rear axle; Y and Z from car.geometry.hpRear.wheel.center0, else half the rear track and
% the wheel radius), the wheel centre swept in pure heave over cv.travel_mm.
%
%   hs = halfShaftSweep(car, B, S, cv)
%   cv  .articulationMax_deg .plungeMax_mm .travel_mm [rebound jounce] (stageLayoutMass>cvLimits gives the defaults)
%   hs  .inboard_mm .outboardStatic_mm .travel_mm .articulation_deg .plunge_mm (1 x n) .planAngle_deg
%       .elevationStatic_deg .maxArticulation_deg .plungeRange_mm .length_mm .engineClear_mm .diffBehindAxle_mm
%       .cvLimits .g (2 x 1: maxArticulation - limit, max|plunge| - limit; <= 0 feasible) .staleHardpoint (text)
%
% Articulation = the angle between the shaft and the diff output axis (car Y) - what the inboard CV sees; the
% outboard joint (shaft vs the cambered spin axis) and body roll need the corner kinematics (Step 7), which replace the
% pure-heave sweep with every solved pose. Why heave matters even at fixed plan angle: the elevation angle grows with
% travel / shaft length (25 mm on a 455 mm shaft ~ 3.1 deg) and adds to the plan angle (combined: acos(cos p cos e)).
yW = 500 * car.geometry.trackRear_m; zW = 1000 * car.geometry.wheelRadius_m;
if isfield(car.geometry, 'hpRear') && isfield(car.geometry.hpRear, 'wheel')
    w = car.geometry.hpRear.wheel.center0; yW = abs(w(2)); zW = w(3);
end
pIn = [S.diff.x, B.diff.half, S.diff.z];
t = linspace(cv.travel_mm(1), cv.travel_mm(2), 21);
v = [S.L - pIn(1) + 0 * t; (yW - pIn(2)) + 0 * t; zW + t - pIn(3)];
len = sqrt(sum(v .^ 2, 1)); [~, i0] = min(abs(t));
art = acosd(abs(v(2, :)) ./ len);
pl = len - len(i0);
hs = struct('inboard_mm', pIn, 'outboardStatic_mm', [S.L, yW, zW], 'travel_mm', t, ...
    'planAngle_deg', atand(abs(v(1, i0)) / abs(v(2, i0))), 'elevationStatic_deg', atand(v(3, i0) / abs(v(2, i0))), ...
    'articulation_deg', art, 'plunge_mm', pl, 'maxArticulation_deg', max(art), ...
    'plungeRange_mm', [min(pl), max(pl)], 'length_mm', len(i0), ...
    'engineClear_mm', S.halfShaft.engineClear, 'diffBehindAxle_mm', S.diff.x - S.L, 'cvLimits', cv, ...
    'g', [max(art) - cv.articulationMax_deg; max(abs(pl)) - cv.plungeMax_mm], 'staleHardpoint', '');
% 16 Nov 2026: build tolerance of the two joint mounts (cv.toleranceMount_mm, ISO 13920 class B: stageLayoutMass>cvLimits)
% - the angle check carries atan(tol / L), the plunge check the length tolerance itself
tm = 0; if isfield(cv, 'toleranceMount_mm'), tm = cv.toleranceMount_mm; end
hs.angleTolerance_deg = atand(tm / len(i0)); hs.lengthTolerance_mm = tm;
hs.g = hs.g + [hs.angleTolerance_deg; tm];
if isfield(car.geometry, 'hpRear') && isfield(car.geometry.hpRear, 'driveshaft') && ...
        norm(car.geometry.hpRear.driveshaft.inboardPoint([1 3]) - pIn([1 3])) > 1
    hs.staleHardpoint = sprintf(['hpRear.driveshaft.inboardPoint %s is a stale placeholder (user, 15 Nov 2026: the CAD ' ...
        'diff row is the diff position); the corner stage (Step 7) derives it from the diff placement'], ...
        mat2str(car.geometry.hpRear.driveshaft.inboardPoint, 5));
end
end
