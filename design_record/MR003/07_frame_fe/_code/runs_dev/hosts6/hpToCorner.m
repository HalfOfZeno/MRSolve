function c = hpToCorner(hp, rp, axle)
%HPTOCORNER The suite's hardpoint struct -> the ranked optimizer's corner
% struct: each wishbone as its ball joint (bj) and two inboard mounts (mf =
% front, mr = rear, on the pivot axis, ordered by X), tie rod outer / inner,
% wheel centre + spin axis, and the actuation (pushrod outer end on the
% lower arm, rocker pivot axis as two points, rocker pushrod / damper points,
% damper chassis end) when the hardpoints carry one. cornerToHp inverts it.
if nargin < 3 || isempty(axle), axle = getfield_or(hp, 'corner', 'front'); end
c.axle = axle;
cam = hp.wheel.staticCamber0;
c.wheel = struct('center', hp.wheel.center0(:)', 'spin', [0, cosd(cam), -sind(cam)], ...
    'radius', hp.wheel.staticRadius, 'width', hp.wheel.width, 'rimRadius', getfield_or(hp.wheel, 'rimRadius', rp.rimRadius));
c.upper = arm(hp.upper);
c.lower = arm(hp.lower);
c.tie = struct('outer', hp.tie.outer0(:)', 'inner', hp.tie.inner0(:)');
if isfield(hp, 'pushrod') && isfield(hp, 'bellcrank') && isfield(hp, 'damper')
    u = hp.bellcrank.axisDir(:)' / norm(hp.bellcrank.axisDir);
    piv = hp.bellcrank.pivot(:)';
    c.pushrod = struct('outer', hp.pushrod.inboardOnArm(:)');
    c.pushrod.arm = getfield_or(hp.pushrod, 'attachedTo', 'lower');   % 17 Nov 2026: 'upper' = pullrod (solveCornerR)
    hs = getfield_or(hp.bellcrank, 'halfSpan', 20); c.rocker = struct('p1', piv - hs * u, 'p2', piv + hs * u, 'pushrod', hp.bellcrank.pushrodArmPoint0(:)', 'damper', hp.bellcrank.damperArmPoint0(:)');
    c.damper = struct('chassis', hp.damper.chassisPoint(:)');
end
end

function a = arm(w)
% the mounts must lie ON the kinematic pivot axis (axisPoint / axisDir is
% what the suite's solver rotates about); the v6 rear lower legPoints are a
% drawing placeholder 50 mm off that line, so each leg keeps its X station
% and is placed on the axis (projected onto it for a near-lateral axis)
P = wishboneLegPoints(w);
u = w.axisDir(:)' / norm(w.axisDir); ap = w.axisPoint(:)';
if abs(u(1)) > 0.3
    t = (P(:, 1) - ap(1)) / u(1);
else
    t = (P - ap) * u';
end
P = ap + t .* u;
if P(1, 1) > P(2, 1), P = P([2 1], :); end
a = struct('bj', w.ballJoint0(:)', 'mf', P(1, :), 'mr', P(2, :));
end

