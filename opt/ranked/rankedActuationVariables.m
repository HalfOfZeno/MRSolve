function [x, lb, ub, unpack] = rankedActuationVariables(c, rp)
%RANKEDACTUATIONVARIABLES Pack the pushrod, rocker and damper hardpoints
% (18 coordinates) with bounds; unpack(x) -> corner. The pushrod picks up on
% the lower wishbone near the ball joint; rocker and damper sit inside the
% frame. A corner without an actuation gets a generic one to start from.
names = {'pushrod','outer'; 'rocker','p1'; 'rocker','p2'; 'rocker','pushrod'; 'rocker','damper'; 'damper','chassis'};
wc = c.wheel.center;
bj = c.lower.bj;
inboard = [wc(1) - 300, wc(1) + 300; 30, rp.chassisHalfWidth - 20; rp.sisFloorHeight, 600];
% the team's packaging box for the rocker / damper (25 Oct 2026):
% car.chassis.actuationBoxFront_mm / actuationBoxRear_mm = [xmin xmax; ymin ymax;
% zmin zmax] in the car frame (mm); rows left empty keep the default above
ab = getfield_or(rp, 'actuationBox', []);
if isequal(size(ab), [3 2]), for r = 1:3, if all(isfinite(ab(r, :))), inboard(r, :) = ab(r, :); end, end, end
B = [bj(1) + [-60 60]; bj(2) + [-120 -10]; bj(3) + [-10 60]; repmat(inboard, 5, 1)];
% per-point Z bands (4 Nov 2026, MR003 v2): rp.actuationPointZ.pivot (rocker p1 / p2) and .damperChassis = [zmin zmax],
% the bracket reach from the lateral each one is welded to (car.chassis.actuationPointZFront_mm / ...Rear_mm)
pz = getfield_or(rp, 'actuationPointZ', []);
if isstruct(pz)
    if isfield(pz, 'pivot') && all(isfinite(pz.pivot)), B([6 9], :) = repmat(pz.pivot(:).', 2, 1); end
    if isfield(pz, 'damperChassis') && all(isfinite(pz.damperChassis)), B(18, :) = pz.damperChassis(:).'; end
end
lb = B(:,1).';
ub = B(:,2).';
if ~isfield(c, 'rocker')
    cc = [wc(1), rp.chassisHalfWidth - 60, 380];
    c.pushrod.outer = bj + [0 -40 25];
    c.rocker = struct('p1', cc - [20 0 0], 'p2', cc + [20 0 0], 'pushrod', cc + [0 40 40], 'damper', cc + [0 -30 50]);
    c.damper.chassis = c.rocker.damper - [0, rp.damperLengthExtended - rp.damperRideFraction*rp.damperStroke, 0];
    c.damper.chassis(2) = max(c.damper.chassis(2), 30);
end
x = zeros(1, 18);
for k = 1:6
    x(3*k-2:3*k) = c.(names{k,1}).(names{k,2});
end
x = min(max(x, lb), ub);
unpack = @(v) place(c, names, v);
end

function c = place(c, names, v)
for k = 1:6
    c.(names{k,1}).(names{k,2}) = v(3*k-2:3*k);
end
end
