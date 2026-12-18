function [x, lb, ub, unpack] = rankedActuationVariables(c, rp)
%RANKEDACTUATIONVARIABLES Pack the pushrod, rocker and damper hardpoints
% (18 coordinates) with bounds; unpack(x) -> corner. The pushrod picks up on
% the lower wishbone near the ball joint; rocker and damper sit inside the
% frame. A corner without an actuation gets a generic one to start from.
names = {'pushrod','outer'; 'rocker','p1'; 'rocker','p2'; 'rocker','pushrod'; 'rocker','damper'; 'damper','chassis'};
wc = c.wheel.center;
bj = c.lower.bj; zb = [-10 60]; if strcmpi(getfield_or(c.pushrod, 'arm', 'lower'), 'upper'), bj = c.upper.bj; zb = [-60 10]; end   % SHADOW runs/_dev/pullrod (20 Nov 2026): pullrod point round the upper ball joint
inboard = [wc(1) - 300, wc(1) + 300; 30, rp.chassisHalfWidth - 20; rp.sisFloorHeight, 600];
% the team's packaging box for the rocker / damper (25 Oct 2026):
% car.chassis.actuationBoxFront_mm / actuationBoxRear_mm = [xmin xmax; ymin ymax;
% zmin zmax] in the car frame (mm); rows left empty keep the default above
ab = getfield_or(rp, 'actuationBox', []);
if isequal(size(ab), [3 2]), for r = 1:3, if all(isfinite(ab(r, :))), inboard(r, :) = ab(r, :); end, end, end
B = [bj(1) + [-60 60]; bj(2) + [-120 -10]; bj(3) + zb; repmat(inboard, 5, 1)];
if strcmpi(getfield_or(getfield_or(c, 'pushrod', struct()), 'arm', 'lower'), 'upper')   % 17 Nov 2026: pullrod on the upper arm
    ub0 = c.upper.bj; B(1:3, :) = [ub0(1) + [-60 60]; ub0(2) + [-120 -10]; ub0(3) + [-60 10]];
end
% per-point Z bands (4 Nov 2026, MR003 v2b): rp.actuationPointZ.pivot (rocker p1 / p2) and .damperChassis = [zmin zmax].
% With .pivotLine / .damperLine = [xA zA xB zB] (the centreline of the tube the bracket is welded to, in side view) the
% band is an OFFSET from that line at the point's own X, so the bracket reach holds wherever the point sits along a sloped
% tube: the Z variable is the offset, unpack adds the line back.
pz = getfield_or(rp, 'actuationPointZ', []); zl = cell(1, 6); yl = cell(1, 6);
if isstruct(pz)
    if isfield(pz, 'pivot') && all(isfinite(pz.pivot)), B([6 9], :) = repmat(pz.pivot(:).', 2, 1); end
    if isfield(pz, 'damperChassis') && all(isfinite(pz.damperChassis)), B(18, :) = pz.damperChassis(:).'; end
    if isfield(pz, 'pivotLine'), ln = pz.pivotLine; zl{2} = @(x) ln(2) + (ln(4) - ln(2)) * (x - ln(1)) / (ln(3) - ln(1)); zl{3} = zl{2}; end
    if isfield(pz, 'damperLine'), ln = pz.damperLine; zl{6} = @(x) ln(2) + (ln(4) - ln(2)) * (x - ln(1)) / (ln(3) - ln(1)); end
    % per-point X / Y bands (4 Nov 2026, MR004 rear: rocker pivot under the rear upper rail, damper eye under the rear
    % damper bridge) - the shared inboard box cannot hold a pivot at the rail and a damper eye near the centreline at once
    if isfield(pz, 'pivotX'), B([4 7], :) = repmat(pz.pivotX(:).', 2, 1); end
    if isfield(pz, 'pivotY'), B([5 8], :) = repmat(pz.pivotY(:).', 2, 1); end
    if isfield(pz, 'damperChassisX'), B(16, :) = pz.damperChassisX(:).'; end
    if isfield(pz, 'damperChassisY'), B(17, :) = pz.damperChassisY(:).'; end
    % plan-view tube lines (4 Nov 2026, MR004 rear on the rear upper rail): .pivotYLine / .damperYLine = [xA yA xB yB] make
    % the Y variable an offset from that line at the point's own X (the rail converges toward the post)
    if isfield(pz, 'pivotYLine'), ln = pz.pivotYLine; yl{2} = @(x) ln(2) + (ln(4) - ln(2)) * (x - ln(1)) / (ln(3) - ln(1)); yl{3} = yl{2}; end
    if isfield(pz, 'damperYLine'), ln = pz.damperYLine; yl{6} = @(x) ln(2) + (ln(4) - ln(2)) * (x - ln(1)) / (ln(3) - ln(1)); end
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
    if ~isempty(zl{k}), x(3*k) = x(3*k) - zl{k}(x(3*k-2)); end   % Z -> offset from its tube line
    if ~isempty(yl{k}), x(3*k-1) = x(3*k-1) - yl{k}(x(3*k-2)); end % Y -> offset from its plan-view line
end
x = min(max(x, lb), ub);
unpack = @(v) place(c, names, v, zl, yl);
end

function c = place(c, names, v, zl, yl)
for k = 1:6
    p = v(3*k-2:3*k);
    if ~isempty(zl{k}), p(3) = p(3) + zl{k}(p(1)); end
    if nargin > 4 && ~isempty(yl{k}), p(2) = p(2) + yl{k}(p(1)); end
    c.(names{k,1}).(names{k,2}) = p;
end
end
